"""Carry an already verified, held pawn horizontally in the isolated Gazebo scene.

This intentionally has no gripper-open action and never performs placement.  It is
the transport-only step between a verified pick/hold and a future, separate,
placement experiment.
"""
import argparse
import json
import math
import time
from pathlib import Path

import numpy as np

from .arm_approach import ROOT, ArmExecutionError, Simulator, straight_line_plan
from .arm_kinematics import ArmModel
from .grasp_probe import check_scene
from .hold_inspect import inspect_current
from .object_feedback import PawnTracker
from .original_contacts import original_mesh_info
from .carry_geometry import check_clearance, tallest_piece_top


def squares(full_board=False):
    board = json.loads((ROOT / 'sim/square_centers.json').read_text())['squares']
    if full_board:
        from .prepare_robot_world import CAPTURE_BIN_XY, compact_square
        for square, coords in board.items():
            coords['x'], coords['y'] = compact_square(square)
        board['capture_bin'] = dict(zip(('x', 'y'), CAPTURE_BIN_XY))
        board['reserve'] = dict(zip(('x', 'y'), compact_square('reserve')))
    return board


def source_square_status(pose, square, tolerance=.006, *, full_board=False):
    """Reject an accidental command if the currently held pawn is not at source."""
    target=squares(full_board)[square]
    error=float(np.linalg.norm(np.array(pose['xyz_m'][:2])-np.array([target['x'],target['y']])))
    if error>tolerance:
        raise RuntimeError(f'현재 폰이 {square} 부근에 있지 않습니다: 수평 오차 {error*1000:.1f}mm')
    return {'source_square':square,'source_xy_error_m':error}


def destination_square_status(pose, square, tolerance=.004, *, full_board=False):
    """Check only the carried XY centre; this is not a placement verification."""
    target=squares(full_board)[square]
    error=float(np.linalg.norm(np.array(pose['xyz_m'][:2])-np.array([target['x'],target['y']])))
    if error>tolerance:
        raise RuntimeError(f'운반 후 폰 중심이 {square} 중심에서 {error*1000:.1f}mm 벗어났습니다.')
    return {'destination_square':square,'destination_xy_error_m':error,
            'scope':'held-pawn XY transport only; not released placement verification'}


def transport_targets(start_tcp, destination, segments=2):
    """Split transport into stopped, low-acceleration horizontal segments."""
    start=np.asarray(start_tcp,dtype=float)
    finish=np.array([destination['x'],destination['y'],start[2]],dtype=float)
    if start.shape!=(3,) or not np.isfinite(start).all() or not 1<=segments<=4:
        raise ValueError('운반 시작 TCP 또는 구간 수가 잘못되었습니다.')
    return [start+(finish-start)*index/segments for index in range(1,segments+1)]


class TransportMonitor:
    MAX_FEEDBACK_AGE_SIM_S = .25

    def __init__(self, sim, model, tracker, pose, tcp, obstacle_top, *, clearance_margin=.01):
        self.sim = sim
        self.model = model
        self.tracker = tracker
        self.obstacle_top = obstacle_top
        self.clearance_margin = clearance_margin
        self.relative = tcp[:3, :3].T @ (np.asarray(pose['xyz_m']) - tcp[:3, 3])
        self.sequence = tracker.sequence
        self.last_both = sim.node.get_clock().now().nanoseconds / 1e9

    def __call__(self):
        tracker = self.tracker
        now = self.sim.node.get_clock().now().nanoseconds / 1e9
        pose_age = now - tracker.pose_received_sim_s
        if tracker.error or tracker.contacts.error or not 0 <= pose_age <= self.MAX_FEEDBACK_AGE_SIM_S:
            raise RuntimeError(f'이동 중 최신 기물 위치 또는 접촉 기록을 확인하지 못했습니다 ({pose_age:.3f}초).')
        frame = tracker.contacts.latest
        if frame is None:
            raise RuntimeError('이동 중 접촉 데이터를 받지 못했습니다.')
        contact_age = now - frame['received_sim_s']
        if not 0 <= contact_age <= self.MAX_FEEDBACK_AGE_SIM_S:
            raise RuntimeError(f'이동 중 최신 접촉 데이터를 받지 못했습니다 ({contact_age:.3f}초).')
        kinds = {pair['kind'] for pair in frame['pairs'] if pair['pawn_body'] is not None}
        if 'other' in kinds:
            raise RuntimeError('이동 중 폰이 주변 물체에 접촉했습니다.')
        if 'board' in kinds:
            raise RuntimeError('운반 중 폰이 보드에 접촉했습니다.')
        if {'finger1', 'finger2'} <= kinds:
            self.last_both = now
        if now - self.last_both > .15:
            raise RuntimeError('운반 중 양쪽 손가락 접촉을 잃었습니다.')
        if self.sequence == tracker.sequence:
            return
        self.sequence = tracker.sequence
        pose = tracker.pose
        if pose['upright_cos'] < math.cos(math.radians(20)):
            raise RuntimeError('운반 중 폰 기울기가 20도 이상입니다.')
        check_clearance(pose, self.obstacle_top, self.clearance_margin)
        tcp = self.model.forward(self.sim.sample)
        relative = tcp[:3, :3].T @ (np.asarray(pose['xyz_m']) - tcp[:3, 3])
        drift = np.linalg.norm(relative - self.relative)
        if drift > .002:
            raise RuntimeError(f'운반 중 기물이 그리퍼에서 {drift*1000:.1f}mm 미끄러졌습니다.')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--full-board-test',action='store_true')
    p.add_argument('--entity', default='white_pawn_e2')
    p.add_argument('--from-square',default='e2')
    p.add_argument('--to-square',default='e4')
    p.add_argument('--urdf',default='runs/omx_f.urdf')
    p.add_argument('--prehold-seconds',type=float,default=3.)
    p.add_argument('--posthold-seconds',type=float,default=5.)
    p.add_argument('--speed-mm-s', type=float, choices=(1., 1.25, 1.5, 4., 6.), default=1.)
    p.add_argument('--quick-checks', action='store_true', help='고정 유지 대기 없이 센서 샘플 검사')
    p.add_argument('--segments',type=int,default=2,help='정지 검사가 포함된 수평 운반 구간 수, 기본 2')
    args=p.parse_args()
    from .prepare_robot_world import COMPACT_BOUNDS
    board=squares(args.full_board_test)
    if args.from_square not in board or args.from_square == 'capture_bin' or args.to_square not in board or args.to_square == 'reserve':
        p.error('출발/도착 칸이 잘못되었습니다.')
    if args.from_square==args.to_square:p.error('출발 칸과 도착 칸은 달라야 합니다.')
    if not 3<=args.prehold_seconds<=10 or not 3<=args.posthold_seconds<=10:
        p.error('유지 검사 시간은 각각 3~10초입니다.')
    if not 1<=args.segments<=4:p.error('--segments 범위: 1~4')

    sim=None;tracker=None
    result={'from_square':args.from_square,'to_square':args.to_square,
            'scope':'transport only; gripper remains closed; no release or placement command'}
    try:
        check_scene(args.full_board_test)
        model=ArmModel(Path(args.urdf).read_text())
        sim=Simulator(model)
        result['original_mesh']=original_mesh_info(sim.robot_description)
        tracker=PawnTracker(sim,ROOT/'runs/carry_current_bridge.log',with_contacts=True,model=model,entity=args.entity,full_board=args.full_board_test)
        tracker.contacts.fresh()

        initial=tracker.fresh()
        result['source_check']=source_square_status(initial,args.from_square,full_board=args.full_board_test)
        print('운반 전 읽기 전용 파지 유지 검사:',flush=True)
        obstacle_top = tallest_piece_top(ROOT/'sim/models')
        result['prehold']=inspect_current(sim,model,tracker,0. if args.quick_checks else args.prehold_seconds,obstacle_top)

        # Preserve the measured height from the successful current hold.  This
        # avoids assuming a fixed pawn-to-TCP offset after real contact seating.
        tcp = model.forward(sim.sample)
        tool_yaw = math.atan2(-tcp[0, 1], tcp[1, 1])
        pawn = result['prehold']['final_pose']
        pawn_offset = np.asarray(pawn['xyz_m']) - tcp[:3, 3]
        destination = board[args.to_square]
        tcp_destination = {axis: destination[axis] - pawn_offset[i]
                           for i, axis in enumerate(('x', 'y'))}
        result['segments']=[]
        for index,target in enumerate(transport_targets(tcp[:3, 3],tcp_destination,args.segments),start=1):
            tracker.contacts.stage=f'transport_segment_{index}'
            start = sim.sample.copy()
            plan = straight_line_plan(model, target, start, tool_yaw, speed=args.speed_mm_s / 1000,
                                      board_bounds=COMPACT_BOUNDS if args.full_board_test else None)
            plan.update(stage=f'held_horizontal_transport_{index}_of_{args.segments}',
                        tool_yaw_rad=tool_yaw)
            segment = {'plan': plan}
            result['segments'].append(segment)
            print(f'실행: 수평 운반 {index}/{args.segments} {args.from_square} → {args.to_square}'
                  f' / 최대 {args.speed_mm_s:g}mm/s / 계획 {plan["duration_sim_s"]:.1f} 시뮬레이션 초',
                  flush=True)
            tracker.contacts.fresh()
            tracker.fresh()
            monitor = TransportMonitor(sim, model, tracker, pawn, tcp, obstacle_top)
            segment['motion_feedback'] = sim.execute(plan, model, monitor=monitor, track_sim_progress=True)
            if not args.quick_checks:
                print(f'구간 {index}/{args.segments} 운반 후 유지 검사:',flush=True)
                segment['hold'] = inspect_current(sim,model,tracker,3.,obstacle_top)

        print('운반 후 읽기 전용 파지 유지 검사:',flush=True)
        result['posthold']=inspect_current(sim,model,tracker,0. if args.quick_checks else args.posthold_seconds,
                                           obstacle_top)
        result['destination_check']=destination_square_status(result['posthold']['final_pose'],args.to_square,full_board=args.full_board_test)
        result['status']='held-transport-verified'
        print('수평 운반·유지 확인 완료. 그리퍼는 닫힌 상태이며, 아직 내려놓지는 않았습니다.',flush=True)
        return 0
    except (Exception,KeyboardInterrupt) as e:
        result.update(status='not-verified',reason=str(e))
        if isinstance(e,ArmExecutionError):result['arm_feedback']=e.feedback
        if tracker is not None:result['pawn_pose']=tracker.pose
        print('수평 운반 시험 중단:',e,flush=True)
        return 1
    finally:
        if tracker and tracker.contacts:
            result['contact_trace']=str(tracker.contacts.path)
        out=ROOT/'runs/carry_current.json';out.parent.mkdir(parents=True,exist_ok=True)
        text=json.dumps(result,indent=2,ensure_ascii=False)
        out.write_text(text,encoding='utf-8')
        out.with_name('carry_current_'+str(time.time_ns())+'.json').write_text(text,encoding='utf-8')
        if tracker:tracker.close()
        if sim:sim.close()


if __name__=='__main__':raise SystemExit(main())
