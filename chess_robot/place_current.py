"""Lower and release the held pawn in the isolated Gazebo grasp scene."""

import argparse
import json
import math
import time

import numpy as np

from .arm_approach import ROOT, ArmExecutionError, Simulator, make_plan, straight_line_plan
from .arm_kinematics import ArmModel
from .carry_current import TransportMonitor, destination_square_status, squares
from .carry_geometry import pawn_lowest_z, tallest_piece_top
from .grasp_probe import OPEN, check_scene, grip
from .hold_inspect import inspect_current
from .object_feedback import PawnTracker
from .original_contacts import original_mesh_info


def verify_placement(sim, tracker, board_z, seconds, square, *, full_board=False):
    minimum_contacts = 3 if seconds == 0 else 10
    begin = None
    reference = None
    contacts = set()
    deadline = time.monotonic() + 60
    while time.monotonic() < deadline:
        pose = tracker.fresh()
        now = sim.node.get_clock().now().nanoseconds / 1e9
        frame = tracker.contacts.latest
        if tracker.contacts.error or frame is None or not 0 <= now - frame['received_sim_s'] <= .15:
            raise RuntimeError('내려놓기 검사의 최신 접촉 데이터를 받지 못했습니다.')
        kinds = {pair['kind'] for pair in frame['pairs'] if pair['pawn_body'] is not None}
        center = destination_square_status(pose, square, full_board=full_board)
        if pose['upright_cos'] < math.cos(math.radians(5)):
            raise RuntimeError('내려놓은 폰의 기울기가 5도를 초과했습니다.')
        height_error = abs(pawn_lowest_z(pose) - board_z)
        if height_error > .001 or kinds != {'board'}:
            raise RuntimeError(f'폰이 {square} 보드 위에 놓였는지, 손가락과 분리됐는지 확인하지 못했습니다.')
        xyz = np.asarray(pose['xyz_m'])
        if begin is None:
            begin, reference = now, xyz
        if now < begin or np.linalg.norm(xyz - reference) > .001:
            raise RuntimeError('내려놓기 검사 중 폰 위치 또는 시뮬레이션 시간이 변했습니다.')
        contacts.add(tracker.contacts.sequence)
        if now - begin >= seconds and len(contacts) >= minimum_contacts:
            return {'destination_xy_error_m': center['destination_xy_error_m'],
                    'hold_sim_s': now - begin, 'board_height_error_m': height_error,
                    'contact_samples': len(contacts), 'final_pose': pose}
    raise TimeoutError('내려놓은 폰의 유지 검사가 시간 초과됐습니다.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--full-board-test', action='store_true')
    parser.add_argument('--to-square', default='e4')
    parser.add_argument('--entity', default='white_pawn_e2')
    parser.add_argument('--quick-checks', action='store_true', help='하강 전 고정 유지 대기를 생략')
    parser.add_argument('--camera-clear', action='store_true', help='팔을 촬영 칸 옆으로 이동')
    args = parser.parse_args()
    from .prepare_robot_world import COMPACT_BOUNDS, COMPACT_CAMERA_PARK
    bounds = COMPACT_BOUNDS if args.full_board_test else None
    square = args.to_square
    if square == 'reserve' or square not in squares(args.full_board_test) or (not args.full_board_test and square not in ('e3', 'e4', 'd3')):
        parser.error("현재 장면에서 지원하지 않는 도착 위치입니다.")
    sim = tracker = None
    result = {'square': square, 'stage': 'preflight', 'descent': []}
    try:
        check_scene(args.full_board_test)
        model = ArmModel((ROOT / 'runs/omx_f.urdf').read_text())
        sim = Simulator(model)
        result['original_mesh'] = original_mesh_info(sim.robot_description)
        tracker = PawnTracker(sim, ROOT / 'runs/place_current_bridge.log', with_contacts=True, model=model, entity=args.entity,full_board=args.full_board_test)
        tracker.contacts.fresh()
        destination_square_status(tracker.fresh(), square, full_board=args.full_board_test)
        obstacle_top = tallest_piece_top(ROOT / 'sim/models')
        hold = inspect_current(sim, model, tracker, 0. if args.quick_checks else 3., obstacle_top)
        result['prehold'] = hold
        pose = hold['final_pose']
        destination_square_status(pose, square, full_board=args.full_board_test)
        tcp = model.forward(sim.sample)
        tool_yaw = math.atan2(-tcp[0, 1], tcp[1, 1])
        board_z = json.loads((ROOT / 'sim/square_centers.json').read_text())['board_top_z_m']
        start = tcp[:3, 3].copy()
        target = start.copy()
        release_z = start[2] - (pawn_lowest_z(pose) - board_z - .002)
        target[2] = max(.011, release_z)
        if target[2] - release_z >= .004:
            raise RuntimeError('현재 파지 높이에서는 보드 가까이 폰을 놓을 수 없습니다.')

        result['stage'] = tracker.contacts.stage = 'place_descent'
        print(f'{square} 수직 하강', flush=True)
        plan = straight_line_plan(model, target, sim.sample.copy(), tool_yaw, speed=.005, board_bounds=bounds)
        segment = {'plan': plan}
        result['descent'].append(segment)
        tracker.contacts.fresh()
        tracker.fresh()
        monitor = TransportMonitor(sim, model, tracker, pose, tcp, board_z, clearance_margin=0.)
        segment['feedback'] = sim.execute(plan, model, monitor=monitor)

        release_pose = tracker.fresh()
        result['pre_release_bottom_margin_m'] = margin = pawn_lowest_z(release_pose) - board_z
        destination_square_status(release_pose, square, full_board=args.full_board_test)
        if not 0 < margin < .006:
            raise RuntimeError(f'놓기 직전 폰 하단 간격이 범위를 벗어났습니다 ({margin*1000:.1f}mm).')
        result['stage'] = tracker.contacts.stage = 'place_release'
        print(f'{square}에서 그리퍼 열기', flush=True)
        result['release'] = grip(sim, OPEN, True, quick=args.quick_checks)
        result['after_release'] = verify_placement(sim, tracker, board_z, 0. if args.quick_checks else 1., square, full_board=args.full_board_test)

        result['stage'] = tracker.contacts.stage = 'place_retreat'
        print(f'팔 수직 상승 후 {square} 상태 확인', flush=True)
        retreat_options = {'speed': .012 if args.quick_checks else .009}
        if args.full_board_test and args.quick_checks:
            retreat_options.update(speed=.075, min_seconds=1.2, max_joint_speed=.85)
        retreat = straight_line_plan(model, start, sim.sample.copy(), tool_yaw,
                                     board_bounds=bounds, **retreat_options)
        result['retreat'] = sim.execute(retreat, model)
        if args.camera_clear:
            result['stage'] = tracker.contacts.stage = 'place_camera_clear'
            print('가상 카메라 시야 밖으로 빈 팔 이동', flush=True)
            park = np.array(COMPACT_CAMERA_PARK if args.full_board_test else [.105, .10, .13])
            park_plan = make_plan(model, park, sim.sample.copy(), min_seconds=.9 if args.full_board_test else 2.,
                                  max_joint_speed=1.55 if args.full_board_test else .6, board_bounds=bounds)
            if args.full_board_test:
                park_plan['stage'] = 'place_camera_clear'
                # The parked view is checked by the camera after the placement.
                result['camera_clear'] = sim.execute(
                    park_plan, model, wrist_tolerance_rad=.06, joint_tolerance_rad=.03,
                    tcp_tolerance_m=.005, correction_board_bounds=bounds, track_sim_progress=True)
            else:
                result['camera_clear'] = sim.execute(park_plan, model)
        result['final'] = verify_placement(sim, tracker, board_z, 0. if args.quick_checks else 3., square, full_board=args.full_board_test)
        result['status'] = 'placement-verified'
        print(f'{square} 내려놓기·유지 확인 완료', flush=True)
        return 0
    except (Exception, KeyboardInterrupt) as error:
        result.update(status='not-verified', reason=str(error))
        if isinstance(error, ArmExecutionError):
            result['arm_feedback'] = error.feedback
        if tracker is not None:
            result['pawn_pose'] = tracker.pose
        print('내려놓기 시험 중단:', error, flush=True)
        return 1
    finally:
        if tracker is not None:
            result['contact_trace'] = str(tracker.contacts.path)
            tracker.close()
        if sim is not None:
            sim.close()
        out = ROOT / 'runs/place_current.json'
        out.parent.mkdir(parents=True, exist_ok=True)
        text = json.dumps(result, indent=2, ensure_ascii=False)
        out.write_text(text, encoding='utf-8')
        out.with_name(f'place_current_{time.time_ns()}.json').write_text(text, encoding='utf-8')


if __name__ == '__main__':
    raise SystemExit(main())
