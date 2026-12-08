"""Isolated physical contact probe. No pose teleport or artificial attachment."""
import argparse
import json
import math
import re
import subprocess
import time
from pathlib import Path
import numpy as np
from .arm_kinematics import ArmModel
from .arm_approach import Simulator,make_plan,ROOT,ArmExecutionError,straight_line_plan
from .object_feedback import PawnTracker, check_lift

OPEN=.25
COMPACT_OPEN=.16
# The original fingers contact above the TCP. At 22 mm TCP their inner
# faces first meet the underside of the pawn head, below the 26 mm rim.
COMPACT_GRASP_Z=.022
COMPACT_CLOSE=.065
CLOSE=.10
GRASP_Z=.015
COMPACT_GRIPS = {
    'pawn': (.022, .16, .065),
    # Reach below the rim of the rook rather than pinching the upper band.
    'rook': (.022, .20, .055),
    'knight': (.0245, .19, .038),
    'bishop': (.024, .19, .055),
    'queen': (.033, .20, .055),
    'king': (.033, .20, .055),
}

def check_scene(full_board=False):
    result=subprocess.run(['gz','topic','-l'],capture_output=True,text=True,timeout=15)
    worlds=set(re.findall(r'^/world/([^/]+)/stats$',result.stdout,re.M))
    from .prepare_robot_world import COMPACT_WORLD
    expected = COMPACT_WORLD if full_board else 'chess_grasp_test'
    if result.returncode or worlds!={expected}:
        raise RuntimeError('해당 Gazebo 시험 장면 하나만 실행해야 합니다. 감지된 world='+str(worlds))

class GripFeedbackError(RuntimeError):
    def __init__(self,message,feedback):
        self.feedback=feedback
        super().__init__(message+' / '+json.dumps(feedback,ensure_ascii=False))

class GripSettler:
    """Wait for three distinct, slow, symmetric samples; transient contact is allowed."""
    def __init__(self,angle,require_target,*,minimum_seconds=4.):
        self.angle=angle;self.require_target=require_target
        self.minimum_seconds=minimum_seconds
        self.stable=0;self.previous=None;self.last={}
    def update(self,sequence,elapsed,a,b,va,vb,*,contact_ready=True):
        if sequence==self.previous:return None
        self.previous=sequence
        self.last={'target_rad':self.angle,'observed_rad':[a,b],
                   'observed_velocity_rad_s':[va,vb],'elapsed_sim_s':elapsed,
                   'symmetry_error_rad':abs(a+b),'contact_verified':False}
        if elapsed<self.minimum_seconds:return None
        if not all(math.isfinite(v) for v in [a,b,va,vb]):
            raise GripFeedbackError('그리퍼 위치·속도 피드백 미수신',self.last)
        target_ok=abs(a-self.angle)<=.01 if self.require_target else min(.05, self.angle)<=a<=.27
        good=abs(a+b)<=.03 and max(abs(va),abs(vb))<=.01 and target_ok and contact_ready
        self.stable=self.stable+1 if good else 0
        if self.stable>=3:
            self.last['settled_samples']=self.stable
            return self.last
        if elapsed>=12:
            raise GripFeedbackError('그리퍼가 12초 안에 안정되지 않았습니다',self.last)
        return None

def pawn_side_contact_fingers(pairs, *, max_contact_z=None, grip_under_head=False, pawn_airborne=False, max_upward_normal=.55):
    """Recognize fingers whose contact normals are predominantly horizontal."""
    counts = {'finger1': [0, 0], 'finger2': [0, 0]}
    side_load = dict.fromkeys(counts, 0.)
    total_load = dict.fromkeys(counts, 0.)
    # A piece already supported by opposing contacts can settle against both
    # the neck and the underside of the head before the lift command.
    minimum_side_z = -.12 if pawn_airborne else -.05
    maximum_side_z = max(max_upward_normal, .70) if pawn_airborne else max_upward_normal
    for pair in pairs:
        if pair['kind'] not in counts or pair['pawn_body'] is None:
            continue
        count = counts[pair['kind']]
        positions = pair.get('positions_world_m', ())
        forces = pair.get('body1_forces_N', ())
        for index, normal in enumerate(pair['normals_world']):
            if pawn_airborne and index < len(forces) and forces[index] is not None:
                lateral_load = math.hypot(*forces[index][:2])
                total_load[pair['kind']] += lateral_load
            else:
                lateral_load = 0.
            if normal is None:
                continue
            length = math.hypot(*normal)
            if length > 0 and math.isfinite(length):
                deep_enough = (max_contact_z is None or
                               (index < len(positions) and positions[index] is not None
                                and positions[index][2] <= max_contact_z))
                normal_z = normal[2] / length
                if pair['pawn_body'] == 2:
                    normal_z = -normal_z
                side_contact = (minimum_side_z <= normal_z <= maximum_side_z if grip_under_head
                                else abs(normal_z) <= .45)
                if side_contact and deep_enough:
                    count[0] += 1
                    side_load[pair['kind']] += lateral_load
                count[1] += 1
    return {finger for finger, (side, total) in counts.items() if side * 2 > total or (grip_under_head and side_load[finger] >= .1
                                    and side_load[finger] * 2 > total_load[finger])}


def grip(sim,angle,require_target,*,quick=False,contacts=None,require_side_contacts=False,fast_pick=False,grip_under_head=True,max_upward_normal=.55):
    if require_side_contacts and (contacts is None or require_target):
        raise ValueError('옆면 파지 확인에는 닫기 동작과 접촉 센서가 필요합니다.')
    from trajectory_msgs.msg import JointTrajectory,JointTrajectoryPoint
    msg=JointTrajectory();msg.joint_names=['gripper_joint_1']
    pt=JointTrajectoryPoint();pt.positions=[angle];pt.velocities=[0.0]
    if fast_pick:
        # Close more gradually than open to limit the initial contact impulse.
        pt.time_from_start.nanosec = 200_000_000 if require_target else 400_000_000
        settle_seconds = .30 if require_target else .55
    elif quick:
        pt.time_from_start.nanosec = 850_000_000
        settle_seconds = 1.
    else:
        pt.time_from_start.sec = 2
        settle_seconds = 4.
    msg.points=[pt]
    begin=sim.node.get_clock().now().nanoseconds/1e9
    sim.pub.publish(msg)
    settler=GripSettler(angle,require_target,minimum_seconds=settle_seconds)
    deadline=time.monotonic()+65
    open_retry_sent = False
    while time.monotonic()<deadline:
        sim.ros.spin_once(sim.node,timeout_sec=.1)
        elapsed=sim.node.get_clock().now().nanoseconds/1e9-begin
        values=[sim.positions.get('gripper_joint_1',float('nan')),
                sim.positions.get('gripper_joint_2',float('nan')),
                sim.velocities.get('gripper_joint_1',float('nan')),
                sim.velocities.get('gripper_joint_2',float('nan'))]
        if (fast_pick and require_target and not open_retry_sent and elapsed >= .8
                and all(math.isfinite(value) for value in values)
                and abs(values[0] - angle) > .01
                and max(abs(values[2]), abs(values[3])) <= .01):
            pt.time_from_start.nanosec = 700_000_000
            sim.pub.publish(msg)
            open_retry_sent = True
            print('그리퍼 개방 보정', flush=True)
        contact_ready = True
        if (quick or require_side_contacts) and contacts is not None and not require_target:
            frame = contacts.latest
            now = sim.node.get_clock().now().nanoseconds / 1e9
            if contacts.error:
                raise GripFeedbackError('그리퍼 접촉 피드백 오류: '+contacts.error, settler.last)
            pairs = ([pair for pair in frame['pairs'] if pair['pawn_body'] is not None]
                     if frame is not None and 0 <= now - frame['received_sim_s'] <= .15 else [])
            for pair in pairs:
                if pair['kind'] == 'other':
                    raise GripFeedbackError('파지 중 대상 폰이 주변 물체에 접촉: '
                                            + ', '.join(pair['collision_names']), settler.last)
            if require_side_contacts:
                check_compact_grip_contacts(pairs)
            if require_side_contacts:
                pose = frame.get('pawn_pose') if frame is not None else None
                age = frame.get('pawn_pose_age_sim_s') if frame is not None else None
                finger_load_z = sum(pair['force_on_pawn_N'][2] for pair in pairs
                                    if pair['kind'] in ('finger1', 'finger2')
                                    and pair['force_on_pawn_N'] is not None)
                pawn_airborne = (pose is not None and pose['xyz_m'][2] > .0052
                                 and abs(finger_load_z) >= .05
                                 and all(pair['kind'] != 'board' for pair in pairs))
                kinds = (pawn_side_contact_fingers(pairs, max_contact_z=pose['xyz_m'][2] + pose.get('pawn_height_m', .025) - .002,
                                                 grip_under_head=grip_under_head, pawn_airborne=pawn_airborne,
                                                 max_upward_normal=max_upward_normal)
                         if pose is not None and age is not None and 0 <= age <= .15 else set())
            else:
                kinds = {pair['kind'] for pair in pairs}
            contact_ready = {'finger1', 'finger2'} <= kinds
        result=settler.update(sim.sequence,elapsed,*values,contact_ready=contact_ready)
        if require_side_contacts:
            settler.last['side_contact_fingers'] = sorted(kinds)
        if result is not None:
            if require_side_contacts:
                result['contact_verified'] = True
            return result
    raise GripFeedbackError('그리퍼 대기 시간 초과. 시뮬레이션/관절 상태 확인 필요',settler.last)

def check_compact_grip_contacts(pairs):
    for pair in pairs:
        if pair['pawn_body'] is None:
            continue
        if pair['kind'] == 'other':
            raise RuntimeError('닫기 중 폰과 주변 기물 접촉: ' + ', '.join(pair['collision_names']))
        force = pair['force_on_pawn_N']
        if (pair['kind'] in ('finger1', 'finger2') and force is not None and abs(force[2]) > 1.
                and any(n is not None and abs(n[2]) >= .75 for n in pair['normals_world'])):
            raise RuntimeError('닫기 중 손가락이 폰 윗면을 누르고 있습니다.')


def compact_tool_yaw(entity):
    kind = entity.split('_')[1]
    if entity in ('white_king_e1', 'white_rook_d4'):
        return 0.
    if entity == 'white_bishop_d4':
        return -math.pi / 4
    if entity == 'white_bishop_reserve':
        return math.pi / 4
    if kind == 'queen':
        from .prepare_robot_world import compact_square
        reserve_x, reserve_y = compact_square('reserve')
        target_x, target_y = compact_square('e8')
        return math.atan2(reserve_y - target_y, reserve_x - target_x) - math.pi / 2
    return math.pi / 2


def probe_targets(stop_height=.12,grasp_height=GRASP_Z,safe_final_lift=False,*,source="e2",full_board=False,continuous=False,grasp_xy_offset=(0., 0.)):
    if not math.isfinite(grasp_height) or not .0125<=grasp_height<=(.045 if full_board else .0225):
        raise ValueError('TCP 파지 높이는 0.0125~0.0225m 범위입니다.')
    data = None if full_board else json.loads((ROOT/'sim/square_centers.json').read_text())['squares'][source]
    if not math.isfinite(stop_height) or not .05<=stop_height<=.12:
        raise ValueError('상승 종료 높이는 0.05~0.12m 범위입니다.')
    stages=[('hover',.12),('descend_80mm',.08),('descend_50mm',.05),('grasp_height',grasp_height)]
    stages.append(('test_lift_5mm',grasp_height+.005))
    stages.extend((name,z) for name,z in [('lift_50mm',.05),('lift_80mm',.08),('lift_120mm',.12)] if z<=stop_height)
    # Preserve the gripper setup: only split the final vertical motion and
    # reuse the existing hold guard at the added stop.
    if safe_final_lift and .05<stop_height<.08:
        stages.append(('lift_final_midpoint',(.05+stop_height)/2))
    if not any(abs(z-stop_height)<1e-9 and name.startswith('lift_') for name,z in stages):
        stages.append(('lift_clearance',stop_height))
    from .prepare_robot_world import DEMO_HOVER_Z_M, compact_square
    xy = compact_square(source) if full_board else (data['x'], data['y'])
    if continuous:
        stages = [('hover', DEMO_HOVER_Z_M if full_board else .12), ('grasp_height', grasp_height),
                  ('lift_clearance', stop_height)]
    xy = np.asarray(xy) + grasp_xy_offset
    return [(name,np.array([*xy,z])) for name,z in stages]

def probe_plan(model,name,target,start,lift_min_seconds=8.,*,tool_yaw=None,approach_min_seconds=8.,board_bounds=None,continuous=False):
    if not math.isfinite(lift_min_seconds) or not 2<=lift_min_seconds<=8:
        raise ValueError('상승 최소 시간은 2~8 시뮬레이션 초 범위입니다.')
    if continuous and name == 'lift_clearance':
        return straight_line_plan(model, target, start, tool_yaw, speed=.035,
                                  board_bounds=board_bounds, min_seconds=lift_min_seconds)
    if board_bounds is not None and name == 'grasp_height':
        return straight_line_plan(model, target, start, tool_yaw, speed=.085 if continuous else .034,
                                  board_bounds=board_bounds, min_seconds=1.0,
                                  max_joint_speed=.85 if continuous else .25)
    minimum, speed = max(5., approach_min_seconds), .25
    if approach_min_seconds <= 2.:
        if name in ('hover', 'descend_80mm', 'descend_50mm'):
            minimum, speed = approach_min_seconds, .8 if approach_min_seconds == 1.5 else .6
        elif name == 'grasp_height' and approach_min_seconds == 1.5:
            minimum, speed = 2.5, .4
    if continuous and name == 'hover':
        minimum, speed = 1.3, 1.0
    if board_bounds is not None and name in ('descend_80mm', 'descend_50mm'):
        minimum, speed = .65, 1.3
    plan=make_plan(model,target,start,terminal_zone=target,tool_yaw=tool_yaw,
                   min_seconds=minimum,max_joint_speed=speed,board_bounds=board_bounds)
    if name.startswith(('test_lift','lift_')) and lift_min_seconds<8:
        delta=float(np.max(np.abs(np.array(plan['target_rad'])-np.array(start))))
        rate=min(.25,*model.speeds)
        plan['duration_sim_s']=max(lift_min_seconds,.1+1.5*delta/rate,.1+math.sqrt(6*delta/.5))
        available=plan['duration_sim_s']-.1
        plan['timing_check']={'profile':'shorter-lift-comparison','velocity_bound_rad_s':rate,
            'acceleration_bound_rad_s2':.5,'peak_velocity_rad_s':1.5*delta/available,
            'peak_acceleration_rad_s2':6*delta/(available*available)}
    return plan

def build_preview(model,start,lift_min_seconds=8.,stop_height=.12,grasp_height=GRASP_Z,safe_final_lift=False,*,tool_yaw=None,approach_min_seconds=8.,source="e2",full_board=False,continuous=False,grasp_xy_offset=(0., 0.)):
    from .prepare_robot_world import COMPACT_BOUNDS
    plans=[];q=np.array(start,dtype=float)
    for name,target in probe_targets(stop_height,grasp_height,safe_final_lift,source=source,full_board=full_board,continuous=continuous,grasp_xy_offset=grasp_xy_offset):
        plan=probe_plan(model,name,target,q,lift_min_seconds,tool_yaw=tool_yaw,approach_min_seconds=approach_min_seconds,board_bounds=COMPACT_BOUNDS if full_board else None,continuous=continuous)
        plan['stage']=name;plan['scope']='isolated pawn contact probe; mesh/self collision not checked'
        plans.append(plan);q=np.array(plan['target_rad'])
    return plans

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--full-board-test", action="store_true")
    p.add_argument("--source", default="e2")
    p.add_argument("--entity", help="전체 보드 장면에서 추적할 기물 이름")
    p.add_argument('--urdf',default='runs/omx_f.urdf')
    p.add_argument('--execute',action='store_true')
    p.add_argument('--close-angle',type=float,default=CLOSE,help='닫기 비교시험 목표(rad), 0.05~0.15; 기본0.10')
    p.add_argument('--grasp-height',type=float,default=GRASP_Z,help='TCP 파지 높이(m), 0.0125~0.0225; 기본0.015')
    p.add_argument('--lift-min-seconds',type=float,default=8.,help='들고 상승하는 구간의 최소 시간만 변경; 2~8초, 기본8')
    p.add_argument('--stop-height',type=float,default=.12,help='최종 TCP 상승 높이(m), 0.05~0.12; 기본0.12')
    p.add_argument('--contact-diagnostics',action='store_true',help='원본 메시의 접촉점/법선/힘/회전 모멘트 기록')
    p.add_argument('--approach-min-seconds', type=float, choices=(1.5, 2., 5., 8.), default=8.)
    p.add_argument('--quick-checks', action='store_true', help='중간 상승은 연속 피드백만 검사하고 최종 높이에서 유지 검사')
    p.add_argument('--safe-final-lift',action='store_true',help='0.05m 이후 마지막 상승을 두 구간으로 나누고 중간 유지 검사를 추가')
    p.add_argument('--align-grip-with-transport', action='store_true', help='e2에서 e4로 옮기는 방향에 손가락 닫힘 축을 맞춤')
    p.add_argument('--release',action='store_true',help='시험 후 현재 위치에서 그리퍼 열기만 실행. 물체가 떨어질 수 있음')
    args=p.parse_args()
    from .prepare_robot_world import COMPACT_BOUNDS, DEMO_HOVER_Z_M
    if args.full_board_test and args.execute and not args.contact_diagnostics:
        p.error("전체 배치 파지에는 --contact-diagnostics가 필요합니다.")
    compact_entities = {'e2': 'white_pawn_e2', 'e4': 'white_pawn_e4', 'd5': 'black_pawn_d5'}
    if args.full_board_test:
        if not re.fullmatch(r'[a-h][1-8]|reserve', args.source):
            p.error('전체 배치 출발 칸이 잘못되었습니다.')
        entity = args.entity or compact_entities.get(args.source, '')
        match = re.fullmatch(r'(white|black)_(pawn|rook|knight|bishop|queen|king)_([a-h][1-8]|reserve)', entity)
        if not match:
            p.error('전체 배치에서 추적할 기물 이름을 지정하세요.')
        kind = match[2]
        args.grasp_height, open_angle, args.close_angle = COMPACT_GRIPS[kind]
        tool_yaw = compact_tool_yaw(entity)
    else:
        if args.entity or args.source not in ('e2', 'e3', 'd4'):
            p.error('이 장면의 출발 칸은 e2, e3, d4입니다.')
        entity = 'black_pawn_d4' if args.source == 'd4' else 'white_pawn_e2'
        kind = 'pawn'
        open_angle = OPEN
        tool_yaw = None
        if args.align_grip_with_transport:
            tool_yaw = -math.pi / 2 if args.source == 'd4' else math.pi / 2
    minimum_close = .035 if kind == 'knight' else .05
    if not minimum_close <= args.close_angle <= .15:
        p.error(f'--close-angle은 {minimum_close:.2f}~0.15rad 범위여야 합니다.')
    if not math.isfinite(args.lift_min_seconds) or not 2<=args.lift_min_seconds<=8:p.error('--lift-min-seconds 범위: 2~8')
    if not math.isfinite(args.stop_height) or not .05<=args.stop_height<=.12:p.error('--stop-height 범위: 0.05~0.12')
    if not args.full_board_test and (not math.isfinite(args.grasp_height) or not .0125<=args.grasp_height<=.0225):p.error('--grasp-height 범위: 0.0125~0.0225m')
    continuous = args.quick_checks and args.full_board_test
    # The knight's neck is offset toward its back in the compact piece mesh.
    grasp_xy_offset = (0., -.0005) if kind == 'knight' else (0., 0.)
    sim=None;tracker=None;records=[{'stage':'parameters','close_angle_rad':args.close_angle,'grasp_z_m':args.grasp_height,'lift_min_seconds':args.lift_min_seconds,'stop_height_m':args.stop_height,'contact_diagnostics':args.contact_diagnostics}]
    records[0]['tool_yaw_rad'] = tool_yaw
    records[0]['open_angle_rad'] = open_angle
    out=ROOT/'runs/grasp_probe.json'
    try:
        model=ArmModel(Path(args.urdf).read_text())
        if args.execute:
            check_scene(args.full_board_test);sim=Simulator(model)
            if args.contact_diagnostics:
                from .original_contacts import original_mesh_info
                records[0]['original_mesh']=original_mesh_info(sim.robot_description)
                print('원본 메시 그리퍼 토크 상한(Nm):',records[0]['original_mesh']['joint_effort_limits'])
        if args.release:
            if not sim:raise ValueError('--release에는 --execute가 필요합니다.')
            records.append({'stage':'release','feedback':grip(sim,open_angle,True)})
            return 0
        plans=build_preview(model,sim.sample.copy() if sim else np.zeros(5),args.lift_min_seconds,args.stop_height,args.grasp_height,args.safe_final_lift,tool_yaw=tool_yaw,approach_min_seconds=args.approach_min_seconds,source=args.source,full_board=args.full_board_test,continuous=continuous,grasp_xy_offset=grasp_xy_offset)
        print(f'시험: {args.source} {kind} / 동적 물리 접촉 / 그리퍼 열기 {open_angle:.2f}rad, 닫기 목표 {args.close_angle:.3f}rad')
        hover_z = DEMO_HOVER_Z_M if continuous else .12
        print(f'TCP 파지 높이: {args.grasp_height:g} m / 초기 접근: {hover_z:g} m / 최종 상승: {args.stop_height:g} m')
        hold_description = '연속 상승 중 위치 확인' if continuous else '각 높이에서 최신 피드백 확인' if args.quick_checks else '각 높이에서 3초 유지'
        print('상승 구간 최소 시간:',args.lift_min_seconds,'초 /', hold_description, '/ 기울기 제한: 20도')
        if args.safe_final_lift and not continuous:print('0.05m 이후 최종 상승을 두 구간으로 나눕니다.')
        if not sim:
            records.extend(plans)
            print('계산만 완료. --execute일 때 관절 명령을 전송합니다. 실제 파지 여부는 화면으로 확인해야 합니다.')
            return 0
        tracker=PawnTracker(sim,ROOT/'runs/grasp_pose_bridge.log',with_contacts=args.contact_diagnostics,model=model,entity=entity,full_board=args.full_board_test)
        baseline=tracker.fresh()
        expected=np.asarray(plans[0]['target_xyz_m'][:2])-grasp_xy_offset
        if np.linalg.norm(np.array(baseline['xyz_m'])[:2]-expected[:2])>.003 or abs(baseline['xyz_m'][2]-.005)>.003:
            raise RuntimeError(f'폰이 초기 {args.source} 위치에 있지 않습니다. 시험 장면을 새로 시작하세요.')
        records.append({'stage':'pawn_baseline','pose':baseline})
        if tracker.contacts is not None:
            initial=tracker.contacts.fresh()
            for _ in range(9):
                if any(p['kind']=='board' and p['pawn_body'] is not None for p in initial['pairs']):break
                initial=tracker.contacts.fresh()
            if not any(p['kind']=='board' and p['pawn_body'] is not None for p in initial['pairs']):
                raise RuntimeError('초기 폰-보드 접촉 이름을 확인하지 못했습니다. 팔은 움직이지 않습니다.')
            records.append({'stage':'contact_preflight','trace':str(tracker.contacts.path),'contacts':tracker.contacts.snapshot()})
            print('원본 메시 접촉 기록 준비:',tracker.contacts.path,flush=True)
        # Snapshot plan is re-derived from fresh measured joints before each stage.
        for index,(name,target) in enumerate(probe_targets(args.stop_height,args.grasp_height,args.safe_final_lift,source=args.source,full_board=args.full_board_test,continuous=continuous,grasp_xy_offset=grasp_xy_offset)):
            if index==1:
                if tracker.contacts is not None:tracker.contacts.stage='open'
                print('그리퍼 열기');records.append({'stage':'open','feedback':grip(sim,open_angle,True,quick=args.quick_checks,fast_pick=args.full_board_test)})
            if tracker.contacts is not None:tracker.contacts.stage=name
            print('실행:',name,flush=True)
            plan=probe_plan(model,name,target,sim.sample.copy(),args.lift_min_seconds,tool_yaw=tool_yaw,approach_min_seconds=args.approach_min_seconds,board_bounds=COMPACT_BOUNDS if args.full_board_test else None,continuous=continuous)
            plan['stage']=name
            monitor = None
            if args.full_board_test and (name.startswith('descend_') or name == 'grasp_height'):
                def monitor():
                    frame = tracker.contacts.latest if tracker.contacts is not None else None
                    now = sim.node.get_clock().now().nanoseconds / 1e9
                    if frame is not None and 0 <= now - frame['received_sim_s'] <= .15:
                        for pair in frame['pairs']:
                            if pair['pawn_body'] is None:
                                continue
                            if pair['kind'] == 'other':
                                raise RuntimeError('파지 접근 중 폰과 주변 기물 접촉: '
                                                   + ', '.join(pair['collision_names']))
                            if pair['kind'] in ('finger1', 'finger2') and any(
                                normal is not None and abs(normal[2]) >= .75
                                for normal in pair['normals_world']
                            ):
                                raise RuntimeError('파지 접근 중 열린 손가락이 폰 윗면에 닿았습니다.')
                    fingers = [sim.positions.get('gripper_joint_1', open_angle),
                               -sim.positions.get('gripper_joint_2', -open_angle)]
                    if max(abs(angle - open_angle) for angle in fingers) > .035:
                        raise RuntimeError(f'파지 접근 중 손가락이 열린 목표에서 벗어났습니다: {fingers}')
            if continuous and name == 'lift_clearance':
                last_pose_sequence = tracker.sequence

                def monitor():
                    nonlocal last_pose_sequence
                    if tracker.error:
                        raise RuntimeError(tracker.error)
                    if last_pose_sequence == tracker.sequence:
                        return
                    last_pose_sequence = tracker.sequence
                    expected_rise = model.forward(sim.sample)[2, 3] - args.grasp_height
                    if expected_rise >= .007:
                        check_lift(tracker.pose, baseline, expected_rise, allow_extra_rise=True)

            if args.full_board_test and name == 'hover':
                # Descent is re-planned from the measured entry pose.
                feedback=sim.execute(plan,model,monitor=monitor,wrist_tolerance_rad=.025,
                                     joint_tolerance_rad=.012,tcp_tolerance_m=.002,
                                     correction_board_bounds=COMPACT_BOUNDS,track_sim_progress=True)
            elif args.full_board_test and name == 'grasp_height':
                feedback=sim.execute(plan,model,monitor=monitor,correction_board_bounds=COMPACT_BOUNDS,
                                     track_sim_progress=True)
            else:
                feedback=sim.execute(plan,model,monitor=monitor)
            feedback['gripper_observed_rad']=[sim.positions.get('gripper_joint_1'),sim.positions.get('gripper_joint_2')]
            feedback['pawn_pose']=tracker.fresh()
            if tracker.contacts is not None:feedback['contacts']=tracker.contacts.snapshot()
            records.append({'stage':name,'plan':plan,'feedback':feedback})
            if name=='grasp_height':
                print('그리퍼 닫기. 접촉 시 목표각에 도달하지 않을 수 있습니다.')
                if tracker.contacts is not None:tracker.contacts.stage='close'
                closed=grip(sim,args.close_angle,False,quick=args.quick_checks,contacts=tracker.contacts,
                            require_side_contacts=args.full_board_test,fast_pick=args.full_board_test,
                            grip_under_head=kind in ("pawn", "rook", "bishop", "knight"),
                            max_upward_normal=.70 if kind == "rook" else .55)
                closed['pawn_pose']=tracker.fresh()
                if tracker.contacts is not None:
                    closed['contacts']=tracker.contacts.snapshot()
                    print('닫기 접촉 요약:',json.dumps(closed['contacts'],ensure_ascii=False),flush=True)
                records.append({'stage':'close','feedback':closed})
            if name.startswith(('test_lift','lift_')):
                if tracker.contacts is not None:tracker.contacts.stage=name+'_hold'
                print('폰 상승·유지 확인:',name,flush=True)
                try:
                    seconds = 0. if args.quick_checks else 3.
                    check=tracker.hold_check(baseline,float(target[2])-args.grasp_height,seconds=seconds)
                except Exception as e:
                    records.append({'stage':name+'_verification','status':'failed','reason':str(e),
                                    'pawn_pose':tracker.pose})
                    raise
                if tracker.contacts is not None:
                    check['contacts']=tracker.contacts.snapshot()
                    print('유지 후 접촉 요약:',json.dumps(check['contacts'],ensure_ascii=False),flush=True)
                records.append({'stage':name+'_verification','status':'passed','feedback':check})
                print('폰 위치 확인: 상승',round(check['rise_m']*1000,1),'mm',flush=True)
                if name==plans[-1]['stage'] and args.stop_height<.12:
                    from .carry_geometry import tallest_piece_top,check_clearance
                    clearance=check_clearance(check['pose'],tallest_piece_top(ROOT/'sim/models'))
                    records.append({'stage':'vertical_clearance','feedback':clearance})
                    print('기물 하단 여유 높이 확인:',round(clearance['pawn_lowest_z_m']*1000,1),'mm / 기준 기물 윗면',
                          round(clearance['reference_obstacle_top_m']*1000,1),'mm / 여유10mm',flush=True)
                    print('고립 장면의 수직 높이 검사이며 다른 기물/팔 메시 충돌 검증은 아닙니다.')
        records.append({'status':'simulator-pose-lift-hold-verified'})
        print('폰 모델 좌표 기준으로 상승·유지 확인 완료. 실제 접촉 모습도 화면에서 확인해 주세요. 카메라 검증은 아닙니다.')
        print('그리퍼는 닫힌 상태로 유지합니다.')
        return 0
    except (Exception,KeyboardInterrupt) as e:
        failure={'status':'blocked','reason':str(e)}
        if isinstance(e,GripFeedbackError):failure['gripper_feedback']=e.feedback
        if isinstance(e,ArmExecutionError):failure['arm_feedback']=e.feedback
        if tracker:failure['pawn_pose']=tracker.pose
        if tracker and tracker.contacts is not None:
            failure['contact_trace']=str(tracker.contacts.path)
            try:failure['contacts']=tracker.contacts.snapshot()
            except Exception as diagnostic_error:failure['contact_error']=str(diagnostic_error)
        records.append(failure)
        print('시험 중단:',e)
        if 'contacts' in failure:print('중단 접촉 요약:',json.dumps(failure['contacts'],ensure_ascii=False),flush=True)
        if sim is not None and sim.sample is not None:
            sim.pub.publish(sim.message(sim.sample,1.0))
        return 1
    finally:
        out.parent.mkdir(parents=True,exist_ok=True)
        log_text=json.dumps(records,indent=2)
        out.write_text(log_text,encoding='utf-8')
        out.with_name('grasp_probe_'+str(time.time_ns())+'.json').write_text(log_text,encoding='utf-8')
        if tracker:tracker.close()
        if sim:sim.close()

if __name__=='__main__':raise SystemExit(main())

