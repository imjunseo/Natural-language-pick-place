"""Preview/execute a single simulated OMX-F hover; not a grasp planner."""
import argparse
import hashlib
import json
import math
import re
import subprocess
import time
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from .arm_kinematics import ArmModel,NAMES

ROOT=Path(__file__).resolve().parents[1]

class ArmExecutionError(TimeoutError):
    def __init__(self,feedback):
        self.feedback=feedback
        super().__init__('목표 관절/팔 끝 위치 확인 시간 초과 / '+json.dumps(feedback,ensure_ascii=False))

JOINT_TOLERANCE_RAD = .005
TCP_TOLERANCE_M = .0007
CAMERA_PARK_TOLERANCES = dict(wrist_tolerance_rad=.06, joint_tolerance_rad=.04,
                              tcp_tolerance_m=.008, tool_direction_tolerance=.06)

def execution_feedback(model,observed,goal,target,elapsed,planned,wall,*,
                       wrist_tolerance_rad=JOINT_TOLERANCE_RAD,
                       joint_tolerance_rad=JOINT_TOLERANCE_RAD, tcp_tolerance_m=TCP_TOLERANCE_M,
                       tool_direction_tolerance=.015):
    observed=np.asarray(observed,dtype=float);goal=np.asarray(goal,dtype=float)
    target=np.asarray(target,dtype=float);tcp=model.forward(observed)
    joint_errors=np.abs(observed-goal)
    tcp_error=float(np.linalg.norm(tcp[:3,3]-target))
    direction_error=float(np.linalg.norm(tcp[:3,0]-[0,0,-1]))
    return {'observed_angles_rad':observed.tolist(),'target_angles_rad':goal.tolist(),
            'observed_tcp_xyz_m':tcp[:3,3].tolist(),'target_tcp_xyz_m':target.tolist(),
            'max_joint_error_rad':float(np.max(joint_errors)),'tcp_error_m':tcp_error,
            'joint_errors_rad':dict(zip(NAMES,joint_errors.tolist())),
            'wrist_tolerance_rad':wrist_tolerance_rad,
            'joint_tolerance_rad':joint_tolerance_rad,'tcp_tolerance_m':tcp_tolerance_m,
            'tool_direction_error':direction_error,'elapsed_sim_s':elapsed,
            'planned_sim_s':planned,'elapsed_wall_s':wall,
            'criteria':{'planned_time_complete':elapsed>=planned,'joint_error_ok':bool(np.max(joint_errors[:-1])<joint_tolerance_rad
                                              and joint_errors[-1]<wrist_tolerance_rad),
                        'tcp_error_ok':tcp_error<tcp_tolerance_m,'tool_direction_ok':direction_error<tool_direction_tolerance}}

def make_plan(model,target,start,terminal_zone=None,*,tool_yaw=None,min_seconds=8.,max_joint_speed=.25,board_bounds=None):
    start=np.asarray(start,dtype=float)
    goal=model.solve_vertical(target,start) if tool_yaw is None else model.solve_vertical(target,start,tool_yaw=tool_yaw)
    path_options = {} if board_bounds is None else {'board_bounds': board_bounds}
    checks=model.preview_path(start,goal,terminal_zone,**path_options)
    error=float(np.linalg.norm(model.forward(goal)[:3,3]-target))
    # Cubic interpolation with zero endpoint velocities peaks at 1.5*delta/T.
    rate=min(max_joint_speed,*model.speeds)
    duration=max(min_seconds,.1+1.5*float(np.max(np.abs(goal-start)))/rate)
    return {'joint_names':NAMES,'start_rad':start.tolist(),'target_rad':goal.tolist(),
            'target_xyz_m':[float(v) for v in target],'fk_target_xyz_m':model.forward(goal)[:3,3].tolist(),
            'fk_error_m':error,'duration_sim_s':duration,'checks':checks,
            'tool_frame':'end_effector_link','tool_direction':'local +X points world -Z',
            'scope':'hover only; no mesh/self collision check; no grasp'}

def straight_line_plan(model, target, start, tool_yaw, *, speed, board_bounds=None, min_seconds=8., max_joint_speed=.25):
    """Sample a straight TCP path with a smooth start and stop."""
    plan = make_plan(model, target, start, terminal_zone=target, tool_yaw=tool_yaw, board_bounds=board_bounds,
                     min_seconds=min_seconds, max_joint_speed=max_joint_speed)
    start_tcp = model.forward(start)[:3, 3]
    delta = np.asarray(target) - start_tcp
    distance = float(np.linalg.norm(delta))
    duration = max(plan['duration_sim_s'] - .1, 1.875 * distance / speed)
    count = max(2, math.ceil(distance / .004))
    times = np.linspace(0., 1., count + 1)
    angles = [np.asarray(start)]
    for fraction in times[1:]:
        progress = fraction**3 * (10 + fraction * (-15 + 6 * fraction))
        xyz = start_tcp + delta * progress
        angles.append(model.solve_vertical(xyz, angles[-1], tool_yaw=tool_yaw))
        if board_bounds is None:
            model.preview_path(angles[-2], angles[-1], target)
        else:
            model.preview_path(angles[-2], angles[-1], target, board_bounds=board_bounds)
    velocities = np.gradient(angles, duration / count, axis=0)
    velocities[[0, -1]] = 0.
    # Check the actual cubic segments, whose interior differs from linear joint interpolation.
    for index in range(count):
        dt = duration / count
        start_q, end_q = angles[index:index + 2]
        start_v, end_v = velocities[index:index + 2]
        for u in np.linspace(0., 1., 11):
            q = ((2*u**3 - 3*u**2 + 1) * start_q + (u**3 - 2*u**2 + u) * dt * start_v
                 + (-2*u**3 + 3*u**2) * end_q + (u**3 - u**2) * dt * end_v)
            goal = model.forward(q)[:3, 3]
            fraction = (index + u) / count
            progress = fraction**3 * (10 + fraction * (-15 + 6 * fraction))
            if np.linalg.norm(goal - (start_tcp + delta * progress)) > .0003:
                raise ValueError('직선 이동의 팔 끝 오차가 0.3mm를 초과합니다.')
    plan.update(duration_sim_s=duration + .1, path='straight-tcp', requested_speed_m_s=speed,
                waypoints=[{'time_sim_s': .1 + duration * float(t), 'positions_rad': q.tolist(),
                            'velocities_rad_s': v.tolist()}
                           for t, q, v in zip(times, angles, velocities)])
    return plan


class Simulator:
    def __init__(self,expected):
        import rclpy
        from rclpy.parameter import Parameter
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        from trajectory_msgs.msg import JointTrajectory
        from rcl_interfaces.srv import GetParameters
        self.ros=rclpy;self.sample=None;self.sequence=0;self.positions={};self.velocities={}
        rclpy.init()
        self.node=rclpy.create_node('chess_arm_hover',parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.node.create_subscription(JointState,'/joint_states',self.receive,qos_profile_sensor_data)
        self.pub=self.node.create_publisher(JointTrajectory,'/leader/joint_trajectory',10)
        try:
            client=self.node.create_client(GetParameters,'/robot_state_publisher/get_parameters')
            if not client.wait_for_service(timeout_sec=4):raise RuntimeError('robot_state_publisher가 없습니다.')
            req=GetParameters.Request();req.names=['robot_description']
            future=client.call_async(req)
            rclpy.spin_until_future_complete(self.node,future,timeout_sec=4)
            if not future.done() or future.result() is None:raise RuntimeError('실행 중 URDF 조회 실패')
            description=future.result().values[0].string_value
            self.robot_description=description
            plugins=[p.text for p in ET.fromstring(description).findall('.//ros2_control/hardware/plugin')]
            if 'gz_ros2_control/GazeboSimSystem' not in plugins:
                raise RuntimeError('Gazebo 제어 모델이 아닙니다. 이 코드는 실장비에서 실행하지 않습니다.')
            actual=ArmModel(description)
            if not np.allclose(actual.origins,expected.origins) or not np.allclose(actual.limits,expected.limits):
                raise RuntimeError('실행 중 모델과 저장 URDF의 관절 기하/한계가 다릅니다.')
            deadline = time.monotonic() + 12
            while True:
                clock_ready = self.node.get_clock().now().nanoseconds > 0
                motion_ready = self.sample is not None and self.pub.get_subscription_count() > 0
                if clock_ready and motion_ready:
                    break
                if time.monotonic() >= deadline:
                    if not clock_ready:
                        raise TimeoutError('12초 안에 시뮬레이션 /clock을 수신하지 못했습니다. Gazebo가 실행 중인지 확인하세요.')
                    raise TimeoutError('관절 상태 또는 /leader/joint_trajectory 구독자 대기 시간 초과')
                rclpy.spin_once(self.node, timeout_sec=.1)
        except BaseException:
            self.close();raise
    def receive(self,msg):
        positions=dict(zip(msg.name,msg.position))
        self.positions=positions
        self.velocities=dict(zip(msg.name,msg.velocity))
        if all(n in positions and math.isfinite(positions[n]) for n in NAMES):
            self.sample=np.array([positions[n] for n in NAMES]);self.sequence+=1
    def message(self,goal,duration,start=None,*,waypoints=None):
        from trajectory_msgs.msg import JointTrajectory,JointTrajectoryPoint
        msg=JointTrajectory();msg.joint_names=NAMES
        points = [(angles, seconds, [0.0]*5)
                  for angles, seconds in ([(start,.1)] if start is not None else [])+[(goal,duration)]]
        if waypoints is not None:
            points = [(p['positions_rad'], p['time_sim_s'], p['velocities_rad_s']) for p in waypoints]
        for angles, seconds, velocities in points:
            point=JointTrajectoryPoint();point.positions=[float(v) for v in angles]
            point.velocities=[float(v) for v in velocities]
            point.time_from_start.sec=int(seconds);point.time_from_start.nanosec=int((seconds-int(seconds))*1e9)
            msg.points.append(point)
        return msg
    def execute(self,plan,model,*,monitor=None,wrist_tolerance_rad=JOINT_TOLERANCE_RAD,
                joint_tolerance_rad=JOINT_TOLERANCE_RAD,tcp_tolerance_m=TCP_TOLERANCE_M,
                correction_board_bounds=None, track_sim_progress=False, tool_direction_tolerance=.015):
        goal=np.array(plan['target_rad']);target=np.array(plan['target_xyz_m'])
        sim_start=self.node.get_clock().now().nanoseconds/1e9
        self.pub.publish(self.message(goal,plan['duration_sim_s'],self.sample,waypoints=plan.get('waypoints')))
        wall_start=time.monotonic()
        deadline=wall_start+plan['duration_sim_s']*8+40
        planned=plan['duration_sim_s']
        grasp_correction = correction_board_bounds is not None and plan.get('stage') == 'grasp_height'
        correction_joint_limit, correction_tcp_limit = (.045, .006) if grasp_correction else (.20, .012)
        correction_low_margin = .0005 if grasp_correction else .005
        sim_deadline=planned+(3. if grasp_correction else 10.)
        correction_count=0
        max_corrections = 2
        previous_correction_error = math.inf
        stable=0;last=self.sequence
        last_progress_wall=wall_start
        last_progress_sim=0.
        try:
            while time.monotonic() < (last_progress_wall + 15. if track_sim_progress else deadline):
                self.ros.spin_once(self.node,timeout_sec=.1)
                if monitor is not None:monitor()
                if self.sequence==last:continue
                last=self.sequence
                elapsed=self.node.get_clock().now().nanoseconds/1e9-sim_start
                if elapsed > last_progress_sim:
                    last_progress_wall=time.monotonic()
                    last_progress_sim=elapsed
                feedback=execution_feedback(model,self.sample,goal,target,elapsed,
                    planned,time.monotonic()-wall_start,
                    wrist_tolerance_rad=wrist_tolerance_rad,
                    joint_tolerance_rad=joint_tolerance_rad,tcp_tolerance_m=tcp_tolerance_m,
                    tool_direction_tolerance=tool_direction_tolerance)
                if elapsed > sim_deadline:
                    break
                stable=stable+1 if all(feedback['criteria'].values()) else 0
                if stable>=3:
                    return {'observed_angles_rad':feedback['observed_angles_rad'],
                            'observed_tcp_xyz_m':feedback['observed_tcp_xyz_m'],
                            'observed_tcp_error_m':feedback['tcp_error_m'],
                            'correction_sent':correction_count > 0, 'correction_count':correction_count}
                if (correction_board_bounds is not None and correction_count < max_corrections
                        and elapsed >= planned+.5 and not all(feedback['criteria'].values())
                        and feedback['max_joint_error_rad'] <= correction_joint_limit
                        and feedback['tcp_error_m'] <= correction_tcp_limit
                        and feedback['tcp_error_m'] < .75 * previous_correction_error
                        and feedback['observed_tcp_xyz_m'][2] >= target[2] - correction_low_margin
                        and (not grasp_correction
                             or np.linalg.norm(np.asarray(feedback['observed_tcp_xyz_m'][:2]) - target[:2]) <= .00175)):
                    model.preview_path(self.sample,goal,terminal_zone=target,
                                       board_bounds=correction_board_bounds)
                    correction_seconds = .8 if grasp_correction else 1.2
                    self.pub.publish(self.message(goal,correction_seconds,self.sample))
                    planned=elapsed+correction_seconds
                    sim_deadline=planned+2.
                    correction_count+=1
                    previous_correction_error=feedback['tcp_error_m']
                    print(f"{plan.get('stage', '목표')} 자세 보정",flush=True)
            elapsed=self.node.get_clock().now().nanoseconds/1e9-sim_start
            feedback=execution_feedback(model,self.sample,goal,target,
                elapsed,planned,time.monotonic()-wall_start,
                wrist_tolerance_rad=wrist_tolerance_rad,
                joint_tolerance_rad=joint_tolerance_rad,tcp_tolerance_m=tcp_tolerance_m,
                    tool_direction_tolerance=tool_direction_tolerance)
            feedback['correction_sent']=correction_count > 0
            feedback['correction_count']=correction_count
            if track_sim_progress and elapsed <= sim_deadline:
                feedback['timeout_reason']='simulation_clock_or_joint_feedback_stalled'
            raise ArmExecutionError(feedback)
        except BaseException:
            # Best-effort hold at latest measured pose; scene must be inspected after failure.
            if self.sample is not None:self.pub.publish(self.message(self.sample,1.0))
            raise
    def close(self):
        self.node.destroy_node();self.ros.shutdown()

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--urdf',default='runs/omx_f.urdf')
    p.add_argument('--square',default='e2')
    p.add_argument('--height',type=float,default=.12,help='월드 기준 TCP 높이(m); hover는 0.10~0.20만 허용')
    p.add_argument('--camera-park', action='store_true', help='전체 배치의 카메라 촬영 자세')
    p.add_argument('--full-board-test', action='store_true', help='M-210 전체 배치 위 접근 시험')
    p.add_argument('--execute',action='store_true',help='실행 중 Gazebo 모델 확인 후 관절 명령 전송')
    args=p.parse_args()
    sim=None
    try:
        if not .10<=args.height<=.20:raise ValueError('hover 높이는 0.10~0.20m 범위입니다.')
        data=json.loads((ROOT/'sim/square_centers.json').read_text())
        if args.square not in data['squares']:raise ValueError('체스 칸 이름이 잘못되었습니다.')
        raw=Path(args.urdf).read_text();model=ArmModel(raw)
        square=data['squares'][args.square];target=np.array([square['x'],square['y'],args.height])
        plan_options = {}
        if args.full_board_test:
            from .prepare_robot_world import COMPACT_BOUNDS, COMPACT_CAMERA_PARK, COMPACT_WORLD, compact_square
            target[:2] = compact_square(args.square)
            if args.height < .12:
                raise ValueError('전체 배치 접근은 TCP 높이 120mm 이상에서 시작합니다.')
            plan_options.update(tool_yaw=math.pi / 2, board_bounds=COMPACT_BOUNDS)
            if args.camera_park:
                target = np.array(COMPACT_CAMERA_PARK)
                plan_options.update(tool_yaw=None, min_seconds=.9, max_joint_speed=1.55)
            if args.execute:
                topics = subprocess.run(['gz', 'topic', '-l'], check=True, capture_output=True,
                                        text=True, timeout=15).stdout
                worlds = set(re.findall(r'^/world/([^/]+)/stats$', topics, re.MULTILINE))
                if worlds != {COMPACT_WORLD}:
                    raise RuntimeError('Gazebo에서 --full-board-test 장면 하나를 실행하세요.')
        if args.execute:sim=Simulator(model)
        start=sim.sample.copy() if sim else np.zeros(5)
        plan=make_plan(model,target,start,**plan_options)
        plan.update(square=args.square,urdf_sha256=hashlib.sha256(raw.encode()).hexdigest(),
                    mode='gazebo-hover' if sim else 'preview-assuming-zero-joints')
        out=ROOT/'runs/arm_approach.json';out.parent.mkdir(parents=True,exist_ok=True)
        out.write_text(json.dumps(plan,indent=2),encoding='utf-8')
        print('목표 TCP(m):',plan['target_xyz_m'])
        print('목표 관절각(rad):',[round(v,5) for v in plan['target_rad']])
        print('이동 시간(시뮬레이션 초):',round(plan['duration_sim_s'],1))
        print('접근 위치만 검사하며 말 파지 및 메시 충돌 검사는 아직 수행하지 않습니다.')
        if sim:
            if args.full_board_test and args.camera_park:
                plan['stage'] = 'camera_park'
                plan['feedback'] = sim.execute(
                    plan, model, **CAMERA_PARK_TOLERANCES,
                    correction_board_bounds=COMPACT_BOUNDS, track_sim_progress=True)
            else:
                plan['feedback'] = sim.execute(plan, model)
            plan['status']='feedback-verified'
            print('팔 끝 도착 확인:',plan['feedback']['observed_tcp_xyz_m'])
            out.write_text(json.dumps(plan,indent=2),encoding='utf-8')
        else:print('계산만 완료했습니다. --execute를 지정해야 Gazebo에 명령을 보냅니다.')
        return 0
    except (Exception,KeyboardInterrupt) as e:
        print('접근 중단:',e);return 1
    finally:
        if sim:sim.close()

if __name__=='__main__':raise SystemExit(main())

