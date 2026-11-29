"""Preview/execute a single simulated OMX-F hover; not a grasp planner."""
import argparse
import hashlib
import json
import math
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

def execution_feedback(model,observed,goal,target,elapsed,planned,wall):
    observed=np.asarray(observed,dtype=float);goal=np.asarray(goal,dtype=float)
    target=np.asarray(target,dtype=float);tcp=model.forward(observed)
    joint_error=float(np.max(np.abs(observed-goal)))
    tcp_error=float(np.linalg.norm(tcp[:3,3]-target))
    direction_error=float(np.linalg.norm(tcp[:3,0]-[0,0,-1]))
    return {'observed_angles_rad':observed.tolist(),'target_angles_rad':goal.tolist(),
            'observed_tcp_xyz_m':tcp[:3,3].tolist(),'target_tcp_xyz_m':target.tolist(),
            'max_joint_error_rad':joint_error,'tcp_error_m':tcp_error,
            'tool_direction_error':direction_error,'elapsed_sim_s':elapsed,
            'planned_sim_s':planned,'elapsed_wall_s':wall,
            'criteria':{'planned_time_complete':elapsed>=planned,'joint_error_ok':joint_error<.005,
                        'tcp_error_ok':tcp_error<.0007,'tool_direction_ok':direction_error<.015}}

def make_plan(model,target,start,terminal_zone=None):
    start=np.asarray(start,dtype=float)
    goal=model.solve_vertical(target,start)
    checks=model.preview_path(start,goal,terminal_zone)
    error=float(np.linalg.norm(model.forward(goal)[:3,3]-target))
    # Cubic interpolation with zero endpoint velocities peaks at 1.5*delta/T.
    rate=min(.25,*model.speeds)
    duration=max(8.0,.1+1.5*float(np.max(np.abs(goal-start)))/rate)
    return {'joint_names':NAMES,'start_rad':start.tolist(),'target_rad':goal.tolist(),
            'target_xyz_m':[float(v) for v in target],'fk_target_xyz_m':model.forward(goal)[:3,3].tolist(),
            'fk_error_m':error,'duration_sim_s':duration,'checks':checks,
            'tool_frame':'end_effector_link','tool_direction':'local +X points world -Z',
            'scope':'hover only; no mesh/self collision check; no grasp'}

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
            end=time.monotonic()+5
            while self.sample is None or self.pub.get_subscription_count()==0:
                if time.monotonic()>end:raise TimeoutError('관절 상태 또는 /leader/joint_trajectory 구독자 대기 시간 초과')
                rclpy.spin_once(self.node,timeout_sec=.1)
            if self.node.get_clock().now().nanoseconds==0:raise RuntimeError('시뮬레이션 /clock 수신을 확인하세요.')
        except BaseException:
            self.close();raise
    def receive(self,msg):
        positions=dict(zip(msg.name,msg.position))
        self.positions=positions
        self.velocities=dict(zip(msg.name,msg.velocity))
        if all(n in positions and math.isfinite(positions[n]) for n in NAMES):
            self.sample=np.array([positions[n] for n in NAMES]);self.sequence+=1
    def message(self,goal,duration,start=None):
        from trajectory_msgs.msg import JointTrajectory,JointTrajectoryPoint
        msg=JointTrajectory();msg.joint_names=NAMES
        for angles,seconds in ([(start,.1)] if start is not None else [])+[(goal,duration)]:
            point=JointTrajectoryPoint();point.positions=[float(v) for v in angles];point.velocities=[0.0]*5
            point.time_from_start.sec=int(seconds);point.time_from_start.nanosec=int((seconds-int(seconds))*1e9)
            msg.points.append(point)
        return msg
    def execute(self,plan,model):
        goal=np.array(plan['target_rad']);target=np.array(plan['target_xyz_m'])
        sim_start=self.node.get_clock().now().nanoseconds/1e9
        self.pub.publish(self.message(goal,plan['duration_sim_s'],self.sample))
        wall_start=time.monotonic()
        deadline=wall_start+plan['duration_sim_s']*5+15
        stable=0;last=self.sequence
        try:
            while time.monotonic()<deadline:
                self.ros.spin_once(self.node,timeout_sec=.1)
                if self.sequence==last:continue
                last=self.sequence
                tcp=model.forward(self.sample)
                elapsed=self.node.get_clock().now().nanoseconds/1e9-sim_start
                good=(elapsed>=plan['duration_sim_s'] and np.max(np.abs(self.sample-goal))<.005
                      and np.linalg.norm(tcp[:3,3]-target)<.0007
                      and np.linalg.norm(tcp[:3,0]-[0,0,-1])<.015)
                stable=stable+1 if good else 0
                if stable>=3:
                    return {'observed_angles_rad':self.sample.tolist(),'observed_tcp_xyz_m':tcp[:3,3].tolist(),
                            'observed_tcp_error_m':float(np.linalg.norm(tcp[:3,3]-target))}
            elapsed=self.node.get_clock().now().nanoseconds/1e9-sim_start
            raise ArmExecutionError(execution_feedback(model,self.sample,goal,target,
                elapsed,plan['duration_sim_s'],time.monotonic()-wall_start))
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
    p.add_argument('--execute',action='store_true',help='실행 중 Gazebo 모델 확인 후 관절 명령 전송')
    args=p.parse_args()
    sim=None
    try:
        if not .10<=args.height<=.20:raise ValueError('hover 높이는 0.10~0.20m 범위입니다.')
        data=json.loads((ROOT/'sim/square_centers.json').read_text())
        if args.square not in data['squares']:raise ValueError('체스 칸 이름이 잘못되었습니다.')
        raw=Path(args.urdf).read_text();model=ArmModel(raw)
        square=data['squares'][args.square];target=np.array([square['x'],square['y'],args.height])
        if args.execute:sim=Simulator(model)
        start=sim.sample.copy() if sim else np.zeros(5)
        plan=make_plan(model,target,start)
        plan.update(square=args.square,urdf_sha256=hashlib.sha256(raw.encode()).hexdigest(),
                    mode='gazebo-hover' if sim else 'preview-assuming-zero-joints')
        out=ROOT/'runs/arm_approach.json';out.parent.mkdir(parents=True,exist_ok=True)
        out.write_text(json.dumps(plan,indent=2),encoding='utf-8')
        print('목표 TCP(m):',plan['target_xyz_m'])
        print('목표 관절각(rad):',[round(v,5) for v in plan['target_rad']])
        print('이동 시간(시뮬레이션 초):',round(plan['duration_sim_s'],1))
        print('접근 위치만 검사하며 말 파지 및 메시 충돌 검사는 아직 수행하지 않습니다.')
        if sim:
            plan['feedback']=sim.execute(plan,model)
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

