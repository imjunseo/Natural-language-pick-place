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
from .arm_approach import Simulator,make_plan,ROOT
from .object_feedback import PawnTracker

OPEN=.25
CLOSE=.10
GRASP_Z=.015

def check_scene():
    result=subprocess.run(['gz','topic','-l'],capture_output=True,text=True,timeout=8)
    worlds=set(re.findall(r'^/world/([^/]+)/stats$',result.stdout,re.M))
    if result.returncode or worlds!={'chess_grasp_test'}:
        raise RuntimeError('동적 폰 시험 장면 하나만 실행해야 합니다: bash sim/start_robot.sh --grasp-test; 감지된 world='+str(worlds))

def grip(sim,angle,require_target):
    from trajectory_msgs.msg import JointTrajectory,JointTrajectoryPoint
    msg=JointTrajectory();msg.joint_names=['gripper_joint_1']
    pt=JointTrajectoryPoint();pt.positions=[angle];pt.velocities=[0.0];pt.time_from_start.sec=2
    msg.points=[pt]
    begin=sim.node.get_clock().now().nanoseconds/1e9
    sim.pub.publish(msg)
    deadline=time.monotonic()+35
    while time.monotonic()<deadline:
        sim.ros.spin_once(sim.node,timeout_sec=.1)
        if sim.node.get_clock().now().nanoseconds/1e9-begin<4:continue
        a=sim.positions.get('gripper_joint_1',float('nan'));b=sim.positions.get('gripper_joint_2',float('nan'))
        if not math.isfinite(a) or not math.isfinite(b):raise RuntimeError('그리퍼 피드백 미수신')
        if abs(a+b)>.03:raise RuntimeError('양쪽 그리퍼 연동값 불일치')
        if require_target and abs(a-angle)>.01:continue
        if not require_target and not .05<=a<=.27:raise RuntimeError('닫기 후 그리퍼 각도가 예상 범위를 벗어났습니다.')
        # Contact may prevent reaching the close target; no force/contact claim is made.
        return {'target_rad':angle,'observed_rad':[a,b],'contact_verified':False}
    raise TimeoutError('그리퍼 동작/시뮬레이션 시간 대기 초과')

def probe_targets():
    data=json.loads((ROOT/'sim/square_centers.json').read_text())['squares']['e2']
    return [(name,np.array([data['x'],data['y'],z])) for name,z in
            [('hover',.12),('descend_80mm',.08),('descend_50mm',.05),('grasp_height',GRASP_Z),
             ('test_lift_5mm',GRASP_Z+.005),('lift_50mm',.05),('lift_80mm',.08),('lift_120mm',.12)]]

def build_preview(model,start):
    plans=[];q=np.array(start,dtype=float)
    for name,target in probe_targets():
        plan=make_plan(model,target,q,terminal_zone=target)
        plan['stage']=name;plan['scope']='isolated pawn contact probe; mesh/self collision not checked'
        plans.append(plan);q=np.array(plan['target_rad'])
    return plans

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--urdf',default='runs/omx_f.urdf')
    p.add_argument('--execute',action='store_true')
    p.add_argument('--release',action='store_true',help='시험 후 현재 위치에서 그리퍼 열기만 실행. 물체가 떨어질 수 있음')
    args=p.parse_args();sim=None;tracker=None;records=[]
    out=ROOT/'runs/grasp_probe.json'
    try:
        model=ArmModel(Path(args.urdf).read_text())
        if args.execute:
            check_scene();sim=Simulator(model)
        if args.release:
            if not sim:raise ValueError('--release에는 --execute가 필요합니다.')
            records.append({'stage':'release','feedback':grip(sim,OPEN,True)})
            return 0
        plans=build_preview(model,sim.sample.copy() if sim else np.zeros(5))
        print('시험: e2 폰 하나 / 동적 물리 접촉 / 그리퍼 열기 0.25rad, 닫기 목표 0.10rad')
        print('TCP 파지 높이:',GRASP_Z,'m; 접근·상승 높이: 0.12m')
        if not sim:
            records.extend(plans)
            print('계산만 완료. --execute일 때 관절 명령을 전송합니다. 실제 파지 여부는 화면으로 확인해야 합니다.')
            return 0
        tracker=PawnTracker(sim,ROOT/'runs/grasp_pose_bridge.log')
        baseline=tracker.fresh()
        expected=np.array([.1025,-.0175,.005])
        if np.linalg.norm(np.array(baseline['xyz_m'])[:2]-expected[:2])>.003 or abs(baseline['xyz_m'][2]-.005)>.003:
            raise RuntimeError('폰이 초기 e2 위치에 있지 않습니다. 시험 장면을 새로 시작하세요.')
        records.append({'stage':'pawn_baseline','pose':baseline})
        # Snapshot plan is re-derived from fresh measured joints before each stage.
        for index,(name,target) in enumerate(probe_targets()):
            if index==1:
                print('그리퍼 열기');records.append({'stage':'open','feedback':grip(sim,OPEN,True)})
            print('실행:',name,flush=True)
            plan=make_plan(model,target,sim.sample.copy(),terminal_zone=target)
            feedback=sim.execute(plan,model)
            feedback['gripper_observed_rad']=[sim.positions.get('gripper_joint_1'),sim.positions.get('gripper_joint_2')]
            feedback['pawn_pose']=tracker.fresh()
            records.append({'stage':name,'plan':plan,'feedback':feedback})
            if name=='grasp_height':
                print('그리퍼 닫기. 접촉 시 목표각에 도달하지 않을 수 있습니다.')
                closed=grip(sim,CLOSE,False)
                closed['pawn_pose']=tracker.fresh()
                records.append({'stage':'close','feedback':closed})
            if name.startswith(('test_lift','lift_')):
                print('폰 상승·유지 확인:',name,flush=True)
                try:
                    check=tracker.hold_check(baseline,float(target[2])-GRASP_Z)
                except Exception as e:
                    records.append({'stage':name+'_verification','status':'failed','reason':str(e),
                                    'pawn_pose':tracker.pose})
                    raise
                records.append({'stage':name+'_verification','status':'passed','feedback':check})
                print('폰 위치 확인: 상승',round(check['rise_m']*1000,1),'mm',flush=True)
        records.append({'status':'simulator-pose-lift-hold-verified'})
        print('폰 모델 좌표 기준으로 상승·유지 확인 완료. 실제 접촉 모습도 화면에서 확인해 주세요. 카메라 검증은 아닙니다.')
        print('그리퍼는 닫힌 상태로 유지합니다.')
        return 0
    except (Exception,KeyboardInterrupt) as e:
        records.append({'status':'blocked','reason':str(e)})
        print('시험 중단:',e)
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
