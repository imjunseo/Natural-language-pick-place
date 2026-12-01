"""Inspect an already-held simulated pawn. Never sends a movement/grip command."""
import argparse
import json
import math
import time
from pathlib import Path
import numpy as np
from .arm_approach import ROOT,Simulator
from .arm_kinematics import ArmModel
from .grasp_probe import check_scene
from .object_feedback import PawnTracker
from .original_contacts import original_mesh_info
from .carry_geometry import check_clearance,tallest_piece_top

def static_status(initial,pose,initial_tcp,tcp,obstacle_top):
    cosine=pose['upright_cos']
    if not math.isfinite(cosine) or cosine<math.cos(math.radians(20)):
        raise RuntimeError('현재 유지 검사: 폰 기울기가 20도 이상입니다.')
    clearance=check_clearance(pose,obstacle_top)
    tcp_drift=float(np.linalg.norm(np.array(tcp)-initial_tcp))
    relative_drift=float(np.linalg.norm(
        (np.array(pose['xyz_m'])-tcp)-(np.array(initial['xyz_m'])-initial_tcp)))
    if tcp_drift>.001:raise RuntimeError(f'현재 유지 검사: TCP가 {tcp_drift*1000:.2f}mm 움직였습니다.')
    if relative_drift>.002:raise RuntimeError(f'현재 유지 검사: 폰의 TCP 상대 위치가 {relative_drift*1000:.2f}mm 변했습니다.')
    return {'tilt_deg':math.degrees(math.acos(max(-1,min(1,cosine)))),
            'tcp_drift_m':tcp_drift,'relative_translation_drift_m':relative_drift,
            **clearance}

def inspect_current(sim,model,tracker,seconds=5.,obstacle_top=.05):
    if not math.isfinite(seconds) or (seconds != 0 and not 3<=seconds<=10):
        raise ValueError('유지 검사는 3~10 시뮬레이션 초입니다.')
    minimum_samples = 3 if seconds == 0 else 20
    minimum_contacts = 3 if seconds == 0 else 10
    if tracker.contacts is None:raise RuntimeError('현재 유지 검사에는 접촉 센서가 필요합니다.')
    tracker.contacts.stage='read_only_hold_inspection'
    initial=tracker.fresh();tcp0=model.forward(sim.sample)[:3,3]
    static_status(initial,initial,tcp0,tcp0,obstacle_top)
    begin=sim.node.get_clock().now().nanoseconds/1e9;deadline=time.monotonic()+60
    pose_samples=0;contact_samples=0;both=0;board=0;previous=-1
    maximum_tilt=0.;maximum_drift=0.;minimum_bottom=math.inf
    while time.monotonic()<deadline:
        pose=tracker.fresh();now=sim.node.get_clock().now().nanoseconds/1e9
        if now<begin:raise RuntimeError('검사 중 시뮬레이션 시간이 되돌아갔습니다.')
        tcp=model.forward(sim.sample)[:3,3]
        last=static_status(initial,pose,tcp0,tcp,obstacle_top);pose_samples+=1
        maximum_tilt=max(maximum_tilt,last['tilt_deg'])
        maximum_drift=max(maximum_drift,last['relative_translation_drift_m'])
        minimum_bottom=min(minimum_bottom,last['pawn_lowest_z_m'])
        if tracker.contacts.error:raise RuntimeError('접촉 기록 오류: '+tracker.contacts.error)
        frame=tracker.contacts.latest
        if frame is None or not 0<=now-frame['received_sim_s']<=.15:
            raise RuntimeError('현재 유지 검사: 최신 접촉 데이터를 받지 못했습니다.')
        if tracker.contacts.sequence!=previous:
            previous=tracker.contacts.sequence;contact_samples+=1
            kinds={p['kind'] for p in frame['pairs'] if p['pawn_body'] is not None}
            both+=int('finger1' in kinds and 'finger2' in kinds)
            board+=int('board' in kinds)
        if now-begin>=seconds and pose_samples>=minimum_samples and (seconds != 0 or contact_samples>=minimum_contacts):
            if contact_samples<minimum_contacts:raise RuntimeError('현재 유지 검사: 접촉 샘플 수가 부족합니다.')
            if both/contact_samples<.95:raise RuntimeError('현재 유지 검사: 양쪽 접촉 유지 비율이 95% 미만입니다.')
            if board:raise RuntimeError('현재 유지 검사 중 폰-보드 접촉이 보고됐습니다.')
            return {'status':'read-only-contact-samples-verified' if seconds == 0 else 'read-only-static-hold-verified','hold_sim_s':now-begin,
                    'pose_samples':pose_samples,'contact_samples':contact_samples,
                    'both_contact_fraction':both/contact_samples,'max_tilt_deg':maximum_tilt,
                    'max_relative_translation_drift_m':maximum_drift,
                    'minimum_pawn_bottom_m':minimum_bottom,'final_pose':pose,
                    'final_tcp_xyz_m':tcp.tolist(),
                    'scope':'current static hold only; not transport or placement verification'}
    raise TimeoutError('현재 유지 검사: 60초 안에 시뮬레이션 유지 시간을 확인하지 못했습니다.')

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--seconds',type=float,default=5.)
    p.add_argument('--urdf',default='runs/omx_f.urdf')
    args=p.parse_args()
    if not math.isfinite(args.seconds) or not 3<=args.seconds<=10:p.error('--seconds 범위: 3~10')
    sim=None;tracker=None;result={}
    try:
        check_scene();model=ArmModel(Path(args.urdf).read_text());sim=Simulator(model)
        info=original_mesh_info(sim.robot_description)
        tracker=PawnTracker(sim,ROOT/'runs/hold_inspect_bridge.log',with_contacts=True,model=model)
        tracker.contacts.fresh()
        print('현재 자세 읽기 전용 검사: 팔/그리퍼 명령 전송 없음',flush=True)
        result=inspect_current(sim,model,tracker,args.seconds,tallest_piece_top(ROOT/'sim/models'))
        result['original_mesh']=info
        print('현재 높이 유지 검사 통과:',json.dumps(result,ensure_ascii=False),flush=True)
        return 0
    except (Exception,KeyboardInterrupt) as e:
        result={'status':'not-verified','reason':str(e),'pose':tracker.pose if tracker else None}
        print('현재 높이 유지 검사 미통과:',e,flush=True)
        return 1
    finally:
        if tracker and tracker.contacts:result['contact_trace']=str(tracker.contacts.path)
        out=ROOT/'runs/hold_inspect.json';out.parent.mkdir(parents=True,exist_ok=True)
        text=json.dumps(result,indent=2,ensure_ascii=False)
        out.write_text(text);out.with_name('hold_inspect_'+str(time.time_ns())+'.json').write_text(text)
        if tracker:tracker.close()
        if sim:sim.close()

if __name__=='__main__':raise SystemExit(main())
