"""Read-only Gazebo pawn pose feedback (simulator truth, not camera vision)."""
import math
import os
import signal
import subprocess
import time
import numpy as np

def pose_values(msg):
    p=msg.pose.position;q=msg.pose.orientation
    values=np.array([p.x,p.y,p.z,q.x,q.y,q.z,q.w],dtype=float)
    if not np.isfinite(values).all():raise ValueError('폰 위치/회전 값이 유효하지 않습니다.')
    norm=np.linalg.norm(values[3:])
    if norm<1e-6:raise ValueError('폰 회전값이 유효하지 않습니다.')
    values[3:]/=norm
    upright=1-2*(values[3]**2+values[4]**2)
    return {'xyz_m':values[:3].tolist(),'quaternion_xyzw':values[3:].tolist(),
            'upright_cos':float(upright),'frame':msg.header.frame_id}

def check_lift(pose,baseline,expected_rise,*,allow_extra_rise=False):
    current=np.array(pose['xyz_m']);initial=np.array(baseline['xyz_m'])
    rise=float(current[2]-initial[2]);side=float(np.linalg.norm(current[:2]-initial[:2]))
    if rise<max(.003,expected_rise-.004) or (not allow_extra_rise and rise-expected_rise>.004):
        raise RuntimeError(f'폰 들기/유지 실패: 예상 상승 {expected_rise*1000:.1f}mm, 실제 {rise*1000:.1f}mm')
    if side>.008:raise RuntimeError(f'폰이 옆으로 밀렸습니다: {side*1000:.1f}mm')
    if pose['upright_cos']<math.cos(math.radians(20)):raise RuntimeError('폰이 20도 이상 기울었습니다.')
    return {'rise_m':rise,'horizontal_shift_m':side,'pose':pose,'source':'Gazebo model pose; not camera'}

class PawnTracker:
    def __init__(self,sim,log_path,with_contacts=False,model=None,*,entity="white_pawn_e2",full_board=False):
        from geometry_msgs.msg import PoseStamped
        from rclpy.qos import qos_profile_sensor_data
        self.sim=sim;self.pose=None;self.error=None;self.sequence=0;self.pose_received_sim_s=None
        self.contacts=None
        self.model=model
        self.entity=entity
        self.pawn_geometry = {}
        if full_board:
            from .compact_pieces import PROFILES
            profile = PROFILES[entity.split('_')[1]]
            self.pawn_geometry = {'pawn_height_m': profile[-1][0] / 1000,
                                  'pawn_radius_m': max(radius + abs(offset) for _, radius, offset in profile) / 1000}
        suffix='' if entity=='white_pawn_e2' else '/'+entity
        pose_topic='/chess/grasp_pawn_pose'+suffix
        self.contact_topic='/chess/grasp_contacts'+suffix
        self.sub=sim.node.create_subscription(PoseStamped,pose_topic,self.receive,qos_profile_sensor_data)
        self.log=open(log_path,'a',encoding='utf-8')
        self.bridge=None
        try:
            command=['ros2','run','ros_gz_bridge','parameter_bridge',
                pose_topic+'@geometry_msgs/msg/PoseStamped[gz.msgs.Pose']
            if with_contacts:
                from .original_contacts import ContactRecorder
                self.contacts=ContactRecorder(self,log_path.with_name('original_contacts_'+str(time.time_ns())+'.jsonl'),model)
                command.append(self.contact_topic+'@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts')
            self.bridge=subprocess.Popen(command,stdout=self.log,stderr=subprocess.STDOUT,start_new_session=True)
        except BaseException:
            self.close();raise
    def receive(self,msg):
        # Dedicated publisher emits ONLY the top-level pawn model relative to its world parent.
        # Gazebo may omit the root world's frame string.
        if msg.header.frame_id not in ('','world','chess_grasp_test','chess_full_board_test'):
            self.error='폰 pose 기준 프레임이 예상과 다릅니다: '+msg.header.frame_id
            return
        try:
            self.pose={**pose_values(msg), **self.pawn_geometry};self.sequence+=1
            self.pose_received_sim_s=self.sim.node.get_clock().now().nanoseconds/1e9
        except ValueError as e:self.error=str(e)
    def fresh(self,timeout=5):
        previous=self.sequence;end=time.monotonic()+timeout
        while self.sequence==previous:
            if self.error:raise RuntimeError(self.error)
            if self.bridge.poll() is not None:raise RuntimeError('폰 pose 브리지 종료. runs/grasp_pose_bridge.log 확인')
            if time.monotonic()>end:raise TimeoutError('폰 pose 미수신. git pull 후 --grasp-test 장면을 다시 시작하세요.')
            self.sim.ros.spin_once(self.sim.node,timeout_sec=.1)
        return dict(self.pose)
    def hold_check(self,baseline,expected_rise,seconds=3):
        end=time.monotonic()+30
        begin=None
        reference=None
        samples=0
        verify_contact=False
        contact_samples=set()
        while time.monotonic()<end:
            pose=self.fresh()
            now=self.sim.node.get_clock().now().nanoseconds/1e9
            result=check_lift(pose,baseline,expected_rise,allow_extra_rise=self.model is not None)
            relative=np.array(pose['xyz_m'])
            if self.model is not None:
                tcp=self.model.forward(self.sim.sample)
                relative=tcp[:3,:3].T @ (relative-tcp[:3,3])
            if begin is None:
                begin=now
                reference=relative
            if now<begin:
                raise RuntimeError('유지 검사 중 시뮬레이션 시간이 되돌아갔습니다.')
            drift=float(np.linalg.norm(relative-reference))
            if drift>.002:
                raise RuntimeError(f'유지 중 폰 위치가 {drift*1000:.1f}mm 변했습니다.')
            if self.contacts is not None and result['rise_m']-expected_rise>.004:
                verify_contact=True
            if verify_contact:
                frame=self.contacts.latest
                if self.contacts.error:
                    raise RuntimeError('접촉 기록 오류: '+self.contacts.error)
                if frame is None or not 0<=now-frame['received_sim_s']<=.15:
                    raise RuntimeError('유지 중 최신 접촉 데이터를 받지 못했습니다.')
                kinds={p['kind'] for p in frame['pairs'] if p['pawn_body'] is not None}
                if not {'finger1','finger2'}<=kinds or 'board' in kinds:
                    raise RuntimeError('유지 중 양쪽 손가락 접촉을 확인하지 못했습니다.')
                contact_samples.add(self.contacts.sequence)
            samples+=1
            elapsed=now-begin
            if elapsed>=seconds and samples>=3 and (not verify_contact or len(contact_samples)>=3):
                result.update(hold_sim_seconds=elapsed,samples=samples,
                              relative_translation_drift_m=drift)
                return result
        raise TimeoutError('폰 유지 확인에 필요한 시간 또는 접촉 샘플이 부족합니다.')
    def close(self):
        if self.contacts is not None:self.contacts.close()
        self.sim.node.destroy_subscription(self.sub)
        if self.bridge is not None and self.bridge.poll() is None:
            try:
                os.killpg(self.bridge.pid,signal.SIGTERM)
                try:self.bridge.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(self.bridge.pid,signal.SIGKILL);self.bridge.wait(timeout=3)
            except ProcessLookupError:pass
        self.log.close()
