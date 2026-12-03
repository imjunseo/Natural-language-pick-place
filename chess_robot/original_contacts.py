"""Passive contact telemetry for the original OMX mesh; no control commands."""
import json
import math
import time
import xml.etree.ElementTree as ET

PAWN='white_pawn_e2'

def original_mesh_info(urdf):
    root=ET.fromstring(urdf)
    if root.findtext('ros2_control/hardware/plugin')!='gz_ros2_control/GazeboSimSystem':
        raise ValueError('Gazebo 원본 그리퍼 모델이 아닙니다.')
    result={}
    for link,filename in [('link6','follower_07_gripper_motorized.stl'),('link7','follower_08_gripper_gear.stl')]:
        collisions=root.findall("link[@name='"+link+"']/collision")
        if len(collisions)!=1:raise ValueError('원본 손가락 충돌체가 아닙니다: '+link)
        mesh=collisions[0].find('geometry/mesh')
        if mesh is None or not mesh.get('filename','').endswith('/'+filename):
            raise ValueError('원본 손가락 메시가 아닙니다: '+link)
        result[link]=dict(mesh.attrib)
    control=root.find('ros2_control')
    first=control.find("joint[@name='gripper_joint_1']")
    second=control.find("joint[@name='gripper_joint_2']")
    if first is None or second is None:raise ValueError('그리퍼 인터페이스 누락')
    if [c.get('name') for c in first.findall('command_interface')]!=['position'] or second.findall('command_interface'):
        raise ValueError('원본 위치 제어/mimic 모드가 아닙니다.')
    mimic=root.find("joint[@name='gripper_joint_2']/mimic")
    if mimic is None or mimic.get('joint')!='gripper_joint_1' or float(mimic.get('multiplier','1'))!=-1:
        raise ValueError('원본 그리퍼 mimic 설정이 아닙니다.')
    result['hardware_is_async']=control.get('is_async','false')
    result['joint_effort_limits']={n:root.find("joint[@name='"+n+"']/limit").get('effort')
                                   for n in ['gripper_joint_1','gripper_joint_2']}
    return result

def vector(v):
    data=[float(v.x),float(v.y),float(v.z)]
    return data if all(math.isfinite(x) for x in data) else None

def center_of_pawn(pose):
    if pose is None:return None
    p=pose['xyz_m'];q=pose['quaternion_xyzw']
    if len(p)!=3 or len(q)!=4 or not all(math.isfinite(v) for v in p+q):return None
    norm=math.sqrt(sum(v*v for v in q))
    if norm<1e-9:return None
    x,y,z,w=[v/norm for v in q]
    axis=[2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)]
    return [p[i]+pose.get('pawn_height_m', .025)*.5*axis[i] for i in range(3)]

def cross(a,b):
    return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]

def summarize(msg,pose=None,entity=PAWN):
    center=center_of_pawn(pose);pairs=[]
    for c in msg.contacts:
        names=[c.collision1.name,c.collision2.name]
        in_first=entity+'::' in names[0];in_second=entity+'::' in names[1]
        sign=1 if in_first and not in_second else -1 if in_second and not in_first else None
        points=[vector(v) for v in c.positions];normals=[vector(v) for v in c.normals]
        forces=[vector(w.body_1_wrench.force) for w in c.wrenches]
        torques=[vector(w.body_1_wrench.torque) for w in c.wrenches]
        on_pawn=([[sign*v for v in f] if f is not None else None for f in forces]
                 if sign is not None else None)
        total=None;moment=None
        if on_pawn and all(v is not None for v in on_pawn):
            total=[sum(f[i] for f in on_pawn) for i in range(3)]
            if center is not None and len(points)==len(on_pawn) and all(v is not None for v in points):
                values=[cross([p[i]-center[i] for i in range(3)],f) for p,f in zip(points,on_pawn)]
                moment=[sum(v[i] for v in values) for i in range(3)]
        joined=' '.join(names)
        kind='finger1' if '::link6::' in joined else 'finger2' if '::link7::' in joined else 'board' if any(name in joined for name in ('chessboard::', 'capture_tray::', 'reserve_tray::')) else 'other'
        depths=[float(d) for d in c.depths if math.isfinite(d)]
        pairs.append({'kind':kind,'collision_names':names,'collision_ids':[int(c.collision1.id),int(c.collision2.id)],
            'pawn_body':1 if sign==1 else 2 if sign==-1 else None,
            'positions_world_m':points,'normals_world':normals,
            'body1_forces_N':forces,'body1_torques_Nm':torques,
            'force_on_pawn_N':total,'force_moment_about_pawn_center_Nm':moment,
            'max_depth_m':max(depths) if depths else None,
            'point_force_counts_match':len(points)==len(forces)})
    stamp=msg.header.stamp
    return {'sensor_stamp_s':stamp.sec+stamp.nanosec/1e9,'sensor_frame':msg.header.frame_id,
            'pawn_center_world_m':center,'pairs':pairs,
            'source':'Gazebo Physics world contacts; force moments exclude direct contact torques',
            'pose_is_asynchronous':True}

def compact(frame):
    if frame is None:return None
    return {'stage':frame['stage'],'received_sim_s':frame['received_sim_s'],
        'sensor_stamp_s':frame['sensor_stamp_s'],'pawn_pose_age_sim_s':frame['pawn_pose_age_sim_s'],
        'pairs':[{'kind':p['kind'],'points':len(p['positions_world_m']),
                  'force_on_pawn_N':p['force_on_pawn_N'],
                  'force_moment_about_pawn_center_Nm':p['force_moment_about_pawn_center_Nm'],
                  'contact_centroid_world_m':([sum(q[i] for q in p['positions_world_m'] if q is not None)/
                      sum(q is not None for q in p['positions_world_m']) for i in range(3)]
                      if any(q is not None for q in p['positions_world_m']) else None),
                  'normals_world':p['normals_world'],
                  'z_range_m':([min(q[2] for q in p['positions_world_m'] if q is not None),
                                max(q[2] for q in p['positions_world_m'] if q is not None)]
                               if any(q is not None for q in p['positions_world_m']) else None)}
                 for p in frame['pairs']]}

class ContactRecorder:
    def __init__(self,tracker,path,model=None):
        from ros_gz_interfaces.msg import Contacts
        from rclpy.qos import QoSProfile,ReliabilityPolicy
        self.tracker=tracker;self.sim=tracker.sim;self.model=model;self.path=path
        self.stage='preflight';self.latest=None;self.error=None;self.sequence=0;self.last_write=-math.inf
        self.file=open(path,'w',encoding='utf-8')
        try:
            self.sub=self.sim.node.create_subscription(Contacts,tracker.contact_topic,self.receive,
                QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        except BaseException:
            self.file.close();raise
    def receive(self,msg):
        now=self.sim.node.get_clock().now().nanoseconds/1e9
        if now-self.last_write<.05:return
        try:
            pose=self.tracker.pose
            age=(now-self.tracker.pose_received_sim_s if self.tracker.pose_received_sim_s is not None else None)
            frame=summarize(msg,pose if age is not None and 0<=age<=.1 else None,self.tracker.entity)
            frame.update(received_sim_s=now,stage=self.stage,pawn_pose=pose,pawn_pose_age_sim_s=age,
                         gripper_rad=[self.sim.positions.get('gripper_joint_1'),self.sim.positions.get('gripper_joint_2')],
                         arm_rad=self.sim.sample.tolist() if self.sim.sample is not None else None)
            frame['tcp_xyz_m']=(self.model.forward(self.sim.sample)[:3,3].tolist()
                               if self.model is not None and self.sim.sample is not None else None)
            self.file.write(json.dumps(frame)+'\n');self.file.flush()
            self.latest=frame;self.last_write=now;self.sequence+=1
        except Exception as e:self.error=str(e)
    def fresh(self,timeout=5):
        before=self.sequence;end=time.monotonic()+timeout
        while self.sequence==before:
            if self.error:raise RuntimeError('접촉 기록 오류: '+self.error)
            if self.tracker.bridge.poll() is not None:raise RuntimeError('접촉/pose 브리지가 종료됐습니다.')
            if time.monotonic()>end:raise TimeoutError('접촉 센서 미수신: --contact-diagnostics로 장면을 재시작하세요.')
            self.sim.ros.spin_once(self.sim.node,timeout_sec=.1)
        return self.latest
    def snapshot(self):
        if self.error:raise RuntimeError('접촉 기록 오류: '+self.error)
        return compact(self.latest)
    def close(self):
        self.sim.node.destroy_subscription(self.sub);self.file.close()
