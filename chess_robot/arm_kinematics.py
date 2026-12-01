"""URDF-derived OMX-F 5-axis kinematics for vertical tool-X approach."""
import math
import xml.etree.ElementTree as ET
import numpy as np

NAMES=[f'joint{i}' for i in range(1,6)]

def xyz(element, attr='xyz'):
    return np.array([float(v) for v in element.get(attr,'0 0 0').split()]) if element is not None else np.zeros(3)

def rotation(axis,angle):
    axis=np.asarray(axis,dtype=float);axis=axis/np.linalg.norm(axis)
    x,y,z=axis;cross=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    return np.eye(3)+math.sin(angle)*cross+(1-math.cos(angle))*(cross@cross)

def transform(origin):
    matrix=np.eye(4)
    if origin is not None:
        r,p,y=xyz(origin,'rpy')
        matrix[:3,:3]=rotation([0,0,1],y)@rotation([0,1,0],p)@rotation([1,0,0],r)
        matrix[:3,3]=xyz(origin)
    return matrix

class ArmModel:
    def __init__(self, urdf):
        root=ET.fromstring(urdf)
        self.joints={j.get('name'):j for j in root.findall('joint')}
        required=NAMES+['end_effector_joint']
        if any(n not in self.joints for n in required):raise ValueError('OMX-F 관절 또는 end_effector_joint가 없습니다.')
        chain=['link0','link1','link2','link3','link4','link5','end_effector_link']
        for i,n in enumerate(required):
            j=self.joints[n]
            if j.find('parent').get('link')!=chain[i] or j.find('child').get('link')!=chain[i+1]:
                raise ValueError('지원하지 않는 링크 연결입니다: '+n)
            if not np.allclose(xyz(j.find('origin'),'rpy'),0):raise ValueError('이 해석 IK는 원점 회전이 0인 모델만 지원합니다.')
        fixed=self.joints.get('world_fixed')
        if fixed is not None and not np.allclose(transform(fixed.find('origin')),np.eye(4)):
            raise ValueError('world_fixed가 원점이 아닙니다. 좌표계 보정이 필요합니다.')
        axes=[[0,0,1],[0,1,0],[0,1,0],[0,1,0],[1,0,0]]
        for name,axis in zip(NAMES,axes):
            if self.joints[name].get('type')!='revolute' or not np.allclose(xyz(self.joints[name].find('axis')),axis):
                raise ValueError('지원하지 않는 관절 축입니다: '+name)
        self.origins=[xyz(self.joints[n].find('origin')) for n in required]
        a,b,c,d,e,t=self.origins
        if not (np.allclose(b[:2],0) and abs(c[1])<1e-9 and np.allclose(d[1:],0)
                and np.allclose(e[1:],0) and abs(t[2])<1e-9 and d[0]>0):
            raise ValueError('지원하지 않는 링크 기하입니다.')
        self.base=a+b
        self.l1=float(np.hypot(c[0],c[2]));self.phi=math.atan2(c[2],c[0]);self.l2=float(d[0])
        self.tip=float(e[0]+t[0]);self.side=float(t[1])
        self.limits=[];self.speeds=[]
        for name in NAMES:
            lim=self.joints[name].find('limit')
            self.limits.append((float(lim.get('lower')),float(lim.get('upper'))))
            self.speeds.append(float(lim.get('velocity')))

    def forward(self, angles, with_points=False):
        angles=np.asarray(angles,dtype=float)
        if angles.shape!=(5,) or not np.isfinite(angles).all():raise ValueError('유한한 관절각 5개가 필요합니다.')
        matrix=np.eye(4);points=[np.zeros(3)]
        for i,name in enumerate(NAMES+['end_effector_joint']):
            j=self.joints[name];matrix=matrix@transform(j.find('origin'))
            if i<5:
                turn=np.eye(4);turn[:3,:3]=rotation(xyz(j.find('axis')),angles[i]);matrix=matrix@turn
            points.append(matrix[:3,3].copy())
        return (matrix,points) if with_points else matrix

    def solve_vertical(self, target, seed=None, *, tool_yaw=None):
        target=np.asarray(target,dtype=float)
        if target.shape!=(3,) or not np.isfinite(target).all():raise ValueError('유한한 목표 좌표 3개가 필요합니다.')
        seed=np.zeros(5) if seed is None else np.asarray(seed,dtype=float)
        dx,dy=target[:2]-self.base[:2]
        side=self.side
        if tool_yaw is not None:
            # With tool X pointing down, tool Y points along (-sin(yaw), cos(yaw), 0).
            dx+=side*math.sin(tool_yaw)
            dy-=side*math.cos(tool_yaw)
            side=0.
        rho=math.hypot(dx,dy)
        if rho<=abs(side):raise ValueError('목표가 베이스 축에 너무 가깝습니다.')
        yaw=math.atan2(dy,dx)-math.asin(side/rho)
        radial=math.sqrt(rho*rho-side*side)
        wrist_z=target[2]+self.tip-self.base[2]
        cosine=(radial*radial+wrist_z*wrist_z-self.l1*self.l1-self.l2*self.l2)/(2*self.l1*self.l2)
        if abs(cosine)>1+1e-9:raise ValueError('현재 보드 배치·높이에서 수직 접근 불가능한 목표입니다.')
        solutions=[]
        for delta in [math.acos(np.clip(cosine,-1,1)),-math.acos(np.clip(cosine,-1,1))]:
            alpha=math.atan2(wrist_z,radial)-math.atan2(self.l2*math.sin(delta),self.l1+self.l2*math.cos(delta))
            q2=self.phi-alpha;q3=-delta-self.phi;q4=math.pi/2-q2-q3
            q=np.array([yaw,q2,q3,q4,0.0 if tool_yaw is None else yaw-tool_yaw])
            if any(v<lo or v>hi for v,(lo,hi) in zip(q,self.limits)):continue
            matrix,points=self.forward(q,True)
            if np.linalg.norm(matrix[:3,3]-target)>1e-6:continue
            if np.linalg.norm(matrix[:3,0]-[0,0,-1])>1e-6:continue
            # Prefer the elbow-up branch; the lower branch approaches through the board.
            solutions.append((points[3][2],-np.linalg.norm(q-seed),q))
        if not solutions:raise ValueError('관절 한계와 목표 자세를 만족하는 해가 없습니다.')
        return max(solutions,key=lambda item:item[:2])[2]

    def preview_path(self,start,goal,terminal_zone=None,*,board_bounds=(.05, .33, -.14, .14)):
        """Coarse link-centerline clearance only, not mesh/self collision checking."""
        start=np.asarray(start);goal=np.asarray(goal)
        for q in [start,goal]:
            if q.shape!=(5,) or not np.isfinite(q).all():raise ValueError('관절각이 잘못되었습니다.')
            if any(v<lo or v>hi for v,(lo,hi) in zip(q,self.limits)):raise ValueError('URDF 관절 범위 초과')
        xmin, xmax, ymin, ymax = board_bounds
        for t in np.linspace(0,1,101):
            _,points=self.forward(start+(goal-start)*t,True)
            for segment,(a,b) in enumerate(zip(points,points[1:])):
                for point in np.linspace(a,b,12):
                    x,y,z=point
                    allowed=(terminal_zone is not None and segment==len(points)-2
                             and np.linalg.norm(point[:2]-np.asarray(terminal_zone)[:2])<.03 and z>=.01)
                    if xmin<=x<=xmax and ymin<=y<=ymax and z<.065 and not allowed:
                        raise ValueError('보드 위 링크 중심선 높이가 65mm 미만입니다. 이 경로는 실행하지 않습니다.')
        return {'check':'coarse-centerline-only; mesh/self-collision NOT checked'}
