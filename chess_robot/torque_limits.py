"""Only the two original simulated finger joint effort limits are patched."""
import math
import xml.etree.ElementTree as ET
from .original_contacts import original_mesh_info

def bounded_original_urdf(urdf,limit):
    if not math.isfinite(limit) or not .01<=limit<=.2:
        raise ValueError('비교 시험 토크 상한은 0.01~0.2Nm 범위입니다.')
    original_mesh_info(urdf)
    root=ET.fromstring(urdf)
    for name in ['gripper_joint_1','gripper_joint_2']:
        root.find("joint[@name='"+name+"']/limit").set('effort',str(limit))
    return ET.tostring(root,encoding='unicode')

def with_compact_start_pose(urdf):
    """Initialize the simulated arm directly at the shared camera park pose."""
    from .arm_kinematics import ArmModel, NAMES
    from .prepare_robot_world import COMPACT_CAMERA_PARK

    angles = ArmModel(urdf).solve_vertical(COMPACT_CAMERA_PARK)
    root = ET.fromstring(urdf)
    for name, angle in zip(NAMES, angles):
        interface = root.find(f"ros2_control/joint[@name='{name}']/state_interface[@name='position']")
        if interface is None:
            raise ValueError(f'초기 자세 설정에 필요한 위치 인터페이스가 없습니다: {name}')
        value = interface.find("param[@name='initial_value']")
        if value is None:
            value = ET.SubElement(interface, 'param', name='initial_value')
        value.text = repr(float(angle))
    return ET.tostring(root, encoding='unicode')



def verify_sdf_limits(text,limit):
    begin=text.find('<sdf');end=text.rfind('</sdf>')
    if begin<0 or end<begin:raise ValueError('변환 SDF를 읽지 못했습니다.')
    root=ET.fromstring(text[begin:end+6]);result={}
    for name in ['gripper_joint_1','gripper_joint_2']:
        matches=[j for j in root.findall('.//joint') if j.get('name')==name]
        if len(matches)!=1:raise ValueError('변환 SDF 손가락 관절 누락/중복: '+name)
        raw=matches[0].findtext('axis/limit/effort')
        if raw is None or not math.isfinite(float(raw)) or abs(float(raw)-limit)>1e-9:
            raise ValueError('변환 SDF 토크 상한 불일치: '+name+'='+str(raw))
        result[name]=float(raw)
    return result
