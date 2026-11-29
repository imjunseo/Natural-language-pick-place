"""Original OMX-F follower position/mimic model with bounded finger motors."""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:sys.path.insert(0,str(ROOT))

def setup(context):
    import subprocess
    import xacro
    from ament_index_python.packages import get_package_share_directory
    from launch.actions import IncludeLaunchDescription,RegisterEventHandler,SetEnvironmentVariable
    from launch.event_handlers import OnProcessExit
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import Node
    from launch_ros.parameter_descriptions import ParameterValue
    from chess_robot.torque_limits import bounded_original_urdf,verify_sdf_limits
    world=Path(LaunchConfiguration('world').perform(context)).resolve()
    if not world.is_file() or ET.parse(world).getroot().find('world').get('name')!='chess_grasp_test':
        raise ValueError('chess_grasp_test 장면 전용 실행 파일입니다.')
    if any(c.isspace() for c in str(world)):raise ValueError('공백 없는 프로젝트 경로를 사용하세요.')
    effort=float(LaunchConfiguration('gripper_effort_limit').perform(context))
    desc=Path(get_package_share_directory('open_manipulator_description'))
    bringup=Path(get_package_share_directory('open_manipulator_bringup'))
    ros_gz=Path(get_package_share_directory('ros_gz_sim'))
    raw=xacro.process_file(str(desc/'urdf/omx_f/omx_f.urdf.xacro'),
        mappings={'model':'omx_f','use_sim':'true','config_type':'omx_f_follower_ai'}).toxml()
    xml=bounded_original_urdf(raw,effort)
    output=ROOT/'runs/original_limited_robot.urdf'
    output.parent.mkdir(parents=True,exist_ok=True);output.write_text(xml)
    converted=subprocess.run(['gz','sdf','-p',str(output)],capture_output=True,text=True,timeout=15)
    if converted.returncode:raise RuntimeError('SDF 변환 검사 실패: '+converted.stderr[:1000])
    limits=verify_sdf_limits(converted.stdout,effort)
    print('원본 메시 SDF 손가락 토크 상한 확인(Nm):',limits,flush=True)
    (ROOT/'runs/original_limited_sdf_check.txt').write_text(str(limits))
    parameters={'robot_description':ParameterValue(xml,value_type=str),'use_sim_time':True}
    robot=Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[parameters],output='screen')
    gazebo=IncludeLaunchDescription(PythonLaunchDescriptionSource(str(ros_gz/'launch/gz_sim.launch.py')),
        launch_arguments={'gz_args':f'{world} -r -v 1'}.items())
    spawn=Node(package='ros_gz_sim',executable='create',output='screen',
        arguments=['-world','chess_grasp_test','-topic','robot_description','-name','omx_f',
                   '-x','0','-y','0','-z','0','-allow_renaming','false'])
    states=Node(package='controller_manager',executable='spawner',arguments=['joint_state_broadcaster'],output='screen')
    arm=Node(package='controller_manager',executable='spawner',arguments=['arm_controller',
        '--controller-ros-args','-r /arm_controller/joint_trajectory:=/leader/joint_trajectory'],output='screen')
    clock=Node(package='ros_gz_bridge',executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],output='screen')
    resources=SetEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH',value=f'{bringup/"worlds"}:{desc.parent}')
    return [resources,
        RegisterEventHandler(OnProcessExit(target_action=spawn,on_exit=[states])),
        RegisterEventHandler(OnProcessExit(target_action=states,on_exit=[arm])),
        clock,gazebo,robot,spawn]

def generate_launch_description():
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument,OpaqueFunction
    return LaunchDescription([DeclareLaunchArgument('world'),
        DeclareLaunchArgument('gripper_effort_limit'),OpaqueFunction(function=setup)])
