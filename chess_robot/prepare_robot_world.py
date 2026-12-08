"""Expand local primitive chess models into one SDF for the vendor OMX launch."""
import argparse
import copy
import math
from pathlib import Path
import xml.etree.ElementTree as ET
from .compact_pieces import PAWN_HEIGHT_M as COMPACT_PAWN_HEIGHT_M, PAWN_RADIUS_M as COMPACT_PAWN_RADIUS_M
from .compact_pieces import PROFILES, apply_mesh, write_mesh
from .feature_scenes import FEATURES, RESERVE_XY, feature_entities

ROOT=Path(__file__).resolve().parents[1]

COMPACT_WORLD = 'chess_full_board_test'
# Miboard M-210 outer dimensions, with a provisional 30 mm square pitch.
COMPACT_SQUARE_M = .030
BOARD_LENGTH_M = .290
BOARD_WIDTH_M = .285
GRID_SIZE_M = 8 * COMPACT_SQUARE_M
BOARD_NEAR_X_M = .062  # The OMX-F base mesh extends to x = 60 mm.
GRID_NEAR_X_M = BOARD_NEAR_X_M + (BOARD_LENGTH_M - GRID_SIZE_M) / 2
COMPACT_CENTER_X_M = GRID_NEAR_X_M + GRID_SIZE_M / 2
COMPACT_BOUNDS = (
    COMPACT_CENTER_X_M - BOARD_LENGTH_M / 2, COMPACT_CENTER_X_M + BOARD_LENGTH_M / 2,
    -BOARD_WIDTH_M / 2, BOARD_WIDTH_M / 2,
)
DEMO_HOVER_Z_M = .095
COMPACT_CAMERA_PARK = (.105, .17, .13)
CAPTURE_BIN_XY = (.105, .165)


def compact_square(square):
    """Board rotated so the robot is beside the center of the a-file."""
    if square == 'reserve':
        return RESERVE_XY
    file = ord(square[0]) - ord('a')
    rank = int(square[1]) - 1
    return (GRID_NEAR_X_M + (file + .5) * COMPACT_SQUARE_M, (rank - 3.5) * COMPACT_SQUARE_M)


def configure_compact_gui(world):
    gui = world.find('gui')
    if gui is None:
        gui = ET.SubElement(world, 'gui')
    gui.extend(ET.fromstring("""
        <plugins>
          <plugin filename="MinimalScene" name="3D View">
            <gz-gui>
              <property type="bool" key="showTitleBar">false</property>
              <property type="string" key="state">docked</property>
            </gz-gui>
            <engine>ogre2</engine><scene>scene</scene>
            <ambient_light>0.4 0.4 0.4</ambient_light>
            <background_color>0.8 0.8 0.8</background_color>
            <camera_pose>0.30 -0.36 0.33 0 0.53 2.05</camera_pose>
          </plugin>
          <plugin filename="GzSceneManager" name="Scene Manager"/>
          <plugin filename="InteractiveViewControl" name="Interactive view control"/>
          <plugin filename="WorldControl" name="World control">
            <play_pause>true</play_pause><step>true</step><start_paused>false</start_paused>
          </plugin>
          <plugin filename="WorldStats" name="World stats">
            <sim_time>true</sim_time><real_time_factor>true</real_time_factor>
          </plugin>
          <plugin filename="EntityTree" name="Entity tree"/>
        </plugins>
    """))



def configure_compact_board(world, mesh_dir):
    mesh_dir.mkdir(parents=True, exist_ok=True)
    for kind in PROFILES:
        write_mesh(mesh_dir / f'{kind}.obj', kind)
        if kind != 'pawn':
            write_mesh(mesh_dir / f'{kind}_collision.obj', kind, sides=16)
    world.set('name', COMPACT_WORLD)
    configure_compact_gui(world)
    board = world.find("model[@name='chessboard']")
    board.find('pose').text = f'{COMPACT_CENTER_X_M} 0 0 0 0 {math.pi / 2}'
    scale = GRID_SIZE_M / .28
    for element in board.findall('.//box/size'):
        size = [float(value) for value in element.text.split()]
        size[:2] = [value * scale for value in size[:2]]
        element.text = ' '.join(f'{value:.6f}' for value in size)
    support = board.find('link/collision/geometry/box/size')
    thickness = support.text.split()[2]
    support.text = f'{BOARD_WIDTH_M:.6f} {BOARD_LENGTH_M:.6f} {thickness}'
    for element in board.findall('.//visual/pose'):
        pose = [float(value) for value in element.text.split()]
        pose[:2] = [value * scale for value in pose[:2]]
        element.text = ' '.join(f'{value:.6f}' for value in pose)
    # Keep the border just below the tile surfaces to avoid overlapping faces.
    board.find('link').append(ET.fromstring(f"""
        <visual name="m210_border">
          <pose>0 0 .0024 0 0 0</pose>
          <geometry><box><size>{BOARD_WIDTH_M} {BOARD_LENGTH_M} .0048</size></box></geometry>
          <material><ambient>.29 .18 .09 1</ambient><diffuse>.37 .24 .13 1</diffuse></material>
        </visual>
    """))
    for model in world.findall('model'):
        name = model.get('name')
        if name.startswith(('white_', 'black_')):
            x, y = compact_square(name.rsplit('_', 1)[-1])
            model.find('pose').text = f'{x:.6f} {y:.6f} 0.005 0 0 {math.pi / 2}'
            kind = name.split('_')[1]
            visual_path = mesh_dir / f'{kind}.obj'
            collision_path = visual_path if kind == 'pawn' else mesh_dir / f'{kind}_collision.obj'
            apply_mesh(model, visual_path, collision_path, kind)
    camera = world.find("model[@name='overhead_camera']")
    if camera is not None:
        camera.find('link/sensor/update_rate').text = '5'
        height = .005 + (.55 - .005) * scale
        camera.find('pose').text = f'{COMPACT_CENTER_X_M} 0 {height:.8f} 0 {math.pi / 2} {math.pi / 2}'


def prepare(source, models_dir, output, grasp_test=False,contact_diagnostics=False,*,no_camera=False,two_pawn_test=False,full_board_test=False,pawn_capture_test=False,feature=None):
    if feature and (not full_board_test or not contact_diagnostics or no_camera or pawn_capture_test):
        raise ValueError("기능 시험에는 전체 보드와 카메라·접촉 진단이 필요합니다.")
    if pawn_capture_test and not (full_board_test and contact_diagnostics and not no_camera):
        raise ValueError("폰 포획 시험에는 전체 보드, 접촉 진단 및 카메라가 필요합니다.")
    if full_board_test and grasp_test:
        raise ValueError('전체 보드 시험과 파지 시험은 각각 별도 장면입니다.')
    if two_pawn_test and not grasp_test: raise ValueError('두 폰 시험은 --grasp-test 장면 전용입니다.')
    if contact_diagnostics and not (grasp_test or full_board_test):raise ValueError("접촉 진단은 --grasp-test 장면 전용입니다.")
    source=Path(source);models_dir=Path(models_dir).resolve();output=Path(output)
    tree=ET.parse(source)
    world=tree.getroot().find('world')
    if world is None: raise ValueError('SDF world가 없습니다.')
    for include in list(world.findall('include')):
        uri=include.findtext('uri','')
        if not uri.startswith('model://'): raise ValueError('지원하지 않는 모델 URI: '+uri)
        model_dir=(models_dir/uri[len('model://'):]).resolve()
        if not model_dir.is_relative_to(models_dir): raise ValueError('모델 경로가 범위를 벗어났습니다.')
        model=ET.parse(model_dir/'model.sdf').getroot().find('model')
        if model is None: raise ValueError('모델이 없습니다: '+uri)
        model=copy.deepcopy(model)
        # These assets use primitive geometry only. Do not silently break mesh URIs.
        if model.findall('.//uri'): raise ValueError('외부 리소스가 있는 모델은 경로 처리가 추가로 필요합니다: '+uri)
        model.set('name',include.findtext('name') or model.get('name'))
        pose=model.find('pose')
        if pose is None: pose=ET.SubElement(model,'pose')
        pose.text=include.findtext('pose','0 0 0 0 0 0')
        index=list(world).index(include);world.remove(include);world.insert(index,model)
    if no_camera:
        for element in (world.find("model[@name='overhead_camera']"),
                        world.find("plugin[@filename='gz-sim-sensors-system']")):
            if element is not None:
                world.remove(element)
    active_features = set()
    if feature:
        for model in list(world.findall('model')):
            if model.get('name', '').startswith(('white_', 'black_')):
                world.remove(model)
        for name, (square, active) in feature_entities(feature).items():
            model_type = name.rsplit('_', 1)[0]
            model = ET.parse(models_dir / model_type / 'model.sdf').getroot().find('model')
            model.set('name', name)
            if model.find('pose') is None:
                ET.SubElement(model, 'pose')
            model.find('static').text = 'true'
            world.append(model)
            if active:
                active_features.add(name)
    if full_board_test:
        configure_compact_board(world, output.parent / "compact_piece_meshes")
    if pawn_capture_test:
        for original, name, square in (
            ('white_pawn_e2', 'white_pawn_e4', 'e4'),
            ('black_pawn_d7', 'black_pawn_d5', 'd5'),
        ):
            pawn = world.find(f"model[@name='{original}']")
            pawn.set('name', name)
            x, y = compact_square(square)
            pawn.find('pose').text = f'{x} {y} .005 0 0 {math.pi / 2}'
    tray_positions = [('capture_tray', CAPTURE_BIN_XY)] if pawn_capture_test or feature else []
    if feature and feature.startswith('promote-'):
        tray_positions.append(('reserve_tray', RESERVE_XY))
    for tray_name, (x, y) in tray_positions:
        world.append(ET.fromstring(f"""
            <model name="{tray_name}">
              <static>true</static><pose>{x} {y} .0025 0 0 0</pose>
              <link name="tray">
                <collision name="support"><geometry><box><size>.030 .030 .005</size></box></geometry></collision>
                <visual name="tray_surface"><geometry><box><size>.030 .030 .005</size></box></geometry>
                  <material><ambient>.26 .31 .34 1</ambient><diffuse>.26 .31 .34 1</diffuse></material>
                </visual>
              </link>
            </model>
        """))
    if grasp_test or (full_board_test and contact_diagnostics):
        if grasp_test:
            world.set('name','chess_grasp_test')
        if contact_diagnostics:
            if world.find("plugin[@name='gz::sim::systems::Contact']") is None:
                ET.SubElement(world,'plugin',filename='gz-sim-contact-system',name='gz::sim::systems::Contact')
            physics=world.find("plugin[@name='gz::sim::systems::Physics']")
            if physics is None:raise ValueError('Physics 플러그인이 없습니다.')
            contacts=physics.find('contacts')
            if contacts is None:contacts=ET.SubElement(physics,'contacts')
            include_names=contacts.find('include_entity_names')
            if include_names is None:include_names=ET.SubElement(contacts,'include_entity_names')
            include_names.text='true'
        active = active_features if feature else {'white_pawn_e4', 'black_pawn_d5'} if pawn_capture_test else {'white_pawn_e2'}
        if two_pawn_test:
            import json
            square = json.loads((ROOT/'sim/square_centers.json').read_text())['squares']['d4']
            black = world.find("model[@name='black_pawn_d7']")
            black.set('name', 'black_pawn_d4')
            black.find('pose').text = f"{square['x']} {square['y']} {square['z']} 0 0 0"
            active.add('black_pawn_d4')
        for model in list(world.findall('model')):
            name=model.get('name','')
            if name.startswith(('white_','black_')):
                if name not in active:
                    if grasp_test:
                        world.remove(model)
                else:
                    suffix = '' if name == 'white_pawn_e2' else '/'+name
                    model.find('static').text='false'
                    if contact_diagnostics:
                        body=model.find("link[@name='body']")
                        sensor=ET.SubElement(body,'sensor',name='original_pawn_contacts',type='contact')
                        ET.SubElement(sensor,'always_on').text='true'
                        ET.SubElement(sensor,'update_rate').text='50'
                        contact=ET.SubElement(sensor,'contact')
                        ET.SubElement(contact,'collision').text='col'
                        ET.SubElement(contact,'topic').text='/chess/grasp_contacts'+suffix
                    plugin=ET.SubElement(model,'plugin',filename='gz-sim-pose-publisher-system',
                                         name='gz::sim::systems::PosePublisher')
                    for key,value in {'publish_model_pose':'true','publish_link_pose':'false',
                                      'publish_visual_pose':'false','publish_collision_pose':'false',
                                      'publish_sensor_pose':'false','publish_nested_model_pose':'false',
                                      'use_pose_vector_msg':'false','update_frequency':'20',
                                      'topic':'/chess/grasp_pawn_pose'+suffix}.items():
                        ET.SubElement(plugin,key).text=value
    names=[m.get('name') for m in world.findall('model')]
    if len(names)!=len(set(names)): raise ValueError('중복 모델 이름이 있습니다.')
    output.parent.mkdir(parents=True,exist_ok=True)
    tree.write(output,encoding='utf-8',xml_declaration=True)
    return output.resolve()

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',default=str(ROOT/'runs/robot_world/chess_robot_world.sdf'))
    p.add_argument('--print-stem',action='store_true',help='vendor launch가 .sdf를 추가하므로 확장자를 뺀 절대경로 출력')
    p.add_argument('--grasp-test',action='store_true',help='동적 e2 폰 하나만 있는 접촉 시험 장면')
    p.add_argument('--contact-diagnostics',action='store_true',help='원본 폰 접촉 센서 추가; 형상/제어 변경 없음')
    p.add_argument('--no-camera', action='store_true', help='카메라와 영상 렌더링 센서를 제외')
    p.add_argument('--two-pawn-test', action='store_true')
    p.add_argument('--full-board-test', action='store_true')
    p.add_argument('--pawn-capture-test', action='store_true')
    p.add_argument('--feature-test', choices=FEATURES)
    args=p.parse_args()
    if args.contact_diagnostics and not (args.grasp_test or args.full_board_test):p.error('--contact-diagnostics에는 --grasp-test가 필요합니다.')
    output=Path(args.output)
    if output.suffix!='.sdf':p.error('출력 확장자는 .sdf여야 합니다.')
    if args.full_board_test and args.output==str(ROOT/'runs/robot_world/chess_robot_world.sdf'):
        output=ROOT/'runs/robot_world/chess_full_board_test.sdf'
    if args.grasp_test and args.output==str(ROOT/'runs/robot_world/chess_robot_world.sdf'):
        name = 'chess_two_pawn_test.sdf' if args.two_pawn_test else 'chess_grasp_test.sdf'
        output=ROOT/'runs/robot_world'/name
    result=prepare(ROOT/'sim/chess_world.sdf',ROOT/'sim/models',output,args.grasp_test,args.contact_diagnostics,no_camera=args.no_camera,two_pawn_test=args.two_pawn_test,full_board_test=args.full_board_test,pawn_capture_test=args.pawn_capture_test,feature=args.feature_test)
    print(result.with_suffix('') if args.print_stem else result)

if __name__=='__main__':main()
