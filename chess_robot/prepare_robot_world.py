"""Expand local primitive chess models into one SDF for the vendor OMX launch."""
import argparse
import copy
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]

def prepare(source, models_dir, output, grasp_test=False):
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
    if grasp_test:
        world.set('name','chess_grasp_test')
        for model in list(world.findall('model')):
            name=model.get('name','')
            if name.startswith(('white_','black_')):
                if name!='white_pawn_e2':
                    world.remove(model)
                else:
                    model.find('static').text='false'
                    plugin=ET.SubElement(model,'plugin',filename='gz-sim-pose-publisher-system',
                                         name='gz::sim::systems::PosePublisher')
                    for key,value in {'publish_model_pose':'true','publish_link_pose':'false',
                                      'publish_visual_pose':'false','publish_collision_pose':'false',
                                      'publish_sensor_pose':'false','publish_nested_model_pose':'false',
                                      'use_pose_vector_msg':'false','update_frequency':'20',
                                      'topic':'/chess/grasp_pawn_pose'}.items():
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
    args=p.parse_args()
    output=Path(args.output)
    if output.suffix!='.sdf':p.error('출력 확장자는 .sdf여야 합니다.')
    if args.grasp_test and args.output==str(ROOT/'runs/robot_world/chess_robot_world.sdf'):
        output=ROOT/'runs/robot_world/chess_grasp_test.sdf'
    result=prepare(ROOT/'sim/chess_world.sdf',ROOT/'sim/models',output,args.grasp_test)
    print(result.with_suffix('') if args.print_stem else result)

if __name__=='__main__':main()
