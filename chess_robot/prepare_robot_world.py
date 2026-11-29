"""Expand local primitive chess models into one SDF for the vendor OMX launch."""
import argparse
import copy
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]

def prepare(source, models_dir, output, grasp_test=False,contact_diagnostics=False):
    if contact_diagnostics and not grasp_test:raise ValueError("접촉 진단은 --grasp-test 장면 전용입니다.")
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
        for model in list(world.findall('model')):
            name=model.get('name','')
            if name.startswith(('white_','black_')):
                if name!='white_pawn_e2':
                    world.remove(model)
                else:
                    model.find('static').text='false'
                    if contact_diagnostics:
                        body=model.find("link[@name='body']")
                        sensor=ET.SubElement(body,'sensor',name='original_pawn_contacts',type='contact')
                        ET.SubElement(sensor,'always_on').text='true'
                        ET.SubElement(sensor,'update_rate').text='50'
                        contact=ET.SubElement(sensor,'contact')
                        ET.SubElement(contact,'collision').text='col'
                        ET.SubElement(contact,'topic').text='/chess/grasp_contacts'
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
    p.add_argument('--contact-diagnostics',action='store_true',help='원본 폰 접촉 센서 추가; 형상/제어 변경 없음')
    args=p.parse_args()
    if args.contact_diagnostics and not args.grasp_test:p.error('--contact-diagnostics에는 --grasp-test가 필요합니다.')
    output=Path(args.output)
    if output.suffix!='.sdf':p.error('출력 확장자는 .sdf여야 합니다.')
    if args.grasp_test and args.output==str(ROOT/'runs/robot_world/chess_robot_world.sdf'):
        output=ROOT/'runs/robot_world/chess_grasp_test.sdf'
    result=prepare(ROOT/'sim/chess_world.sdf',ROOT/'sim/models',output,args.grasp_test,args.contact_diagnostics)
    print(result.with_suffix('') if args.print_stem else result)

if __name__=='__main__':main()
