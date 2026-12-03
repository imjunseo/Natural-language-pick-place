"""Vertical cylinder bounds for the current primitive chess assets, not mesh planning."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

def tallest_piece_top(models_dir,board_z=.005):
    tops=[]
    for path in Path(models_dir).glob('*_*/model.sdf'):
        if path.parent.name.split('_')[0] not in ('white','black'):continue
        model=ET.parse(path).getroot().find('model')
        for link in model.findall('link'):
            values=[float(v) for v in link.findtext('pose','0 0 0 0 0 0').split()]
            if len(values)!=6 or any(abs(v)>1e-9 for v in values[3:]):
                raise ValueError('현재 높이 계산은 회전 없는 원통 모델만 지원합니다.')
            for col in link.findall('collision'):
                if col.find('pose') is not None:raise ValueError('충돌체 원점 보정이 추가로 필요합니다.')
                h=col.findtext('geometry/cylinder/length')
                if h is None:raise ValueError('원통이 아닌 기물 모델입니다.')
                tops.append(board_z+values[2]+float(h)/2)
    if not tops:raise ValueError('기물 모델이 없습니다.')
    return max(tops)

def pawn_lowest_z(pose,height=None,radius=None):
    height = pose.get('pawn_height_m', .025) if height is None else height
    radius = pose.get('pawn_radius_m', .01155) if radius is None else radius
    values=[*pose['xyz_m'],*pose['quaternion_xyzw']]
    if len(values)!=7 or not all(math.isfinite(v) for v in values):raise ValueError('유효하지 않은 폰 pose')
    x,y,z,w=values[3:];norm=math.sqrt(x*x+y*y+z*z+w*w)
    if norm<1e-9:raise ValueError('유효하지 않은 폰 quaternion')
    x,y,z,w=[v/norm for v in [x,y,z,w]]
    axis_z=1-2*(x*x+y*y)
    # Model origin is at cylinder bottom; body link center is +height/2 locally.
    center_z=values[2]+height*.5*axis_z
    return center_z-height*.5*abs(axis_z)-radius*math.sqrt(max(0,1-axis_z*axis_z))

def check_clearance(pose,obstacle_top,margin=.01):
    bottom=pawn_lowest_z(pose)
    if bottom<obstacle_top+margin:
        raise RuntimeError(f'운반 여유 높이 부족: 기물 하단 {bottom*1000:.3f}mm / 필요 {(obstacle_top+margin)*1000:.3f}mm')
    return {'pawn_lowest_z_m':bottom,'reference_obstacle_top_m':obstacle_top,
            'required_margin_m':margin,'scope':'vertical pawn envelope only; isolated scene; no arm mesh collision verification'}
