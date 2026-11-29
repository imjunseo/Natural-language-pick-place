"""Lower and release the held pawn in the isolated Gazebo grasp scene."""

import json
import math
import time

import numpy as np

from .arm_approach import ROOT, ArmExecutionError, Simulator, straight_line_plan
from .arm_kinematics import ArmModel
from .carry_current import TransportMonitor, destination_square_status
from .carry_geometry import pawn_lowest_z, tallest_piece_top
from .grasp_probe import OPEN, check_scene, grip
from .hold_inspect import inspect_current
from .object_feedback import PawnTracker
from .original_contacts import original_mesh_info


def verify_placement(sim, tracker, board_z, seconds):
    begin = None
    reference = None
    contacts = set()
    deadline = time.monotonic() + 60
    while time.monotonic() < deadline:
        pose = tracker.fresh()
        now = sim.node.get_clock().now().nanoseconds / 1e9
        frame = tracker.contacts.latest
        if tracker.contacts.error or frame is None or not 0 <= now - frame['received_sim_s'] <= .15:
            raise RuntimeError('내려놓기 검사의 최신 접촉 데이터를 받지 못했습니다.')
        kinds = {pair['kind'] for pair in frame['pairs'] if pair['pawn_body'] is not None}
        center = destination_square_status(pose, 'e4')
        if pose['upright_cos'] < math.cos(math.radians(5)):
            raise RuntimeError('내려놓은 폰의 기울기가 5도를 초과했습니다.')
        height_error = abs(pawn_lowest_z(pose) - board_z)
        if height_error > .001 or kinds != {'board'}:
            raise RuntimeError('폰이 e4 보드 위에 놓였는지, 손가락과 분리됐는지 확인하지 못했습니다.')
        xyz = np.asarray(pose['xyz_m'])
        if begin is None:
            begin, reference = now, xyz
        if now < begin or np.linalg.norm(xyz - reference) > .001:
            raise RuntimeError('내려놓기 검사 중 폰 위치 또는 시뮬레이션 시간이 변했습니다.')
        contacts.add(tracker.contacts.sequence)
        if now - begin >= seconds and len(contacts) >= 10:
            return {'destination_xy_error_m': center['destination_xy_error_m'],
                    'hold_sim_s': now - begin, 'board_height_error_m': height_error,
                    'contact_samples': len(contacts), 'final_pose': pose}
    raise TimeoutError('내려놓은 폰의 유지 검사가 시간 초과됐습니다.')


def main():
    sim = tracker = None
    result = {'square': 'e4', 'stage': 'preflight', 'descent': []}
    try:
        check_scene()
        model = ArmModel((ROOT / 'runs/omx_f.urdf').read_text())
        sim = Simulator(model)
        result['original_mesh'] = original_mesh_info(sim.robot_description)
        tracker = PawnTracker(sim, ROOT / 'runs/place_current_bridge.log', with_contacts=True, model=model)
        tracker.contacts.fresh()
        destination_square_status(tracker.fresh(), 'e4')
        obstacle_top = tallest_piece_top(ROOT / 'sim/models')
        hold = inspect_current(sim, model, tracker, 3., obstacle_top)
        result['prehold'] = hold
        pose = hold['final_pose']
        destination_square_status(pose, 'e4')
        tcp = model.forward(sim.sample)
        tool_yaw = math.atan2(-tcp[0, 1], tcp[1, 1])
        board_z = json.loads((ROOT / 'sim/square_centers.json').read_text())['board_top_z_m']
        start = tcp[:3, 3].copy()
        target = start.copy()
        release_z = start[2] - (pawn_lowest_z(pose) - board_z - .002)
        target[2] = max(.011, release_z)
        if target[2] - release_z >= .004:
            raise RuntimeError('현재 파지 높이에서는 보드 가까이 폰을 놓을 수 없습니다.')

        # Check the whole descent before starting it. Replan each move from feedback.
        targets = [start + (target - start) * fraction for fraction in (1/3, 2/3, 1.)]
        joints = sim.sample.copy()
        for point in targets:
            plan = straight_line_plan(model, point, joints, tool_yaw, speed=.003)
            joints = np.asarray(plan['target_rad'])

        for index, point in enumerate(targets, 1):
            result['stage'] = tracker.contacts.stage = f'place_descent_{index}'
            print(f'e4 수직 하강 {index}/{len(targets)}', flush=True)
            plan = straight_line_plan(model, point, sim.sample.copy(), tool_yaw, speed=.003)
            segment = {'plan': plan}
            result['descent'].append(segment)
            tracker.contacts.fresh()
            tracker.fresh()
            monitor = TransportMonitor(sim, model, tracker, pose, tcp, board_z, clearance_margin=0.)
            segment['feedback'] = sim.execute(plan, model, monitor=monitor)

        release_pose = tracker.fresh()
        result['pre_release_bottom_margin_m'] = margin = pawn_lowest_z(release_pose) - board_z
        destination_square_status(release_pose, 'e4')
        if not 0 < margin < .006:
            raise RuntimeError(f'놓기 직전 폰 하단 간격이 범위를 벗어났습니다 ({margin*1000:.1f}mm).')
        result['stage'] = tracker.contacts.stage = 'place_release'
        print('e4에서 그리퍼 열기', flush=True)
        result['release'] = grip(sim, OPEN, True)
        result['after_release'] = verify_placement(sim, tracker, board_z, 1.)

        result['stage'] = tracker.contacts.stage = 'place_retreat'
        print('팔 수직 상승 후 e4 상태 확인', flush=True)
        retreat = straight_line_plan(model, start, sim.sample.copy(), tool_yaw, speed=.006)
        result['retreat'] = sim.execute(retreat, model)
        result['final'] = verify_placement(sim, tracker, board_z, 3.)
        result['status'] = 'placement-verified'
        print('e4 내려놓기·유지 확인 완료', flush=True)
        return 0
    except (Exception, KeyboardInterrupt) as error:
        result.update(status='not-verified', reason=str(error))
        if isinstance(error, ArmExecutionError):
            result['arm_feedback'] = error.feedback
        if tracker is not None:
            result['pawn_pose'] = tracker.pose
        print('내려놓기 시험 중단:', error, flush=True)
        return 1
    finally:
        if tracker is not None:
            result['contact_trace'] = str(tracker.contacts.path)
            tracker.close()
        if sim is not None:
            sim.close()
        out = ROOT / 'runs/place_current.json'
        out.parent.mkdir(parents=True, exist_ok=True)
        text = json.dumps(result, indent=2, ensure_ascii=False)
        out.write_text(text, encoding='utf-8')
        out.with_name(f'place_current_{time.time_ns()}.json').write_text(text, encoding='utf-8')


if __name__ == '__main__':
    raise SystemExit(main())
