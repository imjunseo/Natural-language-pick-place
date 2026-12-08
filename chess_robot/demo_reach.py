"""Check nominal Gazebo demo targets against the M-210 layout."""

import argparse
import math
from pathlib import Path

from .arm_kinematics import ArmModel
from .core import CommandError
from .grasp_probe import COMPACT_GRIPS, compact_tool_yaw
from .prepare_robot_world import (
    CAPTURE_BIN_XY, COMPACT_BOUNDS, COMPACT_CAMERA_PARK, DEMO_HOVER_Z_M, compact_square,
)


def lift_height(kind):
    return .095 if kind == 'king' else .090


def target_angles(model, square, height, yaw=math.pi / 2):
    xy = CAPTURE_BIN_XY if square == 'capture_bin' else compact_square(square)
    target = (*xy, height)
    try:
        return target, model.solve_vertical(target, tool_yaw=yaw)
    except ValueError as error:
        raise CommandError(f'M-210 데모 이동 범위 초과 ({square}, 높이 {height:.3f}m): {error}') from error


def check_demo_transfers(transfers, urdf):
    model = ArmModel(Path(urdf).read_text())
    park = model.solve_vertical(COMPACT_CAMERA_PARK)
    for transfer in transfers:
        entity = transfer['entity']
        kind = entity.split('_')[1]
        yaw = compact_tool_yaw(entity)
        source, destination = transfer['from'], transfer['to']
        grasp_z = COMPACT_GRIPS[kind][0]
        carry_z = lift_height(kind)
        entry, hover = target_angles(model, source, DEMO_HOVER_Z_M, yaw)
        target_angles(model, destination, DEMO_HOVER_Z_M, yaw)
        target_angles(model, source, grasp_z, yaw)
        _, start = target_angles(model, source, carry_z, yaw)
        target, end = target_angles(model, destination, carry_z, yaw)
        target_angles(model, destination, grasp_z + .002, yaw)
        try:
            model.preview_path(park, hover, entry, board_bounds=COMPACT_BOUNDS)
            model.preview_path(start, end, target, board_bounds=COMPACT_BOUNDS)
        except ValueError as error:
            raise CommandError(f'M-210 데모 경로 제외 ({source} → {destination}): {error}') from error


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', type=Path, default=Path('runs/original_limited_robot.urdf'))
    args = parser.parse_args()
    model = ArmModel(args.urdf.read_text())
    park = model.solve_vertical(COMPACT_CAMERA_PARK)
    for kind, (grasp_z, _, _) in COMPACT_GRIPS.items():
        excluded = []
        for file in 'abcdefgh':
            for rank in '12345678':
                square = file + rank
                try:
                    target, hover = target_angles(model, square, DEMO_HOVER_Z_M)
                    target_angles(model, square, grasp_z)
                    target_angles(model, square, lift_height(kind))
                    model.preview_path(park, hover, target, board_bounds=COMPACT_BOUNDS)
                except (CommandError, ValueError):
                    excluded.append(square)
        print(f'{kind}: {64-len(excluded)}/64 / 제외 {" ".join(excluded)}')


if __name__ == '__main__':
    main()
