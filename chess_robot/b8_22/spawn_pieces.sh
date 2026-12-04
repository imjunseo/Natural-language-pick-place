#!/usr/bin/env bash
# 이미 켜진 Gazebo world 에 판·기물만 스폰 (chess_world.sdf 로 켰으면 필요 없음)
set -e
WORLD="${1:-empty}"
M="$(cd "$(dirname "$0")" && pwd)/models"
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/chessboard/model.sdf" -name chessboard -x 0.15300 -y 0 -z 0
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/white_rook/model.sdf" -name white_rook_a1 -x 0.07600 -y 0.07700 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/black_rook/model.sdf" -name black_rook_a8 -x 0.23000 -y 0.07700 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/white_knight/model.sdf" -name white_knight_b1 -x 0.07600 -y 0.05500 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/black_knight/model.sdf" -name black_knight_b8 -x 0.23000 -y 0.05500 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/white_bishop/model.sdf" -name white_bishop_c1 -x 0.07600 -y 0.03300 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/black_bishop/model.sdf" -name black_bishop_c8 -x 0.23000 -y 0.03300 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/white_queen/model.sdf" -name white_queen_d1 -x 0.07600 -y 0.01100 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/black_queen/model.sdf" -name black_queen_d8 -x 0.23000 -y 0.01100 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/white_king/model.sdf" -name white_king_e1 -x 0.07600 -y -0.01100 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/black_king/model.sdf" -name black_king_e8 -x 0.23000 -y -0.01100 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/white_bishop/model.sdf" -name white_bishop_f1 -x 0.07600 -y -0.03300 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/black_bishop/model.sdf" -name black_bishop_f8 -x 0.23000 -y -0.03300 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/white_knight/model.sdf" -name white_knight_g1 -x 0.07600 -y -0.05500 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/black_knight/model.sdf" -name black_knight_g8 -x 0.23000 -y -0.05500 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/white_rook/model.sdf" -name white_rook_h1 -x 0.07600 -y -0.07700 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/black_rook/model.sdf" -name black_rook_h8 -x 0.23000 -y -0.07700 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/white_pawn/model.sdf" -name white_pawn_a2 -x 0.09800 -y 0.07700 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/black_pawn/model.sdf" -name black_pawn_a7 -x 0.20800 -y 0.07700 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/white_pawn/model.sdf" -name white_pawn_b2 -x 0.09800 -y 0.05500 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/black_pawn/model.sdf" -name black_pawn_b7 -x 0.20800 -y 0.05500 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/white_pawn/model.sdf" -name white_pawn_c2 -x 0.09800 -y 0.03300 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/black_pawn/model.sdf" -name black_pawn_c7 -x 0.20800 -y 0.03300 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/white_pawn/model.sdf" -name white_pawn_d2 -x 0.09800 -y 0.01100 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/black_pawn/model.sdf" -name black_pawn_d7 -x 0.20800 -y 0.01100 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/white_pawn/model.sdf" -name white_pawn_e2 -x 0.09800 -y -0.01100 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/black_pawn/model.sdf" -name black_pawn_e7 -x 0.20800 -y -0.01100 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/white_pawn/model.sdf" -name white_pawn_f2 -x 0.09800 -y -0.03300 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/black_pawn/model.sdf" -name black_pawn_f7 -x 0.20800 -y -0.03300 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/white_pawn/model.sdf" -name white_pawn_g2 -x 0.09800 -y -0.05500 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/black_pawn/model.sdf" -name black_pawn_g7 -x 0.20800 -y -0.05500 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/white_pawn/model.sdf" -name white_pawn_h2 -x 0.09800 -y -0.07700 -z 0.00600
ros2 run ros_gz_sim create -world "$WORLD" -file "$M/black_pawn/model.sdf" -name black_pawn_h7 -x 0.20800 -y -0.07700 -z 0.00600
