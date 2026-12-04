#!/usr/bin/env python3
"""
Gazebo(Harmonic) 기물 관리: 어떤 모델이 어느 칸에 있는지 추적하고, gz service 로 순간이동/생성/삭제.

모델 이름 규칙 (make_chess.py / spawn_pieces.sh 와 동일): {색}_{종류}_{시작칸}  예) white_pawn_e2
  기물이 움직여도 이름은 그대로라서, '지금 e4에 있는 모델은 white_pawn_e2' 같은 대응표를 따로 둔다.

사용하는 Gazebo 서비스 (world 의 UserCommands 시스템이 제공)
  /world/<이름>/set_pose   gz.msgs.Pose   -> 위치 바꾸기
  /world/<이름>/remove     gz.msgs.Entity -> 모델 지우기
  모델 생성은 ros2 run ros_gz_sim create
"""
import os
import re
import subprocess
import chess

EN = {chess.PAWN: "pawn", chess.KNIGHT: "knight", chess.BISHOP: "bishop",
      chess.ROOK: "rook", chess.QUEEN: "queen", chess.KING: "king"}


def start_name(piece, square):
    return f"{'white' if piece.color else 'black'}_{EN[piece.piece_type]}_{chess.square_name(square)}"


class PieceTracker:
    """칸 이름 -> 모델 이름 대응표 + 판 밖(보관 자리)에 나간 모델 목록"""

    def __init__(self):
        self.reset()

    def reset(self):
        self.at = {chess.square_name(sq): start_name(p, sq) for sq, p in chess.Board().piece_map().items()}
        self.grave = []          # [(모델, (x,y,z))]
        self.spawned = []        # 승격으로 새로 만든 모델 이름
        self.promo_count = 0

    def annotate(self, steps):
        """steps 에 모델 이름을 붙이고, 실행 성공 시 적용할 새 상태를 돌려줌 (아직 적용 안 함)"""
        at, grave, spawned, pc = dict(self.at), list(self.grave), list(self.spawned), self.promo_count
        for st in steps:
            if st["do"] == "move_piece":
                name = at.pop(st["from"], None)
                st["model"] = name
                if st["to"] == "graveyard":
                    grave.append((name, (st["place"][0], st["place"][1], None)))
                else:
                    at[st["to"]] = name
            elif st["do"] == "promote":
                pawn = at.pop(st["square"], None)
                pc += 1
                new = f"{st['new_piece']}_promo{pc}"
                st["model"], st["new_model"] = pawn, new
                grave.append((pawn, tuple(st["pawn_to"])))
                at[st["square"]] = new
                spawned.append(new)
        return {"at": at, "grave": grave, "spawned": spawned, "promo_count": pc}

    def commit(self, state):
        self.at, self.grave = state["at"], state["grave"]
        self.spawned, self.promo_count = state["spawned"], state["promo_count"]


class GzWorld:
    def __init__(self, world=None):
        self.world = world or self.detect_world()
        self.park_i = 0

    @staticmethod
    def detect_world():
        try:
            out = subprocess.run(["gz", "service", "-l"], capture_output=True, text=True, timeout=15).stdout
        except FileNotFoundError:
            raise RuntimeError("gz 명령이 없습니다. Gazebo가 설치된 터미널(ROS source 된 상태)에서 실행해 주세요.")
        except subprocess.TimeoutExpired:
            raise RuntimeError("gz service -l 응답이 없습니다. Gazebo가 켜져 있나요?")
        worlds = re.findall(r"^/world/([^/\s]+)/set_pose$", out, re.M)
        if not worlds:
            raise RuntimeError("실행 중인 Gazebo world를 찾지 못했습니다. 먼저 omx_f_gazebo.launch.py 를 켜 주세요.")
        return worlds[0]

    def _svc(self, name, reqtype, req, wait=True):
        cmd = ["gz", "service", "-s", f"/world/{self.world}/{name}", "--reqtype", reqtype,
               "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", req]
        p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        if not wait:
            return p
        out, _ = p.communicate(timeout=10)
        return "data: true" in out

    def set_pose(self, model, xyz, wait=True):
        x, y, z = xyz
        req = f'name: "{model}", position: {{x: {x:.5f}, y: {y:.5f}, z: {z:.5f}}}, orientation: {{w: 1.0}}'
        return self._svc("set_pose", "gz.msgs.Pose", req, wait)

    def set_poses(self, items, batch=8):
        """[(모델, xyz)] 여러 개를 병렬로. 실패한 모델 이름 목록 반환"""
        failed = []
        for i in range(0, len(items), batch):
            procs = [(m, self.set_pose(m, xyz, wait=False)) for m, xyz in items[i:i + batch]]
            for m, p in procs:
                out, _ = p.communicate(timeout=10)
                if "data: true" not in out:
                    failed.append(m)
        return failed

    def park(self, model):
        """집은 기물을 판에서 먼 곳으로 치움 (팔이 든 것처럼 보이게 하는 대신 확실한 방법)"""
        self.park_i += 1
        return self.set_pose(model, (0.0, 2.0 + 0.05 * (self.park_i % 40), 0.001))

    def remove(self, model):
        return self._svc("remove", "gz.msgs.Entity", f'name: "{model}", type: MODEL')

    def spawn(self, sdf_path, model, xyz, wait=True):
        x, y, z = xyz
        cmd = ["ros2", "run", "ros_gz_sim", "create", "-world", self.world, "-file", sdf_path,
               "-name", model, "-x", f"{x:.5f}", "-y", f"{y:.5f}", "-z", f"{z:.5f}"]
        p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        if not wait:
            return p
        out, _ = p.communicate(timeout=60)
        return p.returncode == 0

    # ------------------------------------------------------------ 판 전체
    def spawn_all(self, layout, tracker, batch=6):
        """체스판 + 시작 배치 32개 기물 생성 (make_chess.py 가 만든 models 폴더 사용)"""
        models = os.path.join(os.path.dirname(os.path.abspath(layout.path)), "models")
        board_x = layout.gap + layout.n / 2 * layout.s
        jobs = [(os.path.join(models, "chessboard", "model.sdf"), "chessboard", (board_x, 0.0, 0.0))]
        for sq, name in tracker.at.items():
            kind = name.rsplit("_", 1)[0]
            c = layout.sq[sq]
            jobs.append((os.path.join(models, kind, "model.sdf"), name, (c["x"], c["y"], layout.top + 0.001)))
        ok = 0
        for i in range(0, len(jobs), batch):
            procs = [self.spawn(f, n, xyz, wait=False) for f, n, xyz in jobs[i:i + batch]]
            for p in procs:
                p.communicate(timeout=90)
                ok += p.returncode == 0
        return ok, len(jobs)

    def sync(self, layout, tracker):
        """대응표 기준으로 모든 기물을 정확한 자리에 다시 놓음 (쓰러지거나 밀린 기물 정리)"""
        items = [(name, (layout.sq[sq]["x"], layout.sq[sq]["y"], layout.top + 0.001)) for sq, name in tracker.at.items()]
        items += [(name, (x, y, layout.top + 0.001)) for name, (x, y, _) in tracker.grave if name]
        return self.set_poses(items)

    def promote(self, layout, pawn_model, pawn_xyz, new_piece, new_model, place_xyz):
        models = os.path.join(os.path.dirname(os.path.abspath(layout.path)), "models")
        ok = True
        if pawn_model:
            ok &= self.set_pose(pawn_model, (pawn_xyz[0], pawn_xyz[1], layout.top + 0.001))
        ok &= self.spawn(os.path.join(models, new_piece, "model.sdf"), new_model,
                         (place_xyz[0], place_xyz[1], layout.top + 0.001))
        return ok
