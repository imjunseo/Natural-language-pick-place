#!/usr/bin/env python3
"""
자연어(한국어) 명령 체스 로봇 — Gazebo OMX-F 시뮬레이션

  명령 입력 -> 키워드 해석(chess_parser) -> 규칙 판정(chess_rules, python-chess)
           -> 안 되는 수면 이유 출력 후 다시 입력 / 체크 상태면 체크를 벗어나는 수만 허용
           -> 동작 계획(motion: 역기구학) -> 팔 실행(arm_executor) -> 성공하면 판 상태 반영

실행 예 (VM 터미널, Gazebo 켠 뒤)
  source ~/chess_robot_venv/bin/activate
  python3 chess_robot.py --layout b8_22/square_centers.json --spawn     # 처음: 판·기물 생성까지
  python3 chess_robot.py --layout b8_22/square_centers.json             # 이미 판이 있을 때
  python3 chess_robot.py --layout b8_22/square_centers.json --dry-run   # ROS 없이 계획만 확인
  카메라: 기본은 Gazebo 시뮬 카메라(chess_world.sdf). 실제 웹캠은 --camera usb --cam-index 0
"""
import argparse
import math
import sys
import chess

from chess_parser import parse, parse_promotion_word
from chess_rules import resolve_move, plan_actions, Layout, KO, SIDE_KO
from motion import MotionPlanner
from omx_ik import IKError
from gz_world import PieceTracker, GzWorld

HELP = """
명령 예시
  e2 폰 e4로 / e2에서 e4 / e2e4     출발칸과 도착칸
  나이트 f3으로 / 퀸 d5로 옮겨        기물 + 도착칸 (후보가 여럿이면 되물어봄)
  나이트로 d5 잡아                   잡기도 같은 방식
  흑 퀸 d4로                         색을 말하면 차례 확인
  킹사이드 캐슬링 / 짧은 캐슬링 / O-O, 퀸사이드 캐슬링 / 긴 캐슬링 / O-O-O
  e7 폰 e8 퀸으로 승격
카메라
  확인      지금 판을 찍어서 예상 상태와 비교      인식   사람이 손으로 둔 수를 카메라로 찾아서 반영
  보정      마커로 판 위치 다시 재기               학습   지금 판 상태로 색 다시 배우기 (조명 바뀌었을 때)
  클릭보정  마커가 안 보일 때: 사진에서 판 귀퉁이 4개(a1→h1→h8→a8)를 클릭해서 보정
기타
  판        현재 판 보기          가능한 수   둘 수 있는 수 목록
  닿는 칸   로봇 팔이 닿는 칸 지도 (실물 판)
  되돌리기  마지막 수 취소 (실제 기물은 손으로 되돌리기)
  위치 e2   팔을 e2 기물 머리 위로 보내서 칸 위치가 맞는지 눈으로 확인 (실물 판)
  정리      Gazebo 기물 위치를 판 상태에 맞게 다시 놓기
  새 게임   처음부터 (Gazebo 기물도 시작 위치로)
  도움말    이 설명               종료        끝내기
"""


def show_board(board):
    rows = []
    for rank in range(7, -1, -1):
        line = f" {rank + 1} "
        for f in range(8):
            p = board.piece_at(chess.square(f, rank))
            line += " " + (p.symbol() if p else ".")
        rows.append(line)
    rows.append("    a b c d e f g h      (대문자 = 백, 소문자 = 흑)")
    print("\n".join(rows))


def ko_move(board, mv):
    p = board.piece_at(mv.from_square)
    s = f"{SIDE_KO[p.color]} {KO[p.piece_type]} {chess.square_name(mv.from_square)}→{chess.square_name(mv.to_square)}"
    if board.is_castling(mv):
        s += " (캐슬링)"
    elif board.is_capture(mv):
        cap = chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square)) \
            if board.is_en_passant(mv) else mv.to_square
        s += f" ({KO[board.piece_type_at(cap)]} 잡기)"
    if mv.promotion:
        s += f" ({KO[mv.promotion]} 승격)"
    return s


def status_line(board):
    if board.is_checkmate():
        return f"체크메이트! {SIDE_KO[not board.turn]} 승리. ('새 게임'으로 다시 시작)"
    if board.is_stalemate():
        return "스테일메이트 — 무승부."
    if board.is_insufficient_material():
        return "남은 기물로는 체크메이트가 불가능 — 무승부."
    if board.is_game_over():
        return f"게임 종료 ({board.result()})."
    if board.is_check():
        return f"체크! {SIDE_KO[board.turn]} 킹이 공격받고 있습니다. 체크를 벗어나는 수만 둘 수 있어요."
    return ""


def ask_choice(board, r):
    """resolve_move 가 'ask' 를 돌려줬을 때 번호/기물로 고르게 함. 고른 Move 또는 None"""
    cands = [chess.Move.from_uci(u) for u in r["candidates"]]
    promo_ask = all(m.promotion for m in cands) and len({m.from_square for m in cands}) == 1
    print("   " + r["text"])
    if not promo_ask:
        for i, m in enumerate(cands, 1):
            print(f"     {i}) {ko_move(board, m)}")
    while True:
        a = input("   선택 (번호/기물, 취소) > ").strip()
        if a in ("취소", "c", "q", ""):
            return None
        if promo_ask:
            w = parse_promotion_word(a)
            for m in cands:
                if w and chess.piece_name(m.promotion) == w:
                    return m
        elif a.isdigit() and 1 <= int(a) <= len(cands):
            return cands[int(a) - 1]
        print("   다시 골라 주세요.")


class VisionHelper:
    """카메라 사진 찍기(팔을 치우고) + 보정·확인·인식 흐름"""

    def __init__(self, a, layout, ex, world, planner_factory):
        from chess_vision import ChessVision, Camera, RosImageSource, UsbSource, FileSource
        self.layout, self.ex, self.world, self.planner_factory = layout, ex, world, planner_factory
        mode = a.camera
        if mode == "auto":
            mode = "none" if a.dry_run else "sim"
        self.mode = mode
        cs = layout.meta.get("camera_sim", {})
        if a.calib:
            cam = Camera.from_file(a.calib)
        elif mode == "sim":
            cam = Camera.from_hfov(cs.get("width", 1920), cs.get("height", 1080), cs.get("hfov_deg", 78))
        else:
            cam = Camera.from_hfov(1920, 1080, a.hfov)
        if mode == "sim":
            if not hasattr(ex, "node"):
                raise RuntimeError("시뮬 카메라는 ROS 실행(--dry-run 아님)에서만 쓸 수 있습니다.")
            self.src = RosImageSource(ex.node, ex.rclpy, cs.get("topic", "/chess_cam/image"))
        elif mode == "usb":
            self.src = UsbSource(a.cam_index)
        elif mode == "file":
            self.src = FileSource(a.cam_file)
        else:
            raise ValueError(mode)
        if layout.meta.get("board_pose"):              # 실물 나무판: 빈 판 비교 + 귀퉁이 8점 방식
            from plane_vision import PlaneVision
            self.V = PlaneVision(layout, cam)
            self.plane = True
        else:
            self.V = ChessVision(layout, cam)
            self.plane = False

    def photo(self, back=True):
        """팔을 뒤로 돌려 판을 비우고 찍은 뒤 준비 자세로 복귀"""
        pl = self.planner_factory()
        moved = hasattr(self.ex, "node") and not self.layout.meta.get("board_pose")   # 실물: 팔은 늘 접힌 자세
        if moved:
            self.ex.go_joints(pl.photo_q, 2.5)
        img = self.src.grab()
        if moved and back and not pl.L.meta.get("board_pose"):
            self.ex.go_joints(pl.ready_q, 2.5)
        return img

    def click_calibrate(self, img=None):
        from chess_vision import click_corners
        img = self.photo() if img is None else img
        pts = click_corners(img)
        if pts is None:
            print("   [카메라] 클릭 보정을 취소했습니다.")
            return {"ok": False}
        r = self.V.calibrate_points(img, pts)
        print("   [카메라] " + r["text"])
        if r["ok"]:
            self.save_cam()
        return r

    def cam_path(self):
        import os
        return os.path.join(os.path.dirname(os.path.abspath(self.layout.path)), "camera_pose.json")

    def save_cam(self):
        import json
        c = self.V.cam
        json.dump({"K": c.K.tolist(), "dist": c.dist.tolist(), "size": list(c.size),
                   "rvec": c.rvec.ravel().tolist(), "tvec": c.tvec.ravel().tolist()}, open(self.cam_path(), "w"))
        print(f"   [카메라] 카메라 위치 저장: {self.cam_path()} (카메라를 움직이면 '클릭보정' 다시)")

    def load_cam(self):
        import json, os
        import numpy as np
        if not os.path.exists(self.cam_path()):
            return False
        d = json.load(open(self.cam_path()))
        c = self.V.cam
        c.K = np.array(d["K"]); c.dist = np.array(d["dist"]); c.size = tuple(d["size"])
        c.rvec = np.array(d["rvec"]).reshape(3, 1); c.tvec = np.array(d["tvec"]).reshape(3, 1)
        return True

    def folder(self):
        import os
        return os.path.dirname(os.path.abspath(self.layout.path))

    def plane_calibrate(self):
        """빈 판 찍기 -> 귀퉁이 8점 클릭 -> 시작 배치 찍기. 성공하면 시작 배치 사진 반환"""
        from plane_vision import click_points
        input("   [카메라 보정 1/3] 판 위 기물을 전부 치우고(빈 판), 팔은 접힌 상태에서 엔터 > ")
        img = self.photo()
        print("   [카메라 보정 2/3] 사진 창에서 귀퉁이 8개를 클릭하세요. 창이 안 보이면 Alt+Tab.")
        pts = click_points(img)
        if pts is None:
            print("   [카메라] 보정을 취소했습니다."); return None
        self.V.set_empty(img)
        self.V.set_clicks(pts)
        self.V.last.pop("state", None)
        self.V.draw_debug(img, "vision_debug.jpg")
        input("   [카메라 보정 3/3] 기물을 시작 배치로 (칸 가운데에 반듯이) 놓고 엔터 > ")
        return self.photo()

    def plane_setup(self, board):
        img = None
        if self.V.load(self.folder()) and \
                input("   저장된 카메라 보정(빈 판 + 귀퉁이)을 쓸까요? (엔터 = 네 / n = 다시 보정) > ").strip().lower() not in ("n", "ㅜ"):
            print("   [카메라] 저장된 보정 사용")
        else:
            img = self.plane_calibrate()
            if img is None:
                return False
        if img is None:
            img = self.photo()
        if board == chess.Board():
            for w in self.V.learn(img, board):
                print("   [카메라] (주의) " + w)
            self.V.save(self.folder())
        st = self.V.read_state(img)
        self.V.last["state"] = st
        exp = self.V.expected(board)
        bad = [n for n in exp if st[n][0] != exp[n]]
        print("   [카메라] 판 상태 " + ("확인 완료" if not bad else "이상: " + ", ".join(bad) + " 칸이 예상과 다르게 보임"))
        self.V.draw_debug(img, "vision_debug.jpg")
        print("   [카메라] 인식 결과 그림: vision_debug.jpg")
        return True

    def setup(self, board):
        if self.plane:
            return self.plane_setup(board)
        img = self.photo()
        if self.layout.meta.get("board_pose"):         # 실물 판: 마커 없음 -> 저장된 클릭 보정 또는 새로 클릭
            if self.load_cam() and input("   저장된 카메라 위치를 쓸까요? (엔터 = 네 / n = 다시 클릭) > ").strip().lower() not in ("n", "ㅜ"):
                print("   [카메라] 저장된 카메라 위치 사용")
                r = {"ok": True}
            else:
                print("   [카메라] 사진에서 8x8 칸 영역의 바깥 귀퉁이 4개를 a1 -> h1 -> h8 -> a8 순서로 클릭하세요.")
                r = self.click_calibrate(img)
                if not r["ok"]:
                    return False
        else:
            r = self.V.calibrate(img)
            print("   [카메라] " + r.get("text", ""))
        if not r["ok"]:
            if input("   마커 대신 판 귀퉁이 4개를 직접 클릭해서 보정할까요? (y/n) > ").strip().lower() not in ("y", "ㅛ", "네", "응"):
                return False
            r = self.click_calibrate(img)
            if not r["ok"]:
                return False
        if board == chess.Board():
            for w in self.V.learn(img, board):
                print("   [카메라] (주의) " + w)
            v = self.V.verify(img, board)
            print("   [카메라] 시작 배치 " + ("확인 완료" if v["ok"] else "이상: " + v["text"]))
        self.V.draw_debug(img, "vision_debug.jpg")
        print("   [카메라] 인식 결과 그림: vision_debug.jpg")
        return True

    def verify(self, board, squares, sync_fn=None):
        img = self.photo()
        r = self.V.verify(img, board, check_squares=squares)
        print("   [카메라] " + r["text"])
        if r["ok"]:
            self.V.adapt(img, board)
            return True
        self.V.draw_debug(img, "vision_debug.jpg")
        if sync_fn:                                        # 시뮬: 기물을 제자리에 놓고 다시 확인
            sync_fn()
            img = self.photo()
            r = self.V.verify(img, board, check_squares=squares)
            print("   [카메라] 정리 후 다시 확인: " + r["text"])
        else:
            input("   판을 바로잡은 뒤 엔터를 눌러 주세요 > ")
            img = self.photo()
            r = self.V.verify(img, board, check_squares=squares)
            print("   [카메라] 다시 확인: " + r["text"])
        return r["ok"]

    def precheck(self, board, steps):
        """
        움직이기 전에 찍어서, 이번 수에 관련된 칸이 예상과 같은지 확인.
        반환 (ok, 문장). ok=False 면 움직이지 않는 게 좋음
        """
        img = self.photo()
        self.last_img = img
        st = self.V.read_state(img)
        exp = self.V.expected(board)
        sqs = []
        for s_ in steps:
            if s_["do"] == "move_piece":
                sqs += [s_["from"]] + ([s_["to"]] if s_["to"] in exp else [])
            elif s_["do"] == "manual":
                sqs.append(s_["square"])
        lab = {".": "빈칸", "W": "흰 기물", "B": "검은 기물"}
        bad = [(n, exp[n], st[n][0]) for n in dict.fromkeys(sqs) if st[n][0] != exp[n]]
        other = [n for n in exp if n not in sqs and st[n][0] != exp[n]]
        self.V.last["state"] = st
        self.before = {k: v[0] for k, v in st.items()}       # 옮기기 전 상태 (옮긴 뒤 '바뀐 칸'만 보려고)
        self.involved = set(sqs)
        if bad:
            self.V.draw_debug(img, "vision_debug.jpg")
            return False, ("카메라로 보니 " + ", ".join(f"{n}에 {lab[v]}이(가) 보여요 (예상: {lab[e]})" for n, e, v in bad))
        msg = "카메라 확인: 옮길 칸 상태 정상"
        if other:
            msg += f" (다른 칸 {', '.join(other)}은 예상과 다르게 보임)"
        return True, msg

    def adjust_picks(self, board, steps, max_shift=None, min_shift=0.004):
        """방금 찍은 사진에서 집을 기물의 실제 위치를 찾아 집는 좌표를 고침. 반환: 안내 문장 목록"""
        img = getattr(self, "last_img", None)
        if img is None:
            return []
        s = self.layout.s
        max_shift = max_shift or 0.6 * s
        notes = []
        for st in steps:
            if st["do"] != "move_piece" or st["from"] not in self.layout.sq:
                continue
            p = board.piece_at(chess.parse_square(st["from"]))
            if p is None:
                continue
            r = self.V.locate(img, st["from"], p.color)
            if r is None:
                notes.append(f"{st['from']}: 기물 위치를 못 찾아서 칸 중심으로 집음")
                continue
            d = math.hypot(r["dx"], r["dy"])
            if d > max_shift:
                notes.append(f"{st['from']}: {d*1000:.0f} mm 어긋나 보이지만 너무 커서 무시 (칸 중심으로 집음)")
                continue
            if d >= min_shift:
                st["pick"][0] = round(st["pick"][0] + r["dx"], 5)
                st["pick"][1] = round(st["pick"][1] + r["dy"], 5)
                notes.append(f"{st['from']}: 기물이 칸 중심에서 {d*1000:.0f} mm 어긋나 있어서 그 위치로 집음")
        return notes

    def verify_real(self, board, squares):
        """실물: 수를 둔 뒤 확인. 틀리면 다시 찍기 / 취소 / 무시. 반환 'ok' | 'undo' | 'ignore'"""
        while True:
            img = self.photo()
            r = self.V.verify(img, board, check_squares=[])          # 실물 기물은 모양이 달라 중심 오차는 안 봄
            before = getattr(self, "before", None)
            if before is not None and not r["ok"]:
                # 이번 수에 관련된 칸 + 옮기기 전과 비교해 바뀐 칸만 문제로 봄
                # (원래부터 잘못 보이던 칸은 무시: 조명/그림자 때문에 늘 틀리게 보이는 칸)
                after = {k: v[0] for k, v in self.V.last["state"].items()}
                rel = set(getattr(self, "involved", set())) | {n for n in after if after[n] != before.get(n)}
                mism = [m for m in r["mismatch"] if m[0] in rel]
                lab = {".": "빈칸", "W": "흰 기물", "B": "검은 기물"}
                r = {"ok": not mism, "mismatch": mism,
                     "text": "판 상태 불일치: " + ", ".join(f"{n}(예상 {lab[e]}, 보임 {lab[v]})" for n, e, v in mism)}
            if r["ok"]:
                print("   [카메라] 옮긴 결과 확인: 판 상태 일치")
                self.V.adapt(img, board)
                return "ok"
            self.V.draw_debug(img, "vision_debug.jpg")
            print("   [카메라] " + r["text"])
            a = input("   r = 판을 고친 뒤 다시 찍기 / u = 이 수 취소 / 엔터 = 무시하고 진행 > ").strip().lower()
            if a in ("u", "ㅕ", "취소"):
                return "undo"
            if a not in ("r", "ㄱ"):
                return "ignore"

    def close(self):
        self.src.close()


def main():
    ap = argparse.ArgumentParser(description="자연어 체스 로봇 (OMX-F, Gazebo)")
    ap.add_argument("--layout", default="b8_22/square_centers.json", help="make_chess.py 가 만든 square_centers.json")
    ap.add_argument("--dry-run", action="store_true", help="ROS/Gazebo 없이 계획만 출력")
    ap.add_argument("--no-gz", action="store_true", help="Gazebo 기물 순간이동/생성 안 함 (팔만 움직임)")
    ap.add_argument("--spawn", action="store_true", help="시작할 때 체스판과 기물 32개를 Gazebo에 생성")
    ap.add_argument("--world", default=None, help="Gazebo world 이름 (기본: 자동 감지)")
    ap.add_argument("--carry", choices=["teleport", "physics"], default="teleport")
    ap.add_argument("--jaw", default="auto", help="집게 방향: auto(주변 기물 보고 고름, 기본) / diagonal / radial / 각도(deg)")
    ap.add_argument("--grip-open", type=float, default=None, help="집게 벌림 [rad] (SRDF: open=1.0, close=0.0) 기본: 판 설정값, 없으면 0.35")
    ap.add_argument("--grip-close", type=float, default=None, help="집을 때 닫는 값 [rad] 기본: 판 설정값, 없으면 0.12")
    ap.add_argument("--speed", type=float, default=None, help="그리퍼 끝 이동 속도 [m/s] 기본: 판 설정값, 없으면 0.06")
    ap.add_argument("--no-locate", action="store_true", help=argparse.SUPPRESS)
    ap.add_argument("--locate", action="store_true", help="(실물, 시험 중) 카메라로 기물 실제 위치를 찾아 그 위치로 집기")
    ap.add_argument("--no-confirm", action="store_true", help="(실물, 카메라 없음) 수마다 '제대로 옮겨졌나요?' 묻지 않기")
    ap.add_argument("--grip-time", type=float, default=1.0, help="집게 여닫는 시간 [s] (클수록 천천히, 0 = 모터 기본 속도)")
    ap.add_argument("--grasp-h", type=float, default=None, help="(실물 판) 판 윗면 위 집는 높이 [m], 기본 0.012")
    ap.add_argument("--camera", choices=["auto", "sim", "usb", "file", "none"], default="auto",
                    help="auto: Gazebo 실행이면 sim 카메라, --dry-run 이면 없음")
    ap.add_argument("--cam-index", type=int, default=0, help="usb 카메라 번호 (/dev/videoN)")
    ap.add_argument("--cam-file", default=None, help="file 모드에서 쓸 사진")
    ap.add_argument("--hfov", type=float, default=78.0, help="실제 카메라 가로 화각[deg] (캘리브레이션 파일 없을 때)")
    ap.add_argument("--calib", default=None, help="카메라 캘리브레이션 JSON {K, dist, size}")
    ap.add_argument("--no-verify", action="store_true", help="수를 둔 뒤 카메라 확인 생략")
    ap.add_argument("--llm", choices=["auto", "off", "always"], default="auto",
                    help="auto: 키워드 해석이 실패하면 LLM 사용 (키가 있을 때) / always: 항상 LLM / off: 안 씀")
    ap.add_argument("--llm-model", default=None, help="LLM 모델 이름 (기본: Claude haiku / OpenAI gpt-4o-mini)")
    ap.add_argument("--llm-no-confirm", action="store_true", help="LLM 해석 결과를 묻지 않고 바로 실행")
    a = ap.parse_args()

    layout = Layout(a.layout)
    m = layout.meta
    a.grip_open = a.grip_open if a.grip_open is not None else m.get("grip_open", 0.35)
    a.grip_close = a.grip_close if a.grip_close is not None else m.get("grip_close", 0.12)
    a.speed = a.speed if a.speed is not None else m.get("speed", 0.06)
    if a.grasp_h is not None:
        layout.set_grasp_h(a.grasp_h)
    real_board = bool(m.get("board_pose"))
    if real_board and not layout.taught:
        print("!! 판 위치를 아직 안 가르쳤습니다 (board_pose.json 없음). 대략값으로 움직이니 위험할 수 있어요.")
        print("   먼저: python3 teach_board.py --layout " + a.layout)
        if not a.dry_run and input("   그래도 계속할까요? (y/n) > ").strip().lower() not in ("y", "ㅛ"):
            return
    if layout.n != 8:
        sys.exit("이 프로그램은 8x8 판용입니다. make_chess.py --board 8 로 만든 파일을 써 주세요.")
    def make_planner():
        return MotionPlanner(layout, jaw=a.jaw if a.jaw in ("auto", "diagonal", "radial") else float(a.jaw),
                             grip_open=a.grip_open, grip_close=a.grip_close, speed=a.speed)
    planner = make_planner()
    board, tracker = chess.Board(), PieceTracker()

    world = None
    if not a.dry_run and not a.no_gz:
        world = GzWorld(a.world)
        print(f"Gazebo world: {world.world}")
        if a.spawn:
            print("체스판·기물 생성 중... (1분 정도 걸려요)")
            ok, n = world.spawn_all(layout, tracker)
            print(f"생성 {ok}/{n}")

    if a.dry_run:
        from arm_executor import DryRunExecutor
        ex = DryRunExecutor()
    else:
        from arm_executor import RosExecutor
        ex = RosExecutor()
        ex.q4_offset = layout.wrist_offset
        ex.grip_time = a.grip_time
        if layout.wrist_offset:
            print(f"손목(14번) 각도 보정: {math.degrees(layout.wrist_offset):+.0f}도")
    if real_board:
        print("기본 자세(카메라 밖)로 이동...")
        ex.go_joints(planner.photo_q, 4.0)
    else:
        print("준비 자세로 이동...")
        ex.go_joints(planner.ready_q, 4.0)

    llm = None
    if a.llm != "off":
        try:
            from llm_parser import LLMParser
            llm = LLMParser(model=a.llm_model)
            print(f"LLM 해석기: {llm.provider} / {llm.model} ({'항상' if a.llm == 'always' else '키워드 해석 실패 시'})")
        except RuntimeError as e:
            print(f"LLM 해석기 꺼짐: {e}")

    vis = None
    if a.camera != "none" and not (a.camera == "auto" and a.dry_run):
        try:
            vis = VisionHelper(a, layout, ex, world, lambda: planner)
            print("카메라로 판 위치 확인 중...")
            if not vis.setup(board):
                print("   카메라 보정 실패 -> 카메라 없이 진행합니다.")
                vis.close(); vis = None
            else:
                planner = make_planner()          # 보정된 칸 좌표로 경로 다시 계산
        except Exception as e:
            print(f"   카메라를 쓸 수 없어 카메라 없이 진행합니다: {e}")
            vis = None
    sync_fn = (lambda: world.sync(layout, tracker)) if world else None

    if real_board:
        bx, by, th = layout.pose
        print(f"\n판: 8x8, 칸 {layout.s*100:.1f} cm, 판 중심 (로봇 기준) x {bx*100:.1f} y {by*100:.1f} cm, "
              f"판 윗면 {layout.top*100:.1f} cm, 집는 높이 판 위 {layout.grasp_h*100:.1f} cm")
        print("로봇 팔이 닿는 칸 (o = 닿음, x = 안 닿음 — x 칸이 들어가는 수는 거절):")
        print(planner.reach_map())
        if layout.grave:
            print("잡힌 기물: 가르친 책상 위 자리에 로봇이 놓음")
        else:
            print("잡힌 기물: 로봇이 멈추고 사람이 손으로 치움")
        print("'도움말'로 명령 예시 보기")
    else:
        print(f"\n판: 8x8, 칸 {layout.s*100:.1f} cm, 로봇 중심~판 {layout.gap*100:.1f} cm. '도움말'로 명령 예시 보기")
    show_board(board)
    try:
        while True:
            st = status_line(board)
            if st:
                print(">> " + st)
            try:
                text = input(f"\n[{SIDE_KO[board.turn]} 차례] 명령 > ").strip()
            except EOFError:
                break
            if not text:
                continue
            if text in ("종료", "끝", "quit", "exit"):
                break
            if text in ("도움말", "help", "?"):
                print(HELP); continue
            if text in ("판", "보드", "판 보여줘", "board"):
                show_board(board); continue
            if text in ("되돌리기", "무르기", "undo"):
                if board.move_stack:
                    mv = board.pop()
                    print(f"   마지막 수({chess.square_name(mv.from_square)}→{chess.square_name(mv.to_square)})를 취소했어요. "
                          "판의 기물도 손으로 되돌려 주세요.")
                    show_board(board)
                else:
                    print("   되돌릴 수가 없습니다.")
                continue
            if real_board and (text.startswith("위치") or text.startswith("point")):
                # 팔을 그 칸 위(기물 머리 위)로 보내서 위치가 맞는지 눈으로 확인
                parts = text.split()
                sq = parts[-1].lower() if len(parts) > 1 else ""
                if sq not in layout.sq:
                    print("   예: 위치 e2"); continue
                c = layout.sq[sq]
                z = planner.clear_z + 0.005
                try:
                    q0 = planner.ready_q
                    path = planner._travel(planner.ready_xyz, (c["x"], c["y"]), z, set(), "위치 확인")
                    traj = planner._ik_path(path, q0, "위치 확인")
                except IKError as e:
                    print(f"   그 칸 위로 갈 수 없습니다: {e}"); continue
                ex.go_joints(planner.ready_q, 2.5)
                ex.run([("traj", traj, f"{sq} 위로")])
                input(f"   집게 끝이 {sq} 기물 머리 바로 위 가운데에 있나요? 보고 엔터 > ")
                back = planner._ik_path(list(reversed(path)), traj[-1][0], "복귀")
                ex.run([("traj", back, "복귀")])
                ex.go_joints(planner.photo_q, 2.5)
                continue
            if text.replace(" ", "") in ("닿는칸", "범위", "reach"):
                print(planner.reach_map()); continue
            if text.startswith("가능한"):
                moves = sorted(board.legal_moves, key=lambda m: (board.piece_type_at(m.from_square), m.uci()))
                print("   " + " / ".join(ko_move(board, m).split(" ", 1)[1] for m in moves)); continue
            if text in ("정리", "동기화", "sync"):
                if world:
                    bad = world.sync(layout, tracker)
                    print("   기물 위치 정리 완료" + (f" (실패: {', '.join(bad)})" if bad else ""))
                continue
            if text in ("확인", "보정", "학습", "인식", "사람", "클릭보정", "클릭 보정") and vis is None:
                print("   카메라가 꺼져 있습니다."); continue
            if text == "확인":
                vis.verify(board, [], sync_fn); continue
            if text == "보정" and not vis.plane:
                r = vis.V.calibrate(vis.photo())
                print("   [카메라] " + r.get("text", ""))
                planner = make_planner(); continue
            if text in ("클릭보정", "클릭 보정") or (text == "보정" and vis.plane):
                if vis.plane:
                    img = vis.plane_calibrate()
                    if img is not None:
                        if board == chess.Board():
                            for w in vis.V.learn(img, board):
                                print("   [카메라] (주의) " + w)
                        vis.V.save(vis.folder())
                        print("   [카메라] 보정 저장. 지금 판이 시작 배치가 아니면 시작 배치에서 '학습'을 한 번 해 주세요.")
                else:
                    vis.click_calibrate()
                continue
            if text == "학습" and vis.plane:
                if board != chess.Board():
                    print("   '학습'은 판이 시작 배치일 때만 할 수 있어요. ('새 게임' 후 기물을 시작 배치로)"); continue
                for w in vis.V.learn(vis.photo(), board) or ["학습 완료"]:
                    print("   [카메라] " + w)
                vis.V.save(vis.folder()); continue
            if text == "학습":
                print("   " + ("; ".join(vis.V.learn(vis.photo(), board)) or "지금 판 상태로 색을 다시 배웠습니다.")); continue
            if text in ("인식", "사람"):
                r = vis.V.detect_move(vis.photo(), board)
                if r["status"] in ("same", "none"):
                    print("   [카메라] " + r["text"]); continue
                move = r["moves"][0] if r["status"] == "ok" else ask_choice(board, {
                    "candidates": [m.uci() for m in r["moves"]], "text": r["text"]})
                if move is None:
                    continue
                print(f"   [카메라] 사람이 둔 수: {ko_move(board, move)}")
                tracker.commit(tracker.annotate(plan_actions(board, move, layout)))
                board.push(move)
                show_board(board); continue
            if text in ("새 게임", "새게임", "reset"):
                board.reset()
                if world:
                    for m in tracker.spawned:
                        world.remove(m)
                tracker.reset()
                if world:
                    world.sync(layout, tracker)
                show_board(board); continue

            if board.is_game_over():
                print("   게임이 끝났습니다. '새 게임'으로 다시 시작해 주세요."); continue

            # 1) 해석: 키워드 규칙 -> (실패하면) LLM
            p = parse(text, board) if a.llm != "always" or llm is None else {"ok": False, "text": ""}
            if not p["ok"] and llm is not None:
                print("   (LLM 으로 해석 중...)")
                q = llm.parse(text, board)
                if q["ok"]:
                    from llm_parser import describe
                    print(f"   [LLM 해석] {describe(q['cmd'])}")
                    if not a.llm_no_confirm:
                        yn = input("   이렇게 둘까요? (엔터 = 네, n = 아니오) > ").strip().lower()
                        if yn in ("n", "no", "아니", "아니오", "ㄴ"):
                            print("   취소했습니다. 다시 말해 주세요."); continue
                    p = q
                else:
                    p = {"ok": False, "text": (p["text"] + " / " if p.get("text") else "") + q["text"]}
            if not p["ok"]:
                print("   ?? " + p["text"] + " 다시 입력해 주세요."); continue
            cmd = p["cmd"]
            if "castle" in cmd and cmd["castle"] is None:
                a2 = input("   킹사이드(짧은)와 퀸사이드(긴) 중 어느 쪽인가요? > ")
                cmd["castle"] = "queenside" if any(k in a2 for k in ("퀸", "긴", "롱", "q")) else "kingside"

            # 2) 규칙 판정
            r = resolve_move(board, cmd)
            if r["status"] == "illegal":
                print("   XX 둘 수 없는 수: " + r["text"] + " 다시 입력해 주세요."); continue
            move = r["move"] if r["status"] == "ok" else ask_choice(board, r)
            if move is None:
                print("   취소했습니다."); continue

            # 3) 동작 계획 (칸에 팔이 닿는지까지 미리 확인)
            steps = plan_actions(board, move, layout)
            if real_board:
                far = sorted({sq for st in steps if st["do"] == "move_piece" for sq in (st["from"], st["to"])
                              if sq in layout.sq and not planner.reachable(sq)})
                if far:
                    print(f"   XX 로봇 팔이 닿지 않는 칸이 있어요: {', '.join(far)}. 다른 수를 입력해 주세요. ('닿는 칸'으로 지도 보기)")
                    continue
            if vis and real_board:
                ok_pre, msg = vis.precheck(board, steps)
                print("   [카메라] " + msg)
                if not ok_pre:
                    yn = input("   그래도 움직일까요? (y = 네 / 엔터 = 아니오, 판을 확인) > ").strip().lower()
                    if yn not in ("y", "ㅛ", "네"):
                        print("   움직이지 않았어요. 판을 고치거나 다른 수를 입력해 주세요. (그림: vision_debug.jpg)")
                        continue
                if a.locate and not a.no_locate:
                    for nt in vis.adjust_picks(board, steps):
                        print("   [카메라] " + nt)
            new_state = tracker.annotate(steps)
            try:
                try:
                    segs, warns = planner.plan(steps, board=board)
                except IKError:
                    if not any(st.get("to") == "graveyard" for st in steps):
                        raise
                    # 보관 자리로 못 가면: 잡힌 기물은 사람이 치우게 바꿔서 다시 계획
                    steps = [({"do": "manual", "square": st["from"],
                               "text": f"{st['from']}의 잡힌 기물을 손으로 판 밖에 치워 주세요 (보관 자리에 팔이 못 감)"}
                              if st.get("to") == "graveyard" else st) for st in steps]
                    new_state = tracker.annotate(steps)
                    segs, warns = planner.plan(steps, board=board)
            except IKError as e:
                print(f"   XX 로봇 팔로 실행할 수 없음: {e}. 판 상태는 그대로입니다."); continue
            print(f"   >> {ko_move(board, move)}")
            for w in warns:
                print("   (주의) " + w)

            # 4) 실행 -> 성공하면 판 반영
            if real_board:                      # 실물: 접힌 자세 -> 준비 자세에서 시작, 끝나면 다시 접어서 카메라 밖으로
                ex.go_joints(planner.ready_q, 2.5)
            ok_run = ex.run(segs, world=world, layout=layout, carry=a.carry)
            if real_board:
                ex.go_joints(planner.photo_q, 2.5)
            if ok_run and real_board and vis is None and not a.no_confirm:
                yn = input("   제대로 옮겨졌나요? (엔터 = 네 / n = 실패, 판 상태 그대로) > ").strip().lower()
                if yn in ("n", "no", "ㅜ", "아니", "실패"):
                    print("   판 상태는 바꾸지 않았어요. 기물을 원래 자리에 놓고 같은 명령을 다시 입력해 주세요.")
                    continue
            if ok_run:
                tracker.commit(new_state)
                san = board.san(move)
                board.push(move)
                print(f"   완료: {san}")
                if vis and not a.no_verify and real_board:
                    if vis.verify_real(board, []) == "undo":
                        board.pop()
                        print("   이 수를 취소했어요. 판의 기물을 원래 자리로 되돌려 주세요.")
                elif vis and not a.no_verify:
                    sq = [s["to"] for s in steps if s["do"] == "move_piece" and s["to"] != "graveyard"]
                    sq += [s["square"] for s in steps if s["do"] == "promote"]
                    vis.verify(board, sq, sync_fn)
                show_board(board)
            else:
                print("   실행 실패 — 판 상태는 바꾸지 않았어요. 기물이 어긋났으면 '정리'를 입력해 주세요.")
    except KeyboardInterrupt:
        print()
    finally:
        if vis:
            vis.close()
        ex.close()


if __name__ == "__main__":
    main()
