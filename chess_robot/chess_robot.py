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
    rows.append("    a b c d e f g h      (대문자 = 백, 소문자 = 흑 / 로봇은 1행 쪽)")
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
        self.V = ChessVision(layout, cam)

    def photo(self, back=True):
        """팔을 뒤로 돌려 판을 비우고 찍은 뒤 준비 자세로 복귀"""
        pl = self.planner_factory()
        moved = hasattr(self.ex, "node")
        if moved:
            self.ex.go_joints(pl.photo_q, 2.5)
        img = self.src.grab()
        if moved and back:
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
        return r

    def setup(self, board):
        img = self.photo()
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
    ap.add_argument("--grip-open", type=float, default=0.35, help="집게 벌림 [rad] (SRDF: open=1.0, close=0.0)")
    ap.add_argument("--grip-close", type=float, default=0.12, help="집을 때 닫는 값 [rad]")
    ap.add_argument("--speed", type=float, default=0.06, help="그리퍼 끝 이동 속도 [m/s]")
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
            if text == "보정":
                r = vis.V.calibrate(vis.photo())
                print("   [카메라] " + r.get("text", ""))
                planner = make_planner(); continue
            if text in ("클릭보정", "클릭 보정"):
                vis.click_calibrate(); continue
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
            new_state = tracker.annotate(steps)
            try:
                segs, warns = planner.plan(steps, board=board)
            except IKError as e:
                print(f"   XX 로봇 팔로 실행할 수 없음: {e}. 판 상태는 그대로입니다."); continue
            print(f"   >> {ko_move(board, move)}")
            for w in warns:
                print("   (주의) " + w)

            # 4) 실행 -> 성공하면 판 반영
            if ex.run(segs, world=world, layout=layout, carry=a.carry):
                tracker.commit(new_state)
                san = board.san(move)
                board.push(move)
                print(f"   완료: {san}")
                if vis and not a.no_verify:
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
