#!/usr/bin/env python3
"""
웹캠 실시간 화면 + 인식 결과 겹쳐 보기 (로봇 없이 카메라만).

화면에 보이는 것
  빨간 테두리   찾은 ArUco 마커 (id 번호)
  파란 격자     보정된 64칸 위치 (보정 후)
  W / B / .    칸마다 흰 기물 / 검은 기물 / 빈칸 (학습 후)

키
  a  마커로 자동 보정 (마커가 2개 이상 보이면 자동으로도 계속 맞춤)
  c  화면을 멈추고 판 귀퉁이 4개 클릭 보정 (a1 -> h1 -> h8 -> a8)
  l  지금 판이 시작 배치라고 보고 색 학습 (이후 W/B/. 표시)
  s  지금 화면 저장 (snapshot_번호.jpg)
  q 또는 Esc  끝내기

실행: python3 live_view.py --cam-index 0
"""
import argparse
import sys
import time
import cv2
import numpy as np

from chess_rules import Layout
from chess_vision import ChessVision, Camera, detect_markers, click_corners, SAMPLE_Z


def open_cam(index, w=1920, h=1080):
    backend = (cv2.CAP_V4L2 if sys.platform.startswith("linux") else
               cv2.CAP_AVFOUNDATION if sys.platform == "darwin" else cv2.CAP_ANY)
    cap = cv2.VideoCapture(index, backend)
    if sys.platform.startswith("linux"):
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
    if not cap.isOpened():
        sys.exit(f"카메라 {index}번을 열 수 없습니다.")
    return cap


def draw_overlay(V, frame, calibrated, state, msg):
    out = frame.copy()
    for k, c in detect_markers(frame).items():
        cv2.polylines(out, [c.astype(np.int32)], True, (0, 0, 255), 3)
        cv2.putText(out, str(k), tuple(c[0].astype(int)), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
    if calibrated:
        s = V.L.s
        for n, c in V.L.sq.items():
            corners = [[c["x"] + dx * s / 2, c["y"] + dy * s / 2, V.L.top] for dx, dy in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
            cv2.polylines(out, [V.cam.project(corners).astype(np.int32)], True, (255, 180, 0), 1)
            if state:
                lab, _ = state[n]
                u, v = V.cam.project([[c["x"], c["y"], V.L.top + SAMPLE_Z]])[0].astype(int)
                col = {".": (0, 200, 0), "W": (255, 0, 255), "B": (0, 140, 255)}[lab]
                cv2.putText(out, lab, (u - 9, v + 9), cv2.FONT_HERSHEY_SIMPLEX, 0.9, col, 2)
        for name in ("a1", "h1", "h8", "a8"):
            c = V.L.sq[name]
            u, v = V.cam.project([[c["x"], c["y"], V.L.top]])[0].astype(int)
            cv2.putText(out, name, (u - 14, v - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 0), 2)
    cv2.rectangle(out, (0, 0), (out.shape[1], 46), (0, 0, 0), -1)
    cv2.putText(out, msg, (12, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--layout", default="b8_22/square_centers.json")
    ap.add_argument("--cam-index", type=int, default=0)
    ap.add_argument("--hfov", type=float, default=78.0, help="카메라 가로 화각 [deg]")
    ap.add_argument("--file", default=None, help="웹캠 대신 사진 파일로 시험")
    a = ap.parse_args()

    L = Layout(a.layout)
    V = ChessVision(L, Camera.from_hfov(1920, 1080, a.hfov))
    cap = None if a.file else open_cam(a.cam_index)
    calibrated, learned, clicked = False, False, False
    state, i, snap = None, 0, 0
    msg = "a: auto calib  c: click 4 corners  l: learn (start position)  s: save  q: quit"
    win = "chess camera (live)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 1280, 720)
    t0 = time.time()
    while True:
        if cap:
            ok, frame = cap.read()
            if not ok:
                print("카메라에서 화면을 못 받았습니다."); break
        else:
            frame = cv2.imread(a.file)
        i += 1
        # 마커가 보이면 1초마다 자동 보정 (클릭 보정을 쓴 뒤에는 자동으로 덮어쓰지 않음)
        if not clicked and time.time() - t0 > 1.0:
            t0 = time.time()
            r = V.calibrate(frame, apply=True)
            if r["ok"]:
                calibrated = True
                msg = f"[{r['mode']}] err {r['reproj_px']:.1f}px  shift x{r['shift_mm'][0]:+.1f} y{r['shift_mm'][1]:+.1f}mm rot {r['rot_deg']:+.1f}deg"
        if calibrated and learned and i % 3 == 0:
            state = V.read_state(frame)
        cv2.imshow(win, draw_overlay(V, frame, calibrated, state, msg))
        k = cv2.waitKey(1) & 0xFF
        if k in (ord("q"), 27):
            break
        if k == ord("a"):
            clicked = False
            r = V.calibrate(frame)
            calibrated = r["ok"]
            msg = r.get("text", "")[:90] if r["ok"] else "markers not found (need 2+ of id 0-3)"
            print("   " + r.get("text", ""))
        if k == ord("c"):
            pts = click_corners(frame)
            if pts is not None:
                r = V.calibrate_points(frame, pts)
                calibrated, clicked = r["ok"], r["ok"]
                msg = f"click calib  err {r.get('reproj_px', 0):.1f}px"
                print("   " + r["text"])
        if k == ord("l"):
            if not calibrated:
                msg = "calibrate first (a or c)"
            else:
                w = V.learn(frame)
                learned = True
                msg = "learned colors" + (" / WARN: " + "; ".join(w) if w else "")
                print("   " + msg)
        if k == ord("s"):
            snap += 1
            cv2.imwrite(f"snapshot_{snap}.jpg", frame)
            cv2.imwrite(f"snapshot_{snap}_overlay.jpg", draw_overlay(V, frame, calibrated, state, msg))
            print(f"   저장: snapshot_{snap}.jpg, snapshot_{snap}_overlay.jpg")
    if cap:
        cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
