#!/usr/bin/env python3
"""
실제 인쇄용 PDF (실제 크기). square_centers.json 의 칸 크기·마커 위치를 그대로 씀.
  1쪽 A3 세로: 체스판 + 판 마커(id 0~3) + 칸 이름 + 로봇 베이스 놓는 자리 + 100 mm 확인 선
  2쪽 A4:      기준 마커(id 10~13) 4장 + 붙이는 위치 표
인쇄할 때 반드시 '실제 크기(100%)'. '페이지에 맞춤'이면 크기가 바뀜. 뽑은 뒤 100 mm 선을 자로 확인.

사용: python3 make_print.py b8_22/square_centers.json chess_print.pdf
"""
import sys
import json
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.font_manager as fm
from matplotlib.patches import Rectangle
from matplotlib.backends.backend_pdf import PdfPages

import make_chess

for path in ("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
             "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"):
    try:
        fm.fontManager.addfont(path)
    except Exception:
        pass
plt.rcParams["font.family"] = ["Noto Sans CJK KR", "Noto Sans CJK JP", "DejaVu Sans"]
plt.rcParams["pdf.fonttype"] = 3

meta = json.load(open(sys.argv[1] if len(sys.argv) > 1 else "b8_22/square_centers.json"))
out = sys.argv[2] if len(sys.argv) > 2 else "chess_print.pdf"
S = meta["square_m"] * 1000
N = meta["board"]
GAP = meta["gap_m"] * 1000
HALF = N / 2 * S
BCX = GAP + HALF                       # 로봇 중심 -> 판 중심 (mm)


def rgb(s):
    return tuple(float(v) for v in s.split()[:3])


def page(w, h):
    fig = plt.figure(figsize=(w / 25.4, h / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, w); ax.set_ylim(0, h); ax.set_aspect("equal"); ax.axis("off")
    return fig, ax


def rect(ax, x0, y0, w, h, color, **kw):
    ax.add_patch(Rectangle((x0, y0), w, h, facecolor=color, edgecolor="none", **kw))


def marker(ax, cx, cy, size, mid, label=True):
    """(cx, cy) 페이지 mm. 마커 그림 위쪽 = 페이지 위쪽(판 먼 쪽)"""
    c = size / 6
    ax.add_patch(Rectangle((cx - size / 2 - c, cy - size / 2 - c), size + 2 * c, size + 2 * c,
                           facecolor="white", edgecolor="#bbbbbb", lw=0.3, ls=(0, (2, 2))))
    for i, row in enumerate(make_chess.ARUCO_BITS[mid]):
        for j, b in enumerate(row):
            if b == "1":
                rect(ax, cx - size / 2 + j * c, cy + size / 2 - (i + 1) * c, c, c, "black")
    if label:
        ax.text(cx, cy - size / 2 - c - 1.2, f"id {mid}", ha="center", va="top", fontsize=6, color="#666666")


def scale_bar(ax, x, y):
    ax.plot([x, x + 100], [y, y], color="black", lw=0.8)
    for k in range(0, 101, 10):
        ax.plot([x + k, x + k], [y, y + (3 if k % 50 == 0 else 1.5)], color="black", lw=0.6)
    ax.text(x + 50, y - 2, "이 선이 자로 정확히 100 mm 인지 확인 (아니면 '실제 크기'로 다시 인쇄)",
            ha="center", va="top", fontsize=6.5)


with PdfPages(out) as pdf:
    # ------------------------------------------------------------ 1쪽 A3
    W, H = 297.0, 420.0
    fig, ax = page(W, H)
    PX0, PY0 = W / 2, 85.0                       # 로봇 중심의 페이지 위치
    P = lambda x, y: (PX0 - y, PY0 + x)          # 로봇 좌표(mm) -> 페이지(mm). +x 위쪽, +y 왼쪽
    # 칸
    for f in range(N):
        for r in range(1, N + 1):
            light = (f + r) % 2 == 0
            x = GAP + (r - 1) * S; y = HALF - (f + 1) * S
            px, py = P(x, y + S)
            rect(ax, px, py, S, S, rgb(make_chess.SQ_COLOR["light" if light else "dark"]))
    bx, by = P(GAP, HALF)
    ax.add_patch(Rectangle((bx, by), N * S, N * S, facecolor="none", edgecolor="#333333", lw=0.4))
    # 칸 이름 (판 바깥, 마커 사이)
    for f in range(N):
        px, py = P(GAP + N * S + 3, HALF - (f + 0.5) * S)
        ax.text(px, py, "abcdefgh"[f], ha="center", va="bottom", fontsize=8, color="#444444")
    for r in range(1, N + 1):
        for side in (1, -1):
            px, py = P(GAP + (r - 0.5) * S, side * (HALF + 3))
            ax.text(px, py, str(r), ha="center", va="center", fontsize=8, color="#444444")
    # 판 마커
    for mid, v in meta["markers"]["board"].items():
        lx, ly = v["center"]
        px, py = P(BCX + lx * 1000, ly * 1000)
        marker(ax, px, py, v["size"] * 1000, int(mid))
    # 로봇 베이스 자리 (URDF 메쉬 기준 약 120 x 150 mm, 실제 로봇으로 확인)
    x0, y0 = P(-60, 75)
    ax.add_patch(Rectangle((x0, y0), 150, 120, facecolor="none", edgecolor="#d04040", lw=0.8, ls=(0, (4, 3))))
    cx, cy = P(0, 0)
    ax.plot([cx - 6, cx + 6], [cy, cy], color="#d04040", lw=0.8); ax.plot([cx, cx], [cy - 6, cy + 6], color="#d04040", lw=0.8)
    ax.text(cx, cy - 9, "+ = 로봇 좌표 원점 (베이스 판 중심)", ha="center", va="top", fontsize=6.5, color="#d04040")
    ax.text(cx, y0 + 120 - 4, "OMX 로봇 베이스 놓는 자리 (점선, 약 120 x 150 mm — 실제 로봇에 맞춰 확인)",
            ha="center", va="top", fontsize=6.5, color="#d04040")
    # 제목·설명
    ax.text(W / 2, H - 10, f"체스 로봇 판  |  칸 {S:.1f} mm, 판 {N * S:.1f} mm, 로봇 중심 ~ 판 {GAP:.0f} mm",
            ha="center", va="top", fontsize=10, weight="bold")
    ax.text(W / 2, H - 17, "A3 · 실제 크기(100%)로 인쇄 · 위쪽이 8행(흑), 아래쪽이 1행(백·로봇 쪽) · 마커 그림이 이 방향 그대로 위를 향하게",
            ha="center", va="top", fontsize=6.5, color="#444444")
    scale_bar(ax, W / 2 - 50, 12)
    pdf.savefig(fig); plt.close(fig)

    # ------------------------------------------------------------ 2쪽 A4 기준 마커
    W, H = 210.0, 297.0
    fig, ax = page(W, H)
    ax.text(W / 2, H - 12, "기준 마커 (id 10~13) — 오려서 책상에 붙이기", ha="center", va="top", fontsize=11, weight="bold")
    ax.text(W / 2, H - 20, "마커 그림 위쪽이 판 먼 쪽(8행)을 향하게. 위치는 로봇 베이스 중심 기준 (앞 = 판 쪽, 왼쪽 = a열 쪽)",
            ha="center", va="top", fontsize=7, color="#444444")
    pos_name = {10: "로봇 왼쪽", 11: "로봇 오른쪽", 12: "먼 오른쪽", 13: "먼 왼쪽"}
    items = sorted(meta["markers"]["robot"].items(), key=lambda kv: int(kv[0]))
    for k, (mid, v) in enumerate(items):
        cx = 55 + (k % 2) * 100; cy = 225 - (k // 2) * 75
        marker(ax, cx, cy, v["size"] * 1000, int(mid), label=False)
        x, y = v["center"]
        side = "왼쪽" if y > 0 else "오른쪽"
        ax.text(cx, cy - v["size"] * 1000 / 2 - 9, f"id {mid} · {pos_name[int(mid)]}", ha="center", va="top", fontsize=8, weight="bold")
        ax.text(cx, cy - v["size"] * 1000 / 2 - 15,
                f"마커 중심: 앞 {x * 1000:+.0f} mm, {side} {abs(y) * 1000:.0f} mm", ha="center", va="top", fontsize=7.5)
    ax.text(W / 2, 62, "붙이는 법: 로봇 베이스 중심에서 '앞' 방향(판 쪽)으로 x mm, 옆으로 y mm 인 곳에 마커 중심을 맞춤.\n"
            "1쪽 판을 로봇 베이스 점선 자리에 맞춰 놓으면, 판 아래쪽 + 표시가 로봇 중심.\n"
            "기준 마커는 한 번 붙이면 움직이지 않게. 판이 조금 밀려도 카메라가 자동으로 보정함.",
            ha="center", va="top", fontsize=7, linespacing=1.6)
    scale_bar(ax, W / 2 - 50, 22)
    pdf.savefig(fig); plt.close(fig)
print("저장:", out)
