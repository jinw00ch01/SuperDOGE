"""README 의 그래프 두 장을 다시 그린다.

    python3 docs/assets/make_charts.py

before_after.png : 원본 대비 수치 여섯 개 (값의 출처는 README 표의 각 문서)
rl_results.png   : 넘어짐 복구 학습 곡선 (isaac_sim/rl/checkpoints/self_right_log.csv) 과
                   구동 제어기 비교 (docs/engineering/reinforcement-learning.md 의 표)
"""
import csv
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
for f in ("NanumSquareR.ttf", "NanumSquareB.ttf"):
    p = "/usr/share/fonts/truetype/nanum/" + f
    if os.path.exists(p):
        font_manager.fontManager.addfont(p)
plt.rcParams.update({"font.family": "NanumSquare", "axes.unicode_minus": False})

BEFORE, AFTER = "#9ec5f4", "#257de0"
INK, MUTED, RULE = "#1f2933", "#5f6b7a", "#d9dee5"


def bare(ax):
    for s in ax.spines.values():
        s.set_visible(False)
    ax.tick_params(length=0, colors=INK)


def before_after():
    # (제목, 단위·읽는 법, 원본 값, 원본 라벨, 개선판 값, 개선판 라벨, 축 최대)
    panels = [
        ("광물 위치 추정 오차", "수평 오차 중앙값 · 낮을수록 좋다", 18.7, "18.7 cm", 3.7, "3.7 cm", 22),
        ("접근하다 목표를 놓친 비율", "같은 조건 10 분 · 낮을수록 좋다", 45, "20 번 중 9 번", 0, "11 번 중 0 번", 60),
        ("전복 횟수", "로버 16 대 × 15 분 · 낮을수록 좋다", 8, "8 회", 2.5, "2~3 회", 9.5),
        ("구동 접지력", "설정한 마찰 대비 · 높을수록 좋다", 62.5, "60~65 %", 100, "100 %", 125),
        ("실행 속도", "로버 3 대, 실시간 대비 · 높을수록 좋다", 0.24, "0.24 배", 0.63, "0.63 배", 0.8),
        ("동시에 운용한 로버", "표준 시험 기준 · 높을수록 좋다", 2, "2 대", 3, "3 대", 3.7),
    ]
    fig, axes = plt.subplots(2, 3, figsize=(12.8, 5.4), dpi=125)
    fig.patch.set_facecolor("white")
    for ax, (title, sub, b, bl, a, al, xmax) in zip(axes.ravel(), panels):
        bare(ax)
        ax.barh([1, 0], [b, a], color=[BEFORE, AFTER], height=0.58)
        ax.set_xlim(0, xmax)
        ax.set_ylim(-0.6, 2.25)
        ax.set_yticks([1, 0])
        ax.set_yticklabels(["원본", "SuperDOGE"], fontsize=11)
        ax.set_xticks([])
        ax.axvline(0, color=RULE, lw=1)
        for y, v, lab in ((1, b, bl), (0, a, al)):
            ax.text(v + xmax * 0.02, y, lab, va="center", ha="left", fontsize=11.5,
                    color=INK, fontweight="bold")
        ax.text(0, 2.08, title, fontsize=13, fontweight="bold", color=INK, va="bottom")
        ax.text(0, 1.62, sub, fontsize=9.5, color=MUTED, va="bottom")
    fig.subplots_adjust(left=0.085, right=0.985, top=0.93, bottom=0.03, wspace=0.42, hspace=0.32)
    fig.savefig(os.path.join(HERE, "before_after.png"), facecolor="white")
    plt.close(fig)


def rl_results():
    xs, ys = [], []
    with open(os.path.join(REPO, "isaac_sim/rl/checkpoints/self_right_log.csv")) as f:
        for row in csv.DictReader(f):
            if int(row["episodes"]) >= 50:          # 표본이 적은 처음 몇 줄은 뺀다
                xs.append(int(row["samples"]) / 1e4)
                ys.append(float(row["success"]) * 100)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.8, 4.3), dpi=125,
                                   gridspec_kw={"width_ratios": [1.15, 1]})
    fig.patch.set_facecolor("white")

    bare(ax1)
    ax1.plot(xs, ys, color=AFTER, lw=2)
    ax1.axhline(23, color=MUTED, lw=1, ls=(0, (4, 3)))
    ax1.text(198, 26, "무작위 동작 23 %", color=MUTED, fontsize=10.5, ha="right")
    ax1.text(xs[-1] + 3, ys[-1], f"{ys[-1]:.0f} %", color=AFTER, fontsize=12, fontweight="bold", va="center")
    ax1.set_xlim(0, 215)
    ax1.set_ylim(0, 105)
    ax1.set_yticks([0, 25, 50, 75, 100])
    ax1.set_yticklabels(["0", "25", "50", "75", "100 %"], fontsize=10)
    ax1.set_xticks([0, 50, 100, 150, 200])
    ax1.set_xticklabels(["0", "50", "100", "150", "200 만 샘플"], fontsize=10)
    ax1.grid(axis="y", color=RULE, lw=0.8)
    ax1.set_axisbelow(True)
    ax1.set_title("넘어짐 복구: 학습 중 일어선 비율 (최근 200 회)", fontsize=13, fontweight="bold",
                  color=INK, loc="left", pad=12)

    bare(ax2)
    rows = [("명령 그대로 (원본)", 0.89, "0.89 · 전복 260 회", BEFORE),
            ("고정 제한 (기본)", 1.58, "1.58", BEFORE),
            ("손으로 조정한 제한", 1.99, "1.99", BEFORE),
            ("학습한 조절기", 2.20, "2.20", AFTER)]
    ypos = [3, 2, 1, 0]
    ax2.barh(ypos, [r[1] for r in rows], color=[r[3] for r in rows], height=0.6)
    ax2.set_yticks(ypos)
    ax2.set_yticklabels([r[0] for r in rows], fontsize=11)
    ax2.set_xticks([])
    ax2.set_xlim(0, 3.1)
    ax2.axvline(0, color=RULE, lw=1)
    for y, r in zip(ypos, rows):
        ax2.text(r[1] + 0.05, y, r[2], va="center", fontsize=11.5, color=INK, fontweight="bold")
    ax2.set_title("구동 조절기: 분당 도달한 목표 수 (학습 지형, 16 대 × 6 분)", fontsize=13,
                  fontweight="bold", color=INK, loc="left", pad=12, x=-0.42)
    fig.subplots_adjust(left=0.05, right=0.985, top=0.87, bottom=0.09, wspace=0.42)
    fig.savefig(os.path.join(HERE, "rl_results.png"), facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    before_after()
    rl_results()
