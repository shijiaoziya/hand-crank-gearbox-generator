# -*- coding: utf-8 -*-
"""
生成手摇发电机定子绕组与转子磁铁装配教学高清示意图：
1. docs/images/stator_winding_guide.png  (18 x 12 inch, 200 DPI)
2. docs/images/rotor_magnet_guide.png    (16 x 7 inch, 200 DPI)
"""

import math
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.patches import FancyBboxPatch, Circle, Wedge, Rectangle
from matplotlib.path import Path as MplPath

# 字体与高对比白底设置
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False
plt.rcParams["figure.facecolor"] = "white"
plt.rcParams["axes.facecolor"] = "white"

ROOT = Path(__file__).resolve().parent.parent
OUT_DIR = ROOT / "docs" / "images"
OUT_DIR.mkdir(parents=True, exist_ok=True)

# 统一三相配色（高对比）
PHASE_COLORS = {
    "A": {"fg": "#C0392B", "bg": "#FADBD8", "dark": "#922B21", "name": "A相 (槽1-4-7)"},
    "B": {"fg": "#1F618D", "bg": "#D6EAF8", "dark": "#154360", "name": "B相 (槽2-5-8)"},
    "C": {"fg": "#1E8449", "bg": "#D5F5E3", "dark": "#145A32", "name": "C相 (槽3-6-9)"},
}

SLOT_PHASE = {
    1: "A", 4: "A", 7: "A",
    2: "B", 5: "B", 8: "B",
    3: "C", 6: "C", 9: "C",
}


def _draw_inductor_coil(ax, x0, y0, width=1.1, loops=4, color="#C0392B", lw=2.0):
    """在水平方向 (x0, y0) -> (x0+width, y0) 绘制电感线圈符号。"""
    xs = np.linspace(x0, x0 + width, 240)
    t = (xs - x0) / width * loops * np.pi
    ys = y0 + 0.16 * np.abs(np.sin(t))
    ax.plot(xs, ys, color=color, lw=lw, zorder=4)


def _draw_diode(ax, x, y, up=True, color="#222222", lw=1.8, scale=0.16):
    """绘制竖直方向二极管（默认阴极朝上）。"""
    if up:
        tri = np.array([[x - scale, y - scale], [x + scale, y - scale], [x, y + scale]])
        ax.add_patch(patches.Polygon(tri, closed=True, facecolor="#2C3E50", edgecolor=color, lw=lw, zorder=5))
        ax.plot([x - scale, x + scale], [y + scale, y + scale], color=color, lw=lw + 0.6, zorder=5)
    else:
        tri = np.array([[x - scale, y + scale], [x + scale, y + scale], [x, y - scale]])
        ax.add_patch(patches.Polygon(tri, closed=True, facecolor="#2C3E50", edgecolor=color, lw=lw, zorder=5))
        ax.plot([x - scale, x + scale], [y - scale, y - scale], color=color, lw=lw + 0.6, zorder=5)


def render_stator_winding_guide():
    fig = plt.figure(figsize=(18, 12), dpi=200, facecolor="white")
    fig.suptitle(
        "9 槽 12 极永磁三相定子绕组接线与相位对齐教学图解",
        fontsize=19, fontweight="bold", color="#111111", y=0.975
    )

    # 三个视角分区：顶部留出足够高度给 suptitle 和各子图 title
    ax1 = fig.add_axes([0.02, 0.44, 0.46, 0.455])    # 左上：定子圆周实景接线
    ax2 = fig.add_axes([0.50, 0.44, 0.48, 0.455])    # 右上：Y接原理图 + 矢量图 + 全桥整流
    ax3 = fig.add_axes([0.03, 0.035, 0.94, 0.355])   # 下方通栏：360°线性展开 + 12极对齐

    # =========================================================================
    # 视角 1（左上）：定子圆周实景接线图（俯视对着焊）
    # =========================================================================
    ax1.set_xlim(-7.2, 7.2)
    ax1.set_ylim(-6.3, 6.4)
    ax1.set_aspect("equal")
    ax1.axis("off")
    ax1.set_title("视角 1：定子圆周实景接线图（俯视对着焊 · 间隔 40°）", fontsize=13, fontweight="bold", pad=10, color="#1A252F")

    # 定子铁芯底环
    ax1.add_patch(Circle((0, 0), 4.10, facecolor="#F4F6F7", edgecolor="#7F8C8D", lw=1.6, zorder=1))
    ax1.add_patch(Circle((0, 0), 2.10, facecolor="white", edgecolor="#7F8C8D", lw=1.4, zorder=1))

    # 9 个槽角度：槽 1 在顶部 90°，顺时针每次 -40°
    slot_angles_deg = {k: 90 - (k - 1) * 40 for k in range(1, 10)}
    R_coil = 3.10
    head_pts = {}
    tail_pts = {}

    for k in range(1, 10):
        ang_deg = slot_angles_deg[k]
        ang = math.radians(ang_deg)
        ph = SLOT_PHASE[k]
        c_fg = PHASE_COLORS[ph]["fg"]
        c_bg = PHASE_COLORS[ph]["bg"]
        c_dk = PHASE_COLORS[ph]["dark"]

        cx, cy = R_coil * math.cos(ang), R_coil * math.sin(ang)

        box = FancyBboxPatch(
            (cx - 0.58, cy - 0.40), 1.16, 0.80,
            boxstyle="round,pad=0.05,rounding_size=0.16",
            facecolor=c_bg, edgecolor=c_fg, linewidth=2.1, zorder=4
        )
        ax1.add_patch(box)
        ax1.text(cx, cy + 0.14, f"槽 {k}", fontsize=10.0, fontweight="bold", color=c_dk, ha="center", va="center", zorder=5)
        ax1.text(cx, cy - 0.16, "顺时针200匝", fontsize=6.4, fontweight="bold", color="#222222", ha="center", va="center", zorder=5)

        # 头端（外侧偏逆时针 +12°）、尾端（内侧偏顺时针 -12°）
        ang_head = math.radians(ang_deg + 13)
        ang_tail = math.radians(ang_deg - 13)
        hx, hy = 3.85 * math.cos(ang_head), 3.85 * math.sin(ang_head)
        tx, ty = 2.38 * math.cos(ang_tail), 2.38 * math.sin(ang_tail)
        head_pts[k] = (hx, hy)
        tail_pts[k] = (tx, ty)

        ax1.plot(hx, hy, "o", color="white", markeredgecolor=c_fg, markeredgewidth=2.0, markersize=6.0, zorder=6)
        ax1.plot(tx, ty, "s", color=c_fg, markeredgecolor="#111111", markeredgewidth=0.9, markersize=5.6, zorder=6)

        hx_lbl, hy_lbl = 4.25 * math.cos(ang_head), 4.25 * math.sin(ang_head)
        tx_lbl, ty_lbl = 1.92 * math.cos(ang_tail), 1.92 * math.sin(ang_tail)
        ax1.text(hx_lbl, hy_lbl, f"{k}头", fontsize=7.4, fontweight="bold", color=c_dk, ha="center", va="center",
                 bbox=dict(boxstyle="round,pad=0.06", facecolor="white", edgecolor="none", alpha=0.85), zorder=7)
        ax1.text(tx_lbl, ty_lbl, f"{k}尾", fontsize=7.4, fontweight="bold", color=c_dk, ha="center", va="center",
                 bbox=dict(boxstyle="round,pad=0.06", facecolor="white", edgecolor="none", alpha=0.85), zorder=7)

    # 3 组串联跨接线：沿外圈三条同心轨道走线
    def _draw_jumper(k_from, k_to, r_track, color):
        p_start = tail_pts[k_from]
        p_end = head_pts[k_to]
        a1 = math.degrees(math.atan2(p_start[1], p_start[0]))
        a2 = math.degrees(math.atan2(p_end[1], p_end[0]))
        if a2 > a1:
            a2 -= 360
        angs = np.linspace(math.radians(a1), math.radians(a2), 64)
        xs = r_track * np.cos(angs)
        ys = r_track * np.sin(angs)
        ax1.plot([p_start[0], xs[0]], [p_start[1], ys[0]], color=color, lw=1.9, zorder=3)
        ax1.plot(xs, ys, color=color, lw=2.1, zorder=3)
        ax1.annotate(
            "", xy=p_end, xytext=(xs[-3], ys[-3]),
            arrowprops=dict(arrowstyle="-|>", color=color, lw=1.9, mutation_scale=11),
            zorder=5
        )

    _draw_jumper(1, 4, 4.68, PHASE_COLORS["A"]["fg"])
    _draw_jumper(4, 7, 4.68, PHASE_COLORS["A"]["fg"])
    _draw_jumper(2, 5, 5.02, PHASE_COLORS["B"]["fg"])
    _draw_jumper(5, 8, 5.02, PHASE_COLORS["B"]["fg"])
    _draw_jumper(3, 6, 5.36, PHASE_COLORS["C"]["fg"])
    _draw_jumper(6, 9, 5.36, PHASE_COLORS["C"]["fg"])

    # 3 个输出端引出：1头 = A相输出，2头 = B相输出，3头 = C相输出
    out_specs = [
        (1, "1头 = A相输出", (-3.1, 5.75), PHASE_COLORS["A"]),
        (2, "2头 = B相输出", (4.85, 4.75), PHASE_COLORS["B"]),
        (3, "3头 = C相输出", (5.95, 0.45), PHASE_COLORS["C"]),
    ]
    for k, label, (lx, ly), pal in out_specs:
        hx, hy = head_pts[k]
        ax1.annotate(
            label, xy=(hx, hy), xytext=(lx, ly),
            fontsize=9.0, fontweight="bold", color="white",
            ha="center", va="center",
            bbox=dict(boxstyle="round,pad=0.28", facecolor=pal["fg"], edgecolor=pal["dark"], lw=1.4),
            arrowprops=dict(arrowstyle="<-", color=pal["fg"], lw=2.2),
            zorder=8
        )

    # 7尾 + 8尾 + 9尾 汇入中心星形中性点 N（悬空绝缘！）
    for k in (7, 8, 9):
        tx, ty = tail_pts[k]
        pal = PHASE_COLORS[SLOT_PHASE[k]]
        ax1.plot([tx, 0], [ty, 0], color=pal["fg"], lw=2.2, ls="-", zorder=4)

    ax1.add_patch(Circle((0, 0), 0.36, facecolor="#F39C12", edgecolor="#111111", lw=2.0, zorder=9))
    ax1.text(0, 0, "N", fontsize=11.5, fontweight="bold", color="#111111", ha="center", va="center", zorder=10)

    # 将中性点警示框放在左下角空位，用箭头指向圆心 N，避免遮挡圆心内部走线
    ax1.annotate(
        "中性点 N (7尾+8尾+9尾)\n拧紧焊接 + 热缩管绝缘悬空\n严禁接地！",
        xy=(-0.25, -0.25), xytext=(-5.25, -4.75),
        fontsize=8.2, fontweight="bold", color="#7D3C98", ha="center", va="center",
        bbox=dict(boxstyle="round,pad=0.28", facecolor="#FEF9E7", edgecolor="#D4AC0D", lw=1.5),
        arrowprops=dict(arrowstyle="->", color="#D4AC0D", lw=1.8, connectionstyle="arc3,rad=-0.18"),
        zorder=9
    )

    ax1.text(
        0, -6.05,
        "串联规则：红 A(1尾→4头→4尾→7头)  |  蓝 B(2尾→5头→5尾→8头)  |  绿 C(3尾→6头→6尾→9头)",
        fontsize=8.4, fontweight="bold", color="#222222", ha="center", va="center",
        bbox=dict(boxstyle="round,pad=0.24", facecolor="#F8F9F9", edgecolor="#BDC3C7", lw=1.0)
    )

    # =========================================================================
    # 视角 2（右上）：星形（Y接）原理图 + 120°矢量图 + 1N5822全桥整流简图
    # =========================================================================
    ax2.set_xlim(0, 12.2)
    ax2.set_ylim(0, 8.4)
    ax2.axis("off")
    ax2.set_title("视角 2：星形 (Y接) 原理图 + 120° 矢量图 + 1N5822 全桥整流", fontsize=13, fontweight="bold", pad=10, color="#1A252F")

    # 2A. 左侧：三相 0° / -120° / -240° 矢量图
    vx0, vy0 = 1.65, 5.85
    vr = 1.20
    ax2.add_patch(Circle((vx0, vy0), vr, facecolor="#FAFAFA", edgecolor="#BDC3C7", lw=1.2, ls="--", zorder=1))
    ax2.text(vx0, vy0 + 1.62, "三相电动势矢量图", fontsize=9.8, fontweight="bold", ha="center", color="#1A252F")

    vecs = [
        (0, "E_A (0°)", PHASE_COLORS["A"]["fg"], (0.58, 0.14)),
        (-120, "E_B (-120°)", PHASE_COLORS["B"]["fg"], (-0.15, -0.35)),
        (-240, "E_C (-240°)", PHASE_COLORS["C"]["fg"], (-0.15, 0.35)),
    ]
    for deg, lbl, col, (dx, dy) in vecs:
        rad = math.radians(deg)
        ex, ey = vx0 + vr * math.cos(rad), vy0 + vr * math.sin(rad)
        ax2.annotate(
            "", xy=(ex, ey), xytext=(vx0, vy0),
            arrowprops=dict(arrowstyle="-|>", color=col, lw=2.3, mutation_scale=12),
            zorder=5
        )
        ax2.text(ex + dx, ey + dy, lbl, fontsize=8.4, fontweight="bold", color=col, ha="center", va="center")
    ax2.text(vx0, vy0 - 1.72, "每相差 120° 电角度\n线电压 = √3 × 相电压", fontsize=8.2, color="#333333", ha="center", va="top")

    # 2B. 左下小框：星形绕法说明
    ax2.text(
        1.65, 1.80,
        "绕组与接线规格：\n• 9槽全部顺时针 200匝\n• 每相3槽同相串联\n• 线端 1头/2头/3头 → 整流桥\n• 尾端 7尾+8尾+9尾 → 悬空 N",
        fontsize=8.2, color="#1A252F", ha="center", va="center",
        bbox=dict(boxstyle="round,pad=0.38", facecolor="#EBF5FB", edgecolor="#5DADE2", lw=1.2)
    )

    # 2C. 右侧：Y 接三条支路 + 6 颗 1N5822 全桥 + 1000uF 25V + DC-DC 12V
    nx, ny = 4.05, 4.30
    ax2.plot(nx, ny, "o", color="#F39C12", markeredgecolor="#111111", markeredgewidth=1.8, markersize=10, zorder=8)
    ax2.text(nx - 0.12, ny - 0.45, "N\n(悬空)", fontsize=8.4, fontweight="bold", color="#7D3C98", ha="center", va="top")

    branch_y = {"A": 6.35, "B": 4.30, "C": 2.25}
    branch_labels = {
        "A": "L1 + L4 + L7  (1头出→A)",
        "B": "L2 + L5 + L8  (2头出→B)",
        "C": "L3 + L6 + L9  (3头出→C)",
    }
    bridge_x = {"A": 7.05, "B": 7.85, "C": 8.65}

    for ph in ("A", "B", "C"):
        by = branch_y[ph]
        col = PHASE_COLORS[ph]["fg"]
        bx = bridge_x[ph]
        ax2.plot([nx, 4.55], [ny, by], color=col, lw=2.0, zorder=3)
        _draw_inductor_coil(ax2, 4.55, by, width=1.65, loops=6, color=col, lw=2.1)
        ax2.text(5.38, by + 0.36, branch_labels[ph], fontsize=8.4, fontweight="bold", color=col, ha="center")
        ax2.plot([6.20, bx], [by, by], color=col, lw=2.0, zorder=3)
        ax2.plot(bx, by, "o", color=col, markeredgecolor="#111", markersize=6.5, zorder=7)
        ax2.text(bx - 0.24, by + 0.18, ph, fontsize=9, fontweight="bold", color=col, ha="center")

    # 6 颗 1N5822 肖特基全桥
    y_pos_bus = 7.25
    y_neg_bus = 1.15
    ax2.plot([6.75, 9.85], [y_pos_bus, y_pos_bus], color="#C0392B", lw=2.6, zorder=4)
    ax2.plot([6.75, 9.85], [y_neg_bus, y_neg_bus], color="#1C2833", lw=2.6, zorder=4)
    ax2.text(6.70, y_pos_bus + 0.16, "+DC", fontsize=9.2, fontweight="bold", color="#C0392B", ha="left")
    ax2.text(6.70, y_neg_bus - 0.34, "GND (-)", fontsize=9.2, fontweight="bold", color="#1C2833", ha="left")

    for ph in ("A", "B", "C"):
        bx = bridge_x[ph]
        by = branch_y[ph]
        ax2.plot([bx, bx], [by, y_pos_bus], color="#34495E", lw=1.6, zorder=2)
        dy_top = 6.82 if ph == "A" else (5.80 if ph == "B" else 5.15)
        _draw_diode(ax2, bx, dy_top, up=True, scale=0.16)
        ax2.plot([bx, bx], [y_neg_bus, by], color="#34495E", lw=1.6, zorder=2)
        dy_bot = 1.62 if ph == "C" else (2.72 if ph == "B" else 3.40)
        _draw_diode(ax2, bx, dy_bot, up=True, scale=0.16)

    ax2.text(7.85, 7.85, "6× 1N5822 肖特基全桥整流", fontsize=9.2, fontweight="bold", color="#1A252F", ha="center")

    # 1000uF 25V 滤波电容
    cx_cap = 9.55
    ax2.plot([cx_cap, cx_cap], [y_pos_bus, 4.45], color="#34495E", lw=1.8)
    ax2.plot([cx_cap, cx_cap], [4.05, y_neg_bus], color="#34495E", lw=1.8)
    ax2.plot([cx_cap - 0.30, cx_cap + 0.30], [4.45, 4.45], color="#111", lw=3.0)
    ax2.plot([cx_cap - 0.30, cx_cap + 0.30], [4.05, 4.05], color="#111", lw=3.0)
    ax2.text(cx_cap + 0.14, 4.62, "+", fontsize=10, fontweight="bold", color="#C0392B")
    ax2.text(cx_cap - 0.08, 3.25, "1000µF\n25V\n滤波", fontsize=8.0, fontweight="bold", color="#1A252F", ha="center", va="center",
             bbox=dict(boxstyle="round,pad=0.18", facecolor="#FDFEFE", edgecolor="#AAB7B8"))

    # DC-DC 12V 模块方框
    ax2.plot([9.85, 10.35], [y_pos_bus, 5.20], color="#C0392B", lw=2.2)
    ax2.plot([9.85, 10.35], [y_neg_bus, 3.30], color="#1C2833", lw=2.2)
    dcdc_box = FancyBboxPatch(
        (10.35, 2.85), 1.65, 2.80,
        boxstyle="round,pad=0.08,rounding_size=0.18",
        facecolor="#EAFAF1", edgecolor="#1E8449", lw=2.2, zorder=5
    )
    ax2.add_patch(dcdc_box)
    ax2.text(11.175, 4.25, "DC-DC\n12V\n稳压输出\n(+ / -)", fontsize=10, fontweight="bold", color="#145A32", ha="center", va="center", zorder=6)

    # =========================================================================
    # 视角 3（下方通栏）：360° 线性展开 + 12 极磁铁对齐原理图
    # =========================================================================
    ax3.set_xlim(-24, 386)
    ax3.set_ylim(-0.40, 4.95)
    ax3.axis("off")
    ax3.set_title("视角 3：360° 线性展开与 12 极磁铁相位对齐原理图（揭秘为什么 1-4-7 / 2-5-8 / 3-6-9 串联同相叠加！）",
                  fontsize=13, fontweight="bold", pad=6, color="#1A252F")

    # 机械角度刻度尺
    ax3.plot([0, 360], [1.45, 1.45], color="#7F8C8D", lw=1.2, ls=":")
    for deg in range(0, 361, 40):
        ax3.plot([deg, deg], [1.38, 1.52], color="#34495E", lw=1.2)
        ax3.text(deg, 1.32, f"{deg}°", fontsize=8.5, fontweight="bold", color="#2C3E50", ha="center", va="top")

    # 竖向对齐虚线：槽 1 (0°), 槽 4 (120°), 槽 7 (240°) 对准第 1, 5, 9 块 N 极
    for deg_align, m_idx, s_idx in [(0, 1, 1), (120, 5, 4), (240, 9, 7)]:
        ax3.plot([deg_align, deg_align], [0.28, 2.75], color="#E74C3C", lw=2.2, ls="--", zorder=2)
        ax3.text(
            deg_align, 1.66, f"同相正对 N极#{m_idx}",
            fontsize=8.2, fontweight="bold", color="#922B21", ha="center", va="center",
            bbox=dict(boxstyle="round,pad=0.18", facecolor="#FDEDEC", edgecolor="#E74C3C", lw=1.1),
            zorder=7
        )

    # 上排：定子 槽1 ~ 槽9 (使用 Rectangle 避免高纵横比下 rounding_size 过冲)
    lin_head = {}
    lin_tail = {}
    for k in range(1, 10):
        x = (k - 1) * 40
        ph = SLOT_PHASE[k]
        fg = PHASE_COLORS[ph]["fg"]
        bg = PHASE_COLORS[ph]["bg"]
        dk = PHASE_COLORS[ph]["dark"]

        rect = Rectangle(
            (x - 13, 1.95), 26, 0.78,
            facecolor=bg, edgecolor=fg, lw=2.0, zorder=4
        )
        ax3.add_patch(rect)
        ax3.text(x, 2.34, f"槽{k}", fontsize=10, fontweight="bold", color=dk, ha="center", va="center", zorder=5)
        ax3.text(x, 2.09, "顺时针200匝", fontsize=7.0, color="#222222", ha="center", va="center", zorder=5)

        hx, tx = x - 8.5, x + 8.5
        lin_head[k] = (hx, 2.73)
        lin_tail[k] = (tx, 2.73)
        ax3.plot(hx, 2.73, "o", color="white", markeredgecolor=fg, markeredgewidth=1.8, markersize=5.5, zorder=6)
        ax3.plot(tx, 2.73, "s", color=fg, markeredgecolor="#111111", markeredgewidth=0.8, markersize=5.2, zorder=6)
        # 头/尾标签放在槽框内部顶角，彻底避开上方跨接弧线箭头
        ax3.text(hx, 2.57, "头", fontsize=7.4, fontweight="bold", color=dk, ha="center", va="center", zorder=7)
        ax3.text(tx, 2.57, "尾", fontsize=7.4, fontweight="bold", color=dk, ha="center", va="center", zorder=7)

    # 上方串联弧线与中性点汇入
    def _lin_arch(x1, x2, y_base, height, color, label=None):
        xm = (x1 + x2) / 2.0
        verts = [(x1, y_base), (x1, y_base + height), (x2, y_base + height), (x2, y_base)]
        codes = [MplPath.MOVETO, MplPath.CURVE4, MplPath.CURVE4, MplPath.CURVE4]
        path = MplPath(verts, codes)
        patch = patches.PathPatch(path, facecolor="none", edgecolor=color, lw=2.0, zorder=3)
        ax3.add_patch(patch)
        ax3.annotate("", xy=(x2, y_base + 0.02), xytext=(x2 - 1.8, y_base + 0.28),
                     arrowprops=dict(arrowstyle="-|>", color=color, lw=1.8, mutation_scale=10), zorder=5)
        if label:
            ax3.text(xm, y_base + height * 0.78, label, fontsize=7.8, fontweight="bold", color=color,
                     ha="center", va="bottom",
                     bbox=dict(boxstyle="round,pad=0.12", facecolor="white", edgecolor="none", alpha=0.90), zorder=6)

    _lin_arch(lin_tail[1][0], lin_head[4][0], 2.73, 1.50, PHASE_COLORS["A"]["fg"], "1尾→4头 (A相)")
    _lin_arch(lin_tail[4][0], lin_head[7][0], 2.73, 1.50, PHASE_COLORS["A"]["fg"], "4尾→7头 (A相)")
    _lin_arch(lin_tail[2][0], lin_head[5][0], 2.73, 1.05, PHASE_COLORS["B"]["fg"], "2尾→5头 (B相)")
    _lin_arch(lin_tail[5][0], lin_head[8][0], 2.73, 1.05, PHASE_COLORS["B"]["fg"], "5尾→8头 (B相)")
    _lin_arch(lin_tail[3][0], lin_head[6][0], 2.73, 0.62, PHASE_COLORS["C"]["fg"], "3尾→6头 (C相)")
    _lin_arch(lin_tail[6][0], lin_head[9][0], 2.73, 0.62, PHASE_COLORS["C"]["fg"], "6尾→9头 (C相)")

    # 1头/2头/3头 输出引出
    for k, ph, dy_out in [(1, "A", 4.55), (2, "B", 4.05), (3, "C", 3.55)]:
        hx, hy = lin_head[k]
        col = PHASE_COLORS[ph]["fg"]
        ax3.plot([hx, hx, -16], [hy, dy_out, dy_out], color=col, lw=1.9, zorder=4)
        ax3.text(-16, dy_out, f"{ph}相输出", fontsize=8.2, fontweight="bold", color="white", ha="center", va="center",
                 bbox=dict(boxstyle="round,pad=0.2", facecolor=col, edgecolor=PHASE_COLORS[ph]["dark"]), zorder=7)

    # 7尾/8尾/9尾 汇入右侧中性点 N
    nx3, ny3 = 368, 3.65
    for k, ph, y_h in [(7, "A", 4.25), (8, "B", 3.65), (9, "C", 3.10)]:
        tx, ty = lin_tail[k]
        col = PHASE_COLORS[ph]["fg"]
        ax3.plot([tx, tx, nx3], [ty, y_h, ny3], color=col, lw=1.9, zorder=4)
    ax3.plot(nx3, ny3, "o", color="#F39C12", markeredgecolor="#111111", markeredgewidth=1.8, markersize=11, zorder=8)
    ax3.text(nx3, ny3, "N", fontsize=10, fontweight="bold", color="#111111", ha="center", va="center", zorder=9)
    ax3.text(nx3, ny3 - 0.65, "7尾+8尾+9尾\n悬空绝缘", fontsize=8.0, fontweight="bold", color="#7D3C98", ha="center", va="top")

    # 下排：12 块转子磁铁展开（使用 Rectangle）
    for m in range(1, 13):
        mx = (m - 1) * 30
        is_n = (m % 2 == 1)
        m_fg = "#C0392B" if is_n else "#1F618D"
        m_bg = "#FADBD8" if is_n else "#D6EAF8"
        m_pol = "N" if is_n else "S"

        m_rect = Rectangle(
            (mx - 11.5, 0.35), 23, 0.68,
            facecolor=m_bg, edgecolor=m_fg, lw=1.8, zorder=4
        )
        ax3.add_patch(m_rect)
        ax3.text(mx, 0.77, f"{m_pol}极", fontsize=9.5, fontweight="bold", color=m_fg, ha="center", va="center", zorder=5)
        ax3.text(mx, 0.50, f"#{m} ({mx}°)", fontsize=7.2, color="#222222", ha="center", va="center", zorder=5)

    # 下方原理总结条
    ax3.text(
        180, -0.15,
        "相位对齐结论：转子极距 = 30°，定子槽距 = 40°。槽 1 (0°)、槽 4 (120°)、槽 7 (240°) 相隔 4 个极距 (120° 机械角 = 2 个完整电周期)，恰好同时正对 N 极中心 → 同相叠加不抵消！",
        fontsize=9.2, fontweight="bold", color="#145A32", ha="center", va="center",
        bbox=dict(boxstyle="round,pad=0.28", facecolor="#EAFAF1", edgecolor="#27AE60", lw=1.4)
    )

    out_path = OUT_DIR / "stator_winding_guide.png"
    fig.savefig(out_path, dpi=200, facecolor="white")
    plt.close(fig)
    print(f"Saved: {out_path}")


def render_rotor_magnet_guide():
    fig = plt.figure(figsize=(16, 7), dpi=200, facecolor="white")
    fig.suptitle(
        "12 极永磁转子辨极、标记、装入与复检操作指南",
        fontsize=18, fontweight="bold", color="#111111", y=0.965
    )

    axL = fig.add_axes([0.025, 0.04, 0.46, 0.80])
    axR = fig.add_axes([0.505, 0.04, 0.47, 0.80])

    # =========================================================================
    # 左图：母铁基准“吸斥辨极与标记法”
    # =========================================================================
    axL.set_xlim(0, 10)
    axL.set_ylim(0, 9.2)
    axL.axis("off")
    axL.set_title("左图：母铁基准“吸斥辨极与标记法”", fontsize=13.0, fontweight="bold", pad=8, color="#1A252F")

    axL.text(0.3, 8.65, "① 选定 1 块“基准母铁”，外侧面用记号笔标 N", fontsize=10.5, fontweight="bold", color="#1A252F")
    axL.add_patch(FancyBboxPatch((0.6, 7.35), 1.0, 0.90, boxstyle="round,pad=0.02", facecolor="#D6EAF8", edgecolor="#1F618D", lw=1.8))
    axL.add_patch(FancyBboxPatch((1.6, 7.35), 1.0, 0.90, boxstyle="round,pad=0.02", facecolor="#FADBD8", edgecolor="#C0392B", lw=1.8))
    axL.text(1.1, 7.80, "S\n(内)", fontsize=9.5, fontweight="bold", color="#154360", ha="center", va="center")
    axL.text(2.1, 7.80, "N\n(外)", fontsize=9.5, fontweight="bold", color="#922B21", ha="center", va="center")
    axL.text(3.0, 7.80, "← 基准母铁\n   作为唯一标准，\n   严禁混淆！", fontsize=9.0, color="#333333", va="center")

    axL.text(0.3, 6.65, "② 其余 11 块逐一贴合母铁 N 面：相吸面标 S，背侧标 N", fontsize=10.5, fontweight="bold", color="#1A252F")
    axL.add_patch(FancyBboxPatch((0.6, 5.25), 0.85, 0.95, boxstyle="round,pad=0.02", facecolor="#D6EAF8", edgecolor="#1F618D", lw=1.6))
    axL.add_patch(FancyBboxPatch((1.45, 5.25), 0.85, 0.95, boxstyle="round,pad=0.02", facecolor="#FADBD8", edgecolor="#C0392B", lw=1.6))
    axL.text(1.02, 5.72, "S", fontsize=10, fontweight="bold", color="#154360", ha="center", va="center")
    axL.text(1.88, 5.72, "N", fontsize=10, fontweight="bold", color="#922B21", ha="center", va="center")
    axL.text(1.45, 4.95, "基准母铁", fontsize=8.5, fontweight="bold", color="#555555", ha="center")

    axL.annotate("", xy=(2.42, 5.72), xytext=(3.10, 5.72),
                 arrowprops=dict(arrowstyle="<->", color="#D35400", lw=2.4, mutation_scale=13))
    axL.text(2.76, 6.08, "相吸贴合", fontsize=8.5, fontweight="bold", color="#D35400", ha="center")

    axL.add_patch(FancyBboxPatch((3.20, 5.25), 0.95, 0.95, boxstyle="round,pad=0.02", facecolor="#D6EAF8", edgecolor="#1F618D", lw=1.8))
    axL.add_patch(FancyBboxPatch((4.15, 5.25), 0.95, 0.95, boxstyle="round,pad=0.02", facecolor="#FADBD8", edgecolor="#C0392B", lw=1.8))
    axL.text(3.67, 5.72, "S\n(朝内)", fontsize=9.2, fontweight="bold", color="#154360", ha="center", va="center")
    axL.text(4.62, 5.72, "N\n(朝外)", fontsize=9.2, fontweight="bold", color="#922B21", ha="center", va="center")
    axL.text(4.15, 4.95, "待测磁铁", fontsize=8.5, fontweight="bold", color="#555555", ha="center")

    axL.text(
        5.55, 5.72,
        "记号笔标记：\n• 相吸面标 S\n• 背侧面标 N\n(翻面即得外标 S 组)",
        fontsize=8.8, color="#1A252F", va="center",
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#F8F9F9", edgecolor="#BDC3C7")
    )

    axL.text(0.3, 4.25, "③ 桌面分列摆放：共 6 块外标 N + 6 块外标 S（间距 ≥ 5 cm）", fontsize=10.5, fontweight="bold", color="#1A252F")

    axL.text(0.35, 3.55, "N 朝外组\n(6块·含母铁)", fontsize=8.8, fontweight="bold", color="#922B21", va="center")
    for i in range(6):
        bx = 2.0 + i * 1.25
        axL.add_patch(FancyBboxPatch((bx, 3.22), 0.72, 0.68, boxstyle="round,pad=0.02", facecolor="#FADBD8", edgecolor="#C0392B", lw=1.8))
        axL.text(bx + 0.36, 3.56, "N", fontsize=11, fontweight="bold", color="#922B21", ha="center", va="center")
        if i < 5:
            axL.annotate("", xy=(bx + 1.23, 3.56), xytext=(bx + 0.74, 3.56),
                         arrowprops=dict(arrowstyle="<->", color="#555555", lw=1.1, mutation_scale=8))

    axL.text(0.35, 2.05, "S 朝外组\n(6块)", fontsize=8.8, fontweight="bold", color="#154360", va="center")
    for i in range(6):
        bx = 2.0 + i * 1.25
        axL.add_patch(FancyBboxPatch((bx, 1.72), 0.72, 0.68, boxstyle="round,pad=0.02", facecolor="#D6EAF8", edgecolor="#1F618D", lw=1.8))
        axL.text(bx + 0.36, 2.06, "S", fontsize=11, fontweight="bold", color="#154360", ha="center", va="center")
        if i < 5:
            axL.annotate("", xy=(bx + 1.23, 2.06), xytext=(bx + 0.74, 2.06),
                         arrowprops=dict(arrowstyle="<->", color="#555555", lw=1.1, mutation_scale=8))

    axL.annotate("", xy=(2.36, 2.45), xytext=(2.36, 3.18),
                 arrowprops=dict(arrowstyle="<->", color="#D35400", lw=1.8, mutation_scale=11))
    axL.text(3.85, 2.81, "横向与纵向间距均 ≥ 5 cm（防止强磁互吸飞撞碎裂）",
             fontsize=8.8, fontweight="bold", color="#D35400", va="center")

    axL.text(
        5.0, 0.65,
        "【安全警告】防夹手 & 防碎裂：强力钕铁硼磁铁严禁自由飞吸撞击！\n单块取放时手指捏紧磁铁两侧，远离铁质工具与其他磁铁。",
        fontsize=9.2, fontweight="bold", color="#7B241C", ha="center", va="center",
        bbox=dict(boxstyle="round,pad=0.4", facecolor="#FEF9E7", edgecolor="#E74C3C", lw=2.0)
    )

    # =========================================================================
    # 右图：12 极转子 N-S-N-S 圆周装入顺序 + 绕圈复检 + 外圈缠胶带
    # =========================================================================
    axR.set_xlim(-6.2, 6.4)
    axR.set_ylim(-5.6, 5.7)
    axR.set_aspect("equal")
    axR.axis("off")
    axR.set_title("右图：12 极转子 N-S-N-S 装入顺序 + 12 次“吸-斥”复检 + 缠胶带", fontsize=13.0, fontweight="bold", pad=8, color="#1A252F")

    R_stator_in = 4.25
    R_tape_out = 3.65
    R_mag_out = 3.45
    R_mag_in = 2.45
    R_back_in = 1.65

    axR.add_patch(Circle((0, 0), R_stator_in, facecolor="none", edgecolor="#7F8C8D", lw=1.6, ls="--", zorder=1))
    axR.add_patch(Wedge((0, 0), R_tape_out, 0, 360, width=R_tape_out - R_mag_out,
                        facecolor="#F9E79F", edgecolor="#D4AC0D", lw=1.4, ls="-", alpha=0.85, zorder=2))
    axR.add_patch(Wedge((0, 0), R_mag_in, 0, 360, width=R_mag_in - R_back_in,
                        facecolor="#D5D8DC", edgecolor="#566573", lw=1.8, zorder=2))
    axR.add_patch(Circle((0, 0), R_back_in, facecolor="white", edgecolor="#566573", lw=1.5, zorder=2))
    axR.text(0, 0, "M2 导磁背铁\n45 钢 (Ø56)\n+ 转子轴孔", fontsize=8.8, fontweight="bold", color="#2C3E50", ha="center", va="center", zorder=5)

    for idx in range(1, 13):
        ang_c = 90 - (idx - 1) * 30
        is_n = (idx % 2 == 1)
        m_fg = "#C0392B" if is_n else "#1F618D"
        m_bg = "#FADBD8" if is_n else "#D6EAF8"
        m_pol = "N" if is_n else "S"

        w_mag = Wedge((0, 0), R_mag_out, ang_c - 10.5, ang_c + 10.5, width=R_mag_out - R_mag_in,
                      facecolor=m_bg, edgecolor=m_fg, lw=1.8, zorder=4)
        axR.add_patch(w_mag)

        rad = math.radians(ang_c)
        tx, ty = 2.95 * math.cos(rad), 2.95 * math.sin(rad)
        axR.text(tx, ty, f"{idx}\n{m_pol}", fontsize=8.4, fontweight="bold", color=m_fg, ha="center", va="center", zorder=6)

        ang_rib = ang_c - 15
        w_rib = Wedge((0, 0), R_mag_out + 0.04, ang_rib - 3.8, ang_rib + 3.8, width=(R_mag_out + 0.04) - R_mag_in,
                      facecolor="#5D6D7E", edgecolor="#2C3E50", lw=1.0, zorder=5)
        axR.add_patch(w_rib)

    axR.annotate(
        "外圈紧缠 1 圈电工/透明胶带\n(厚 ~0.15 mm，防离心甩脱)",
        xy=(3.55 * math.cos(math.radians(-45)), 3.55 * math.sin(math.radians(-45))),
        xytext=(3.75, -4.35),
        fontsize=8.5, fontweight="bold", color="#7D6608", ha="center",
        bbox=dict(boxstyle="round,pad=0.25", facecolor="#FEF9E7", edgecolor="#D4AC0D", lw=1.2),
        arrowprops=dict(arrowstyle="->", color="#B7950B", lw=1.8),
        zorder=8
    )

    axR.annotate(
        "剩余单边气隙 ~1.55 mm\n(定子内圆虚线，不扫膛)",
        xy=(3.95 * math.cos(math.radians(-135)), 3.95 * math.sin(math.radians(-135))),
        xytext=(-3.85, -4.35),
        fontsize=8.5, fontweight="bold", color="#2C3E50", ha="center",
        bbox=dict(boxstyle="round,pad=0.25", facecolor="#F4F6F7", edgecolor="#7F8C8D", lw=1.2),
        arrowprops=dict(arrowstyle="->", color="#566573", lw=1.8),
        zorder=8
    )

    axR.annotate(
        "P14 保持架 12 条粗隔筋\n(外窗开口，防磁铁周向窜位)",
        xy=(3.15 * math.cos(math.radians(165)), 3.15 * math.sin(math.radians(165))),
        xytext=(-4.15, 3.85),
        fontsize=8.5, fontweight="bold", color="#2C3E50", ha="center",
        bbox=dict(boxstyle="round,pad=0.25", facecolor="#EAEDED", edgecolor="#5D6D7E", lw=1.2),
        arrowprops=dict(arrowstyle="->", color="#34495E", lw=1.8),
        zorder=8
    )

    # 绕圈 12 次“吸-斥”复检示意
    arc_r = 4.78
    angs_chk = np.linspace(math.radians(68), math.radians(10), 40)
    axR.plot(arc_r * np.cos(angs_chk), arc_r * np.sin(angs_chk), color="#8E44AD", lw=2.2, ls="--", zorder=6)
    axR.annotate(
        "", xy=(arc_r * math.cos(math.radians(8)), arc_r * math.sin(math.radians(8))),
        xytext=(arc_r * math.cos(math.radians(16)), arc_r * math.sin(math.radians(16))),
        arrowprops=dict(arrowstyle="-|>", color="#8E44AD", lw=2.2, mutation_scale=13), zorder=7
    )

    rx, ry = (arc_r + 0.35) * math.cos(math.radians(38)), (arc_r + 0.35) * math.sin(math.radians(38))
    axR.add_patch(FancyBboxPatch((rx - 0.65, ry - 0.25), 1.30, 0.50, boxstyle="round,pad=0.04",
                                 facecolor="#FADBD8", edgecolor="#8E44AD", lw=2.0, zorder=8))
    axR.text(rx, ry, "参考磁铁(N)", fontsize=8.0, fontweight="bold", color="#6C3483", ha="center", va="center", zorder=9)

    for idx_chk, txt_chk, col_chk in [(1, "1:斥", "#C0392B"), (2, "2:吸", "#1F618D"), (3, "3:斥", "#C0392B")]:
        a_chk = math.radians(90 - (idx_chk - 1) * 30)
        axR.text(4.02 * math.cos(a_chk), 4.02 * math.sin(a_chk), txt_chk,
                 fontsize=8.2, fontweight="bold", color=col_chk, ha="center", va="center",
                 bbox=dict(boxstyle="round,pad=0.12", facecolor="white", edgecolor=col_chk, lw=1.0), zorder=8)

    axR.text(
        4.45, 4.90,
        "绕圈复检步骤：\n用参考磁铁 N 极绕转子 1 圈，\n必须严格出现 12 次\n“斥-吸-斥-吸”交替！",
        fontsize=8.4, fontweight="bold", color="#6C3483", ha="center", va="center",
        bbox=dict(boxstyle="round,pad=0.28", facecolor="#F5EEF8", edgecolor="#8E44AD", lw=1.4),
        zorder=8
    )

    out_path = OUT_DIR / "rotor_magnet_guide.png"
    fig.savefig(out_path, dpi=200, facecolor="white")
    plt.close(fig)
    print(f"Saved: {out_path}")


if __name__ == "__main__":
    render_stator_winding_guide()
    render_rotor_magnet_guide()
