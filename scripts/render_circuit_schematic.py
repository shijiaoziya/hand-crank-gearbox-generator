# -*- coding: utf-8 -*-
"""
使用 schemdraw (Matplotlib 后端, 300 DPI) 绘制手摇发电机完整电气原理图：
输出：docs/images/circuit_schematic.png
包含：
1. 12极9槽三相星形(Y接)绕组（悬浮中性点 N + A/B/C 三相串联电感）
2. 6颗 1N5822 肖特基二极管三相全桥整流（D1~D6）
3. 极性滤波电容 C1 (1000µF / 25V)
4. DC-DC 自动升降压稳压模块 (5-32V -> 12.0V)
5. DSN-VC288 0.28寸双显电压电流表（5线彩色精确接线）+ 负载 (12V 5W LED / 双口 USB)
"""

from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import schemdraw
import schemdraw.elements as elm

# 字体与高对比白底设置
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False
plt.rcParams["figure.facecolor"] = "white"
plt.rcParams["axes.facecolor"] = "white"

ROOT = Path(__file__).resolve().parent.parent
OUT_DIR = ROOT / "docs" / "images"
OUT_DIR.mkdir(parents=True, exist_ok=True)


def render_circuit_schematic():
    schemdraw.theme("default")
    d = schemdraw.Drawing(unit=3.0, fontsize=10.5, font="Microsoft YaHei", lw=1.8)

    # =========================================================================
    # 关键坐标规划（单位：schemdraw 坐标）
    # =========================================================================
    x_N = 0.0
    x_ind_start = 2.2
    x_ind_end = 5.8

    # 三相桥臂 x 坐标（留足间距放置 D1~D6 标签）
    x_leg_A = 9.0
    x_leg_B = 12.2
    x_leg_C = 15.4

    # Y 坐标：上/下直流母线与 A/B/C 三相支路
    y_pos = 6.0      # DC+ 总线
    y_neg = -6.0     # DC- 总线
    y_A = 2.2
    y_B = 0.0
    y_C = -2.2

    # 桥臂二极管高度范围（上下对称，中点区段 [ -2.7, 2.7 ] 避开三相线）
    y_top_diode_bot = 2.8
    y_top_diode_top = 6.0
    y_bot_diode_bot = -6.0
    y_bot_diode_top = -2.8

    # 颜色定义
    COL_A = "#C0392B"    # 红 A 相
    COL_B = "#1F618D"    # 蓝 B 相
    COL_C = "#1E8449"    # 绿 C 相
    COL_POS = "#C0392B"  # DC+
    COL_NEG = "#1C2833"  # DC-
    COL_N = "#7D3C98"    # 中性点 N

    # =========================================================================
    # 1. 左侧：12极9槽三相星形（Y接）绕组
    # =========================================================================
    d += elm.Line().at((x_N, 0.0)).to((x_ind_start, y_A)).color(COL_A)
    d += elm.Line().at((x_N, 0.0)).to((x_ind_start, y_B)).color(COL_B)
    d += elm.Line().at((x_N, 0.0)).to((x_ind_start, y_C)).color(COL_C)

    # 中性点 N 节点与左侧悬空警示标签（放在左侧空白区，不遮挡斜线）
    d += elm.Dot(radius=0.15).at((x_N, 0.0)).color("#F39C12")
    d += elm.Label().at((x_N - 0.35, 0.0)).label(
        "中性点 N\n(7尾+8尾+9尾\n绝缘悬空，不接地！)",
        loc="left", halign="right", valign="center",
        fontsize=9.5, color=COL_N
    )

    # A / B / C 三相电感 (Inductor2)
    d += (
        elm.Inductor2(loops=4).at((x_ind_start, y_A)).to((x_ind_end, y_A))
        .color(COL_A)
        .label("A相：槽1+槽4+槽7 串联\n200匝×3 / 4.5Ω", loc="top", ofst=0.22, fontsize=9.2, color=COL_A)
    )
    d += (
        elm.Inductor2(loops=4).at((x_ind_start, y_B)).to((x_ind_end, y_B))
        .color(COL_B)
        .label("B相：槽2+槽5+槽8 串联\n200匝×3 / 4.5Ω", loc="top", ofst=0.22, fontsize=9.2, color=COL_B)
    )
    d += (
        elm.Inductor2(loops=4).at((x_ind_start, y_C)).to((x_ind_end, y_C))
        .color(COL_C)
        .label("C相：槽3+槽6+槽9 串联\n200匝×3 / 4.5Ω", loc="top", ofst=0.22, fontsize=9.2, color=COL_C)
    )

    # 引出端标签：1头/2头/3头
    d += elm.Label().at((x_ind_end + 1.0, y_A + 0.28)).label("1头 (A相)", fontsize=9.2, color=COL_A)
    d += elm.Label().at((x_ind_end + 1.0, y_B + 0.28)).label("2头 (B相)", fontsize=9.2, color=COL_B)
    d += elm.Label().at((x_ind_end + 1.0, y_C + 0.28)).label("3头 (C相)", fontsize=9.2, color=COL_C)

    # =========================================================================
    # 2. 中左：6颗 1N5822 三相全桥整流
    # =========================================================================
    x_cap = 18.6

    d += elm.Line().at((x_leg_A, y_pos)).to((x_cap, y_pos)).color(COL_POS).linewidth(2.4)
    d += elm.Line().at((x_leg_A, y_neg)).to((x_cap, y_neg)).color(COL_NEG).linewidth(2.4)
    d += elm.Label().at(((x_leg_A + x_cap) / 2.0, y_pos + 0.35)).label("DC+ 整流正母线", fontsize=10, color=COL_POS)
    d += elm.Label().at(((x_leg_A + x_cap) / 2.0, y_neg - 0.45)).label("DC- 整流负母线", fontsize=10, color=COL_NEG)

    legs = [
        ("A", x_leg_A, y_A, COL_A, "D1\n1N5822", "D2\n1N5822"),
        ("B", x_leg_B, y_B, COL_B, "D3\n1N5822", "D4\n1N5822"),
        ("C", x_leg_C, y_C, COL_C, "D5\n1N5822", "D6\n1N5822"),
    ]
    for ph, lx, ly, col, lbl_top, lbl_bot in legs:
        # 垂直桥臂中点连线
        d += elm.Line().at((lx, y_bot_diode_top)).to((lx, y_top_diode_bot)).color("#34495E")
        # 上桥臂肖特基二极管：阳极在下，阴极朝上接 DC+（loc="bottom" 在竖直向上元件的右侧）
        d += (
            elm.Schottky().at((lx, y_top_diode_bot)).to((lx, y_top_diode_top))
            .color("#1B2631")
            .label(lbl_top, loc="bottom", ofst=0.25, fontsize=8.8, color="#1B2631")
        )
        # 下桥臂肖特基二极管：阳极朝下接 DC-，阴极朝上接桥臂中点
        d += (
            elm.Schottky().at((lx, y_bot_diode_bot)).to((lx, y_bot_diode_top))
            .color("#1B2631")
            .label(lbl_bot, loc="bottom", ofst=0.25, fontsize=8.8, color="#1B2631")
        )
        if ph == "B":
            d += elm.Dot().at((lx, y_pos)).color(COL_POS)
            d += elm.Dot().at((lx, y_neg)).color(COL_NEG)

    # A/B/C 三相线接至各自桥臂中点（仅目标桥臂放 Dot，非连接交叉无 Dot）
    d += elm.Line().at((x_ind_end, y_A)).to((x_leg_A, y_A)).color(COL_A)
    d += elm.Dot(radius=0.12).at((x_leg_A, y_A)).color(COL_A)

    d += elm.Line().at((x_ind_end, y_B)).to((x_leg_B, y_B)).color(COL_B)
    d += elm.Dot(radius=0.12).at((x_leg_B, y_B)).color(COL_B)

    d += elm.Line().at((x_ind_end, y_C)).to((x_leg_C, y_C)).color(COL_C)
    d += elm.Dot(radius=0.12).at((x_leg_C, y_C)).color(COL_C)

    # =========================================================================
    # 3. 中间：极性滤波电容 C1 (1000µF / 25V)
    # =========================================================================
    d += elm.Dot().at((x_cap, y_pos)).color(COL_POS)
    d += elm.Dot().at((x_cap, y_neg)).color(COL_NEG)
    d += (
        elm.Capacitor2(polar=True).at((x_cap, y_pos)).to((x_cap, y_neg))
        .color("#2C3E50")
        .label("C1\n1000µF\n25V", loc="bottom", ofst=0.28, fontsize=9.5, color="#1A252F")
    )

    # =========================================================================
    # 4. 中右：DC-DC 自动升降压稳压模块 (5-32V -> 12.0V)
    # =========================================================================
    dcdc_pins = [
        elm.IcPin(name="IN+", side="L", pos=0.75, anchorname="IN_POS"),
        elm.IcPin(name="IN-", side="L", pos=0.25, anchorname="IN_NEG"),
        elm.IcPin(name="OUT+\n(+12.0V)", side="R", pos=0.75, anchorname="OUT_POS"),
        elm.IcPin(name="OUT-\n(GND)", side="R", pos=0.25, anchorname="OUT_NEG"),
    ]
    dcdc = (
        elm.Ic(pins=dcdc_pins, size=(7.2, 5.2), fill="#EAFAF1")
        .at((24.8, 0.0)).theta(0).anchor("center")
        .color("#1E8449")
        .label("DC-DC\n自动升降压\n稳压模块\n5–32V → 12.0V", loc="center", fontsize=9.2, color="#145A32")
    )
    d += dcdc

    # 连接滤波电容后母线到 DC-DC 输入端
    d += elm.Line().at((x_cap, y_pos)).to((dcdc.IN_POS[0], y_pos)).color(COL_POS).linewidth(2.2)
    d += elm.Line().at((dcdc.IN_POS[0], y_pos)).to(dcdc.IN_POS).color(COL_POS).linewidth(2.2)

    d += elm.Line().at((x_cap, y_neg)).to((dcdc.IN_NEG[0], y_neg)).color(COL_NEG).linewidth(2.2)
    d += elm.Line().at((dcdc.IN_NEG[0], y_neg)).to(dcdc.IN_NEG).color(COL_NEG).linewidth(2.2)

    # =========================================================================
    # 5. 右侧：DSN-VC288 双显电压电流表（5线彩色精确接线）+ 负载
    # =========================================================================
    y_out_pos = 5.2
    y_out_neg = -5.2
    x_meter_cx = 34.8
    x_load_cx = 44.0

    # 5A. +12.0V 稳压输出主线（DC-DC OUT+ -> 负载正极）
    d += elm.Line().at(dcdc.OUT_POS).to((dcdc.OUT_POS[0] + 0.8, dcdc.OUT_POS[1])).color(COL_POS).linewidth(2.4)
    d += elm.Line().at((dcdc.OUT_POS[0] + 0.8, dcdc.OUT_POS[1])).to((dcdc.OUT_POS[0] + 0.8, y_out_pos)).color(COL_POS).linewidth(2.4)
    d += elm.Line().at((dcdc.OUT_POS[0] + 0.8, y_out_pos)).to((x_load_cx, y_out_pos)).color(COL_POS).linewidth(2.4)
    d += elm.Label().at((35.2, y_out_pos + 0.35)).label("+12.0V 稳压输出总线 (OUT+)", fontsize=10, color=COL_POS)

    # 5B. DSN-VC288 表头模块 (elm.Ic)
    meter_pins = [
        elm.IcPin(name="VCC+", side="L", pos=0.80, anchorname="VCC"),
        elm.IcPin(name="VIN+", side="L", pos=0.50, anchorname="VIN"),
        elm.IcPin(name="GND-", side="L", pos=0.20, anchorname="GND"),
        elm.IcPin(name="IN-", side="B", pos=0.35, anchorname="SHUNT_IN"),
        elm.IcPin(name="OUT-", side="R", pos=0.25, anchorname="SHUNT_OUT"),
    ]
    meter = (
        elm.Ic(pins=meter_pins, size=(6.0, 5.2), fill="#F4F6F7")
        .at((x_meter_cx, 0.0)).theta(0).anchor("center")
        .color("#2C3E50")
        .label("DSN-VC288\n0.28寸红蓝双显\nDC 0-100V/10A\n(内部毫欧分流器)", loc="center", fontsize=9.2, color="#1A252F")
    )
    d += meter

    # OUT- (GND) 主线从 DC-DC OUT- 引至 DSN-VC288 下方分流输入端
    d += elm.Line().at(dcdc.OUT_NEG).to((dcdc.OUT_NEG[0] + 0.8, dcdc.OUT_NEG[1])).color(COL_NEG).linewidth(2.4)
    d += elm.Line().at((dcdc.OUT_NEG[0] + 0.8, dcdc.OUT_NEG[1])).to((dcdc.OUT_NEG[0] + 0.8, y_out_neg)).color(COL_NEG).linewidth(2.4)
    d += elm.Line().at((dcdc.OUT_NEG[0] + 0.8, y_out_neg)).to((meter.SHUNT_IN[0], y_out_neg)).color(COL_NEG).linewidth(2.4)

    # 细红线 (VCC+) -> 接 OUT+
    x_tap_vcc = meter.VCC[0] - 2.0
    d += elm.Line().at(meter.VCC).to((x_tap_vcc, meter.VCC[1])).color("#E74C3C").linewidth(1.5)
    d += elm.Line().at((x_tap_vcc, meter.VCC[1])).to((x_tap_vcc, y_out_pos)).color("#E74C3C").linewidth(1.5)
    d += elm.Dot().at((x_tap_vcc, y_out_pos)).color("#E74C3C")
    d += elm.Label().at((x_tap_vcc - 0.15, 3.3)).label("细红线\nVCC+", loc="left", halign="right", fontsize=8.5, color="#E74C3C")

    # 细黄线 (VIN+) -> 接 OUT+
    x_tap_vin = meter.VIN[0] - 1.0
    d += elm.Line().at(meter.VIN).to((x_tap_vin, meter.VIN[1])).color("#D4AC0D").linewidth(1.5)
    d += elm.Line().at((x_tap_vin, meter.VIN[1])).to((x_tap_vin, y_out_pos)).color("#D4AC0D").linewidth(1.5)
    d += elm.Dot().at((x_tap_vin, y_out_pos)).color("#D4AC0D")
    d += elm.Label().at((x_tap_vin + 0.12, 3.3)).label("细黄线\nVIN+", loc="right", halign="left", fontsize=8.5, color="#9A7D0A")

    # 细黑线 (GND-) -> 接 OUT- (GND)
    x_tap_gnd = meter.GND[0] - 1.0
    d += elm.Line().at(meter.GND).to((x_tap_gnd, meter.GND[1])).color("#1C2833").linewidth(1.5)
    d += elm.Line().at((x_tap_gnd, meter.GND[1])).to((x_tap_gnd, y_out_neg)).color("#1C2833").linewidth(1.5)
    d += elm.Dot().at((x_tap_gnd, y_out_neg)).color("#1C2833")
    d += elm.Label().at((x_tap_gnd - 0.15, -3.3)).label("细黑线\nGND-", loc="left", halign="right", fontsize=8.5, color="#1C2833")

    # 粗黑线 (IN-) -> 接 OUT- (GND)
    d += elm.Line().at((meter.SHUNT_IN[0], y_out_neg)).to(meter.SHUNT_IN).color("#111111").linewidth(3.4)
    d += elm.Label().at((meter.SHUNT_IN[0] + 0.18, -4.1)).label("粗黑线\nIN-", loc="right", halign="left", fontsize=8.5, color="#111111")

    # 5C. 负载模块 (12V 5W LED / 12V->5V 双口 USB)
    load_pins = [
        elm.IcPin(name="(+) 正极", side="T", pos=0.5, anchorname="LOAD_POS"),
        elm.IcPin(name="(-) 负极", side="B", pos=0.5, anchorname="LOAD_NEG"),
    ]
    load_box = (
        elm.Ic(pins=load_pins, size=(4.8, 5.4), fill="#FEF9E7")
        .at((x_load_cx, 0.0)).theta(0).anchor("center")
        .color("#B7950B")
        .label("直流负载\n12V 5W LED\n或 12V→5V\n双口 USB", loc="center", fontsize=9.5, color="#7D6608")
    )
    d += load_box

    # 负载正极 (+) 直连 OUT+ (+12.0V)
    d += elm.Line().at((x_load_cx, y_out_pos)).to(load_box.LOAD_POS).color(COL_POS).linewidth(2.4)

    # 粗红线 (OUT-) -> 在表头与负载之间下折绕行至底部，再接负载负极 (-)
    x_shunt_turn = x_meter_cx + 4.4
    d += elm.Line().at(meter.SHUNT_OUT).to((x_shunt_turn, meter.SHUNT_OUT[1])).color("#C0392B").linewidth(3.4)
    d += elm.Line().at((x_shunt_turn, meter.SHUNT_OUT[1])).to((x_shunt_turn, y_out_neg)).color("#C0392B").linewidth(3.4)
    d += elm.Line().at((x_shunt_turn, y_out_neg)).to((x_load_cx, y_out_neg)).color("#C0392B").linewidth(3.4)
    d += elm.Line().at((x_load_cx, y_out_neg)).to(load_box.LOAD_NEG).color("#C0392B").linewidth(3.4)
    d += elm.Label().at((x_shunt_turn + 1.8, y_out_neg - 0.35)).label("粗红线 (OUT-) 接负载负极 (-)", loc="bottom", halign="center", fontsize=8.8, color="#C0392B")

    # =========================================================================
    # 渲染至 Matplotlib 并添加标题与图例说明框 (300 DPI)
    # =========================================================================
    fig_obj = d.draw(show=False)
    fig = fig_obj.fig
    ax = fig_obj.ax

    fig.set_size_inches(19.5, 9.0)
    xlim = ax.get_xlim()
    ylim = ax.get_ylim()
    ax.set_xlim(xlim[0] - 0.8, xlim[1] + 0.8)
    ax.set_ylim(ylim[0] - 2.0, ylim[1] + 1.2)

    fig.suptitle(
        "手摇三相永磁发电机完整电气原理图（Y接绕组 → 1N5822全桥整流 → 稳压 → DSN-VC288 5线监测 → 负载）",
        fontsize=15.5, fontweight="bold", color="#111111", y=0.965
    )

    x_mid = (xlim[0] + xlim[1]) / 2.0
    ax.text(
        x_mid, ylim[0] - 1.15,
        "接线安全核对：① 中性点 N 必须热缩管悬空绝缘，严禁接 GND/DC-；  "
        "② 1N5822 银色环端为阴极（上桥臂朝上接 DC+，下桥臂阴极朝上接各相中点）；  "
        "③ C1 电解电容长脚(+)接 DC+，白条(-)接 DC-；  "
        "④ DSN-VC288 严禁将粗红线直接接 OUT+，必须串接于负载负极！",
        fontsize=9.2, fontweight="bold", color="#145A32", ha="center", va="center",
        bbox=dict(boxstyle="round,pad=0.38", facecolor="#EAFAF1", edgecolor="#27AE60", lw=1.4)
    )

    out_path = OUT_DIR / "circuit_schematic.png"
    fig.savefig(out_path, dpi=300, bbox_inches="tight", facecolor="white")
    plt.close(fig)
    print(f"Saved: {out_path}")


if __name__ == "__main__":
    render_circuit_schematic()
