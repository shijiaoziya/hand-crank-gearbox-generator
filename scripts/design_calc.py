r"""
手摇两级变速发电机箱体 —— 工程计算、全行程干涉扫描与性能曲线生成脚本
运行方式：E:\Python\python.exe d:\文档\金工实习\hand_crank_gearbox_v1\scripts\design_calc.py
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

# 将项目根目录加入模块搜索路径
PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

from cad import params as P  # noqa: E402

# 中文字体配置（强制规范）
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False


def calc_gear_geometry(name: str, z: int, m: float = P.MODULE, alpha_deg: float = P.ALPHA_DEG) -> dict:
    """计算单个标准直齿圆柱齿轮的几何参数。"""
    alpha = math.radians(alpha_deg)
    d = m * z
    db = d * math.cos(alpha)
    da = d + 2.0 * P.HA_STAR * m
    df = d - 2.0 * (P.HA_STAR + P.C_STAR) * m
    s_std = math.pi * m / 2.0
    s_print = s_std - P.BACKLASH_PER_TOOTH
    z_min = 2.0 * P.HA_STAR / (math.sin(alpha) ** 2)
    undercut_note = "无根切" if z >= z_min else f"轻微理论根切(z_min={z_min:.2f}, <0.012mm可忽略)"
    return {
        "name": name,
        "z": z,
        "d": d,
        "db": db,
        "da": da,
        "df": df,
        "s_std": s_std,
        "s_print": s_print,
        "z_min": z_min,
        "undercut": undercut_note,
    }


def calc_contact_ratio(g1: dict, g2: dict, alpha_deg: float = P.ALPHA_DEG) -> float:
    """计算标准中心距直齿圆柱齿轮副端面重合度 eps_alpha。"""
    alpha = math.radians(alpha_deg)
    alpha_a1 = math.acos(g1["db"] / g1["da"])
    alpha_a2 = math.acos(g2["db"] / g2["da"])
    eps = (
        g1["z"] * (math.tan(alpha_a1) - math.tan(alpha))
        + g2["z"] * (math.tan(alpha_a2) - math.tan(alpha))
    ) / (2.0 * math.pi)
    return eps


def scan_shift_interference(step_mm: float = 0.5) -> tuple[bool, float, list[dict]]:
    """
    以 step_mm 步长全行程扫描 s ∈ [0.0, 39.0] mm，校验二级三联滑移齿轮 P3 与固定齿轮 P4 的干涉情况。
    返回: (all_ok, min_non_mating_axial_gap, details)
    """
    s_values = np.arange(0.0, P.SHIFT_POSITIONS["N"] + step_mm * 0.5, step_mm)
    min_non_mating_axial_gap = float("inf")
    min_gap_info = {}
    violations: list[dict] = []

    for s in s_values:
        # 边界检查：P3 整体不能超出内腔 [0, 120] 及中间 Ø16 区间 S_MID_MID_X (24.0, 114.0)
        # 且 P3 后端 12 mm 扁孔必须全程位于中右双扁段 S_MID_FLAT_X (58.0, 114.0)
        p3_start = P.P3_CENTERS_S0[0] + s - P.B2 / 2.0
        p3_end = P.P3_CENTERS_S0[-1] + s + P.B2 / 2.0
        p3_flat_start = p3_end - P.P3_FLAT_BORE_LEN
        if p3_start < 0.0 or p3_end > P.L_INNER:
            violations.append({"s": float(s), "type": "cavity_bound", "span": (p3_start, p3_end)})
        if p3_start < P.S_MID_MID_X[0] or p3_end > P.S_MID_MID_X[1]:
            violations.append({"s": float(s), "type": "mid_bound", "span": (p3_start, p3_end)})
        if p3_flat_start < P.S_MID_FLAT_X[0] or p3_end > P.S_MID_FLAT_X[1]:
            violations.append({"s": float(s), "type": "flat_bound", "span": (p3_flat_start, p3_end)})

        for i, (z3, c3_0) in enumerate(zip(P.P3_TEETH, P.P3_CENTERS_S0)):
            c3 = c3_0 + s
            p3_x0, p3_x1 = c3 - P.B2 / 2.0, c3 + P.B2 / 2.0
            ra3 = (P.MODULE * z3 + 2.0 * P.HA_STAR * P.MODULE) / 2.0

            for j, (z4, c4) in enumerate(zip(P.P4_TEETH, P.P4_CENTERS)):
                p4_x0, p4_x1 = c4 - P.B2 / 2.0, c4 + P.B2 / 2.0
                ra4 = (P.MODULE * z4 + 2.0 * P.HA_STAR * P.MODULE) / 2.0

                radial_overlap = (ra3 + ra4) > P.A2
                # 正值表示轴向存在间隙，负值表示轴向重叠
                axial_gap = max(p3_x0 - p4_x1, p4_x0 - p3_x1)

                is_mating_pair = (i == j)
                # 在 N 挡 (s=39.0) 时，所有齿轮对（包括 i==j）均不得处于啮合位置
                in_neutral = math.isclose(s, P.SHIFT_POSITIONS["N"], abs_tol=1e-6)

                if (not is_mating_pair) or in_neutral:
                    if radial_overlap:
                        if axial_gap < min_non_mating_axial_gap:
                            min_non_mating_axial_gap = axial_gap
                            min_gap_info = {
                                "s": float(s),
                                "pair": f"P3_{i+1}({z3}T)-P4_{j+1}({z4}T)",
                                "axial_gap": float(axial_gap),
                            }
                        if axial_gap < 2.5 - 1e-9:
                            violations.append(
                                {
                                    "s": float(s),
                                    "type": "interference_or_small_gap",
                                    "pair": f"P3_{i+1}({z3}T)-P4_{j+1}({z4}T)",
                                    "axial_gap": float(axial_gap),
                                }
                            )

    all_ok = len(violations) == 0 and min_non_mating_axial_gap >= 2.5 - 1e-9
    return all_ok, min_non_mating_axial_gap, [min_gap_info] + violations


def calc_flywheel_metrics() -> dict:
    """计算导磁背铁飞轮 M2（Ø56×24 mm 纯圆柱扣除精确线切割单 D 孔 Ø10.05/8.55，45 钢）的质量与转动惯量。"""
    r_in = (P.M2_BORE_ID / 2.0) / 1000.0
    y_f = (P.M2_BORE_SINGLE_D_H - P.M2_BORE_ID / 2.0) / 1000.0
    alpha = math.acos(y_f / r_in)
    sqrt_term = math.sqrt(r_in**2 - y_f**2)
    a_seg = r_in**2 * alpha - y_f * sqrt_term
    a_sd = math.pi * r_in**2 - a_seg
    j_seg = 0.5 * (r_in**4) * alpha - (1.0 / 6.0) * y_f * sqrt_term * (r_in**2 + 2.0 * y_f**2)
    j_sd = 0.5 * math.pi * (r_in**4) - j_seg

    # 导磁背铁鼓 Ø56×24（无台肩）
    r_dr = (P.M2_DRUM_OD / 2.0) / 1000.0
    w_dr = P.M2_DRUM_W / 1000.0
    vol_dr = (math.pi * r_dr**2 - a_sd) * w_dr
    mass_dr = P.FLYWHEEL_DENSITY_KG_M3 * vol_dr
    inertia_dr = P.FLYWHEEL_DENSITY_KG_M3 * w_dr * (0.5 * math.pi * r_dr**4 - j_sd)

    return {
        "mass_kg": mass_dr,
        "inertia_kg_m2": inertia_dr,
        "mass_drum_kg": mass_dr,
        "a_sd_mm2": a_sd * 1e6,
        "a_dd_mm2": a_sd * 1e6,
    }


def calc_generator_output(rpm_out: float, r_load: float = P.GEN_LOAD_OHM) -> dict:
    """
    12 极 9 槽三相星形（Y 接）法拉第电磁感应模型 + 三相全桥 1N5822 整流输出计算。
    """
    a_core_m2 = math.pi * ((P.STATOR_CORE_DIA / 2.0) / 1000.0) ** 2
    phi_m = P.GEN_BG_TESLA * a_core_m2
    f_e = P.GEN_POLE_PAIRS * rpm_out / 60.0
    omega_e = 2.0 * math.pi * f_e

    # 单线圈感应电动势与 Y 接三相线电动势（RMS）
    e_coil_peak = P.GEN_TURNS_PER_COIL * omega_e * phi_m * P.GEN_KW
    e_coil_rms = e_coil_peak / math.sqrt(2.0)
    e_phase_rms = P.GEN_COILS_PER_PHASE * e_coil_rms
    e_ll_rms = math.sqrt(3.0) * e_phase_rms

    # 三相全桥整流（平均直流空载电压 = (3*sqrt(2)/pi)*E_LL_rms - V_drop）
    v_dc_oc = max(0.0, (3.0 * math.sqrt(2.0) / math.pi) * e_ll_rms - P.GEN_RECTIFIER_DROP_V)
    # 三相全桥任一瞬时两相串联导通，等效直流内阻为 2 * R_phase
    r_eq_dc = 2.0 * P.GEN_R_PHASE_OHM
    v_dc_load = v_dc_oc * r_load / (r_load + r_eq_dc)
    p_load = (v_dc_load**2) / r_load

    return {
        "f_e_hz": f_e,
        "e_phase_rms": e_phase_rms,
        "e_ll_rms": e_ll_rms,
        "v_dc_oc": v_dc_oc,
        "v_dc_load": v_dc_load,
        "p_load": p_load,
    }


def plot_performance_charts(ratios: dict[str, float], fw_inertia: float, out_path: Path) -> None:
    """生成 2×2 中文工程性能图表（自制 12 极 9 槽三相径向磁通发电机）。"""
    rpm_in = np.linspace(P.CRANK_RPM_RANGE[0], P.CRANK_RPM_RANGE[1], 81)

    fig, axes = plt.subplots(2, 2, figsize=(13, 9.5), dpi=160)
    colors = {"1挡 (3.76x)": "#1f77b4", "2挡 (7.22x)": "#ff7f0e", "3挡 (11.74x)": "#2ca02c"}

    # 子图 1：输出转速与电频率特性 vs 手摇转速
    ax1 = axes[0, 0]
    for label, ratio in ratios.items():
        ax1.plot(rpm_in, rpm_in * ratio, label=label, linewidth=2.2, color=colors[label])
    ax1.axvline(P.CRANK_RPM_NOMINAL, color="gray", linestyle=":", linewidth=1.3, label="舒适手摇 (60 RPM)")
    ax1.set_title("各挡位输出转速特性 (手摇 40–120 RPM)")
    ax1.set_xlabel("手摇输入转速 (RPM)")
    ax1.set_ylabel("转子输出转速 (RPM)")
    ax1.grid(True, linestyle="--", alpha=0.45)
    ax1.legend(loc="upper left", fontsize=8.5)

    # 子图 2：12极9槽三相整流后空载 vs 带载(20Ω)直流电压
    ax2 = axes[0, 1]
    for label, ratio in ratios.items():
        v_oc_arr = [calc_generator_output(r * ratio)["v_dc_oc"] for r in rpm_in]
        v_ld_arr = [calc_generator_output(r * ratio)["v_dc_load"] for r in rpm_in]
        ax2.plot(rpm_in, v_oc_arr, linestyle="-", linewidth=2.0, color=colors[label], label=f"{label} 空载")
        ax2.plot(rpm_in, v_ld_arr, linestyle="--", linewidth=1.6, color=colors[label], label=f"{label} 带载(20Ω)")
    ax2.axhline(12.0, color="#9467bd", linestyle=":", linewidth=1.3, label="12V 稳压基准线")
    ax2.axhline(5.0, color="#8c564b", linestyle="-.", linewidth=1.1, label="5V USB 基准线")
    ax2.set_title("12极9槽三相整流直流电压 (空载 vs 20Ω负载)")
    ax2.set_xlabel("手摇输入转速 (RPM)")
    ax2.set_ylabel("直流输出电压 (V)")
    ax2.grid(True, linestyle="--", alpha=0.45)
    ax2.legend(loc="upper left", fontsize=7.6, ncol=2)

    # 子图 3：各挡位带载(20Ω)输出电功率
    ax3 = axes[1, 0]
    for label, ratio in ratios.items():
        p_arr = [calc_generator_output(r * ratio)["p_load"] for r in rpm_in]
        ax3.plot(rpm_in, p_arr, linewidth=2.2, color=colors[label], label=f"{label} 输出功率")
    ax3.axvline(P.CRANK_RPM_NOMINAL, color="gray", linestyle=":", linewidth=1.2, label="舒适手摇 (60 RPM)")
    ax3.set_title("各挡位带载输出电功率 (R_load = 20 Ω)")
    ax3.set_xlabel("手摇输入转速 (RPM)")
    ax3.set_ylabel("直流输出功率 (W)")
    ax3.grid(True, linestyle="--", alpha=0.45)
    ax3.legend(loc="upper left", fontsize=8.5)

    # 子图 4：M2 导磁背铁飞轮 (Ø56×24 线切割单D孔 45钢) 旋转储能曲线
    ax4 = axes[1, 1]
    for label, ratio in ratios.items():
        omega = (rpm_in * ratio) * 2.0 * math.pi / 60.0
        ek = 0.5 * fw_inertia * (omega**2)
        ax4.plot(rpm_in, ek, linewidth=2.2, color=colors[label], label=label)
    ax4.set_title(f"M2 导磁背铁飞轮 (Ø56×24 线切割单D孔, $J={fw_inertia*1e4:.3f}\\times 10^{{-4}}$ kg·m²) 储能")
    ax4.set_xlabel("手摇输入转速 (RPM)")
    ax4.set_ylabel("飞轮动能 (J)")
    ax4.grid(True, linestyle="--", alpha=0.45)
    ax4.legend(loc="upper left", fontsize=8.5)

    fig.suptitle("手摇两级变速自制 12 极 9 槽三相发电机性能分析", fontsize=14, fontweight="bold")
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    fig.savefig(out_path, dpi=180)
    plt.close(fig)


def main() -> None:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    print("=" * 76)
    print("手摇两级变速发电机箱体 (hand_crank_gearbox_v1) 工程计算与校验报告")
    print("=" * 76)

    # 1. 8 颗齿轮几何参数表
    gears = [
        calc_gear_geometry("Z1 (输入级主动)", P.Z1),
        calc_gear_geometry("Z2 (输入级从动)", P.Z2),
        calc_gear_geometry("P3_1 (滑移1挡主动)", P.P3_TEETH[0]),
        calc_gear_geometry("P3_2 (滑移2挡主动)", P.P3_TEETH[1]),
        calc_gear_geometry("P3_3 (滑移3挡主动)", P.P3_TEETH[2]),
        calc_gear_geometry("P4_1 (输出1挡从动)", P.P4_TEETH[0]),
        calc_gear_geometry("P4_2 (输出2挡从动)", P.P4_TEETH[1]),
        calc_gear_geometry("P4_3 (输出3挡从动)", P.P4_TEETH[2]),
    ]

    print("\n[1] 8 颗齿轮几何参数表 (m=2.0 mm, alpha=20 deg, 单边减薄=0.18 mm)")
    header = f"{'齿轮代号':<18} {'齿数z':>5} {'分度圆d':>8} {'基圆db':>8} {'齿顶圆da':>8} {'齿根圆df':>8} {'标准齿厚':>8} {'打印齿厚':>8} {'根切校验'}"
    print(header)
    print("-" * len(header))
    for g in gears:
        print(
            f"{g['name']:<16} {g['z']:>5d} {g['d']:>8.2f} {g['db']:>8.3f} "
            f"{g['da']:>8.2f} {g['df']:>8.2f} {g['s_std']:>8.3f} {g['s_print']:>8.3f}  {g['undercut']}"
        )

    # 2. 4 对啮合副中心距与重合度校验
    pairs = [
        ("一级常啮合 Z1-Z2", gears[0], gears[1], P.A1),
        ("二级1挡 P3_1-P4_1", gears[2], gears[5], P.A2),
        ("二级2挡 P3_2-P4_2", gears[3], gears[6], P.A2),
        ("二级3挡 P3_3-P4_3", gears[4], gears[7], P.A2),
    ]
    print("\n[2] 啮合副中心距与端面重合度校验 (要求 eps_alpha > 1.3)")
    for pname, ga, gb, a_target in pairs:
        a_calc = (ga["d"] + gb["d"]) / 2.0
        eps = calc_contact_ratio(ga, gb)
        ratio = ga["z"] / gb["z"]
        assert abs(a_calc - a_target) < 1e-6, f"中心距不匹配: {a_calc} vs {a_target}"
        assert eps > 1.3, f"重合度不足: {eps}"
        print(f"  - {pname:<20}: a={a_calc:.2f} mm, 速比={ratio:.4f}, 重合度 eps_alpha={eps:.4f} (>1.3 PASS)")

    # 3. 全行程干涉扫描
    print("\n[3] 全行程 0.5 mm 步长滑移干涉扫描 (s ∈ [0.0, 39.0] mm)")
    all_ok, min_gap, scan_info = scan_shift_interference(step_mm=0.5)
    min_info = scan_info[0]
    print(f"  - 最小非啮合轴向间隙 = {min_gap:.2f} mm (位置 s={min_info['s']:.1f} mm, 齿轮副 {min_info['pair']})")
    if not all_ok:
        print("  - [FAIL] 发现干涉或越界：", scan_info[1:])
        sys.exit(1)
    print("  - 校验结果：全行程 79 个位置零非配对干涉，最小非啮合轴向间隙 >= 2.5 mm [PASS]")

    # 4. 发电性能与飞轮惯量计算
    i1 = P.Z1 / P.Z2
    ratios = {
        "1挡 (3.76x)": i1 * (P.P3_TEETH[0] / P.P4_TEETH[0]),
        "2挡 (7.22x)": i1 * (P.P3_TEETH[1] / P.P4_TEETH[1]),
        "3挡 (11.74x)": i1 * (P.P3_TEETH[2] / P.P4_TEETH[2]),
    }
    fw = calc_flywheel_metrics()
    print(f"\n[4] 导磁背铁飞轮 M2 (Ø56×24 mm, 线切割单D孔 Ø{P.M2_BORE_ID:.2f}/{P.M2_BORE_SINGLE_D_H:.2f}, 45钢) 与 12极9槽三相发电工况")
    print(f"  - 飞轮总质量 = {fw['mass_kg']:.4f} kg (单D孔截面积 {fw['a_sd_mm2']:.2f} mm^2)")
    print(f"  - 转动惯量 J = {fw['inertia_kg_m2']:.6e} kg·m^2")
    print(
        f"  - 电磁模型: p={P.GEN_POLE_PAIRS}, 9槽Y接(每相3线圈×{P.GEN_TURNS_PER_COIL}匝), "
        f"Bg={P.GEN_BG_TESLA} T, kw={P.GEN_KW}, R_phase={P.GEN_R_PHASE_OHM} Ω, "
        f"整流压降={P.GEN_RECTIFIER_DROP_V} V, 负载={P.GEN_LOAD_OHM} Ω"
    )

    for rpm_crank in (40.0, 60.0, 100.0, 120.0):
        print(f"\n  手摇输入 {rpm_crank:.0f} RPM 时各挡输出：")
        for label, r in ratios.items():
            n_out = rpm_crank * r
            omega = n_out * 2.0 * math.pi / 60.0
            ek = 0.5 * fw["inertia_kg_m2"] * (omega**2)
            gen = calc_generator_output(n_out, P.GEN_LOAD_OHM)
            print(
                f"    {label:<14}: 输出={n_out:7.1f} RPM ({gen['f_e_hz']:5.1f} Hz) | "
                f"线电动势={gen['e_ll_rms']:5.2f} Vrms | "
                f"直流空载={gen['v_dc_oc']:5.2f} V, 带载(20Ω)={gen['v_dc_load']:5.2f} V ({gen['p_load']:5.2f} W) | "
                f"飞轮储能={ek:5.2f} J"
            )

    # 5. 生成图表
    chart_path = PROJECT_ROOT / "docs" / "images" / "gear_performance.png"
    plot_performance_charts(ratios, fw["inertia_kg_m2"], chart_path)
    print(f"\n[5] 性能图表已保存至: {chart_path}")
    print("=" * 76)


if __name__ == "__main__":
    main()
