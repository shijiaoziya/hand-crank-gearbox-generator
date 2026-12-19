"""
阶段 2 核心门禁脚本：
1. 校验 output/stl/*.stl 全部 is_watertight == True 且包围盒 <= (300, 320, 325) mm（拓竹 H2D Pro）。
2. 在 1 挡 (s=0)、2 挡 (s=13)、3 挡 (s=26)、N 挡 (s=39) 四个工况下，调用 OpenCASCADE B-Rep
   shapeA.intersect(shapeB).val().Volume() 进行真实实体干涉检测。
3. 使用 matplotlib (Agg, 微软雅黑) 渲染三张清晰检查图：
   - docs/images/assembly_iso.png
   - docs/images/assembly_top_cutaway.png
   - docs/images/gears_4positions.png
"""

from __future__ import annotations

import math
import math
import os
import sys
import time
from pathlib import Path

import cadquery as cq
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
import trimesh

from cad.gears import gear_pitch_diameter, gear_tip_diameter
from cad.params import (
    ACRYLIC_THICK,
    ACRYLIC_TOP_CORNER_XS,
    ACRYLIC_TOP_CORNER_YS,
    ACRYLIC_WINDOW_T,
    B1,
    B2,
    GEN_NUM_SLOTS,
    HEAT_INSERT_M3_DIA,
    HOUSING_X,
    HOUSING_Y,
    HOUSING_Z,
    M2_BORE_ID,
    M2_BORE_SINGLE_D_H,
    M2_DRUM_OD,
    M2_DRUM_X,
    P2_HUB_LEN,
    P3_BORE_DIA,
    P3_BORE_SINGLE_D_H,
    P3_CENTERS_S0,
    P3_FLAT_BORE_LEN,
    P3_GROOVE_X_S0,
    P3_TEETH,
    P4_CENTERS,
    P4_TEETH,
    P5_PRINT_Y,
    P5_PRINT_Z_MAX,
    P6A_FLANGE_HOLES_YZ,
    P6A_Y,
    P6B_X,
    P6B_Y,
    P6B_Z,
    P6_STATOR_R_OUT,
    P6_STATOR_X,
    P7_HOLE_XS,
    P7_HOLE_YS,
    P14_OD,
    P14_SLOT_SIZE,
    P14_X,
    P14B_HOLE_R,
    P14B_ID,
    P14B_X,
    P17_X,
    P17_Y,
    P17_Z,
    P19_OD,
    ROD_DIA,
    S_MID_FLAT_DIA,
    S_MID_FLAT_X,
    S_MID_GROOVE_W,
    S_MID_GROOVE_X0S,
    S_MID_MID_X,
    S_MID_REAR_DIA,
    S_MID_ROUND_X,
    S_MID_SINGLE_D_H,
    S_OUT_REAR_X,
    S_OUT_SINGLE_D_H,
    SHAFT_DIA_STD,
    SHIFT_POSITIONS,
    WALL_REAR_3DP_X,
    X1_CENTER,
    X_GEN,
    Y_IN,
    Y_MID,
    Y_OUT,
    Y_ROD,
    Z1,
    Z2,
    Z_ROD,
    Z_SHAFT,
)
from cad.parts_metal import (
    build_M1_intermediate_sliding_shaft,
    build_M2_rotor_yoke_flywheel,
    build_M3_shift_fork,
    build_M4_bearing_plate_front,
    build_M4_bearing_plate_rear,
    build_REF_acrylic_left,
    build_REF_acrylic_lid,
    build_REF_acrylic_right,
    build_REF_input_shaft,
    build_REF_magnets,
    build_REF_output_shaft,
    build_REF_shift_rod,
    build_REF_stator_cores,
)
from cad.parts_printed import (
    build_P1_gear_Z64_input,
    build_P2_gear_Z17_stage1,
    build_P3_triple_sliding_cluster,
    build_P4_output_gear_cluster,
    build_P5A_housing_base,
    build_P5B_housing_front_wall,
    build_P5C_housing_rear_wall,
    build_P6A_stator_ring,
    build_P6B_electronics_console,
    build_P7_shift_gate_top_rail,
    build_P8A_shift_slider,
    build_P8B_shift_knob,
    build_P9_crank_arm,
    build_P9_crank_handle,
    build_P11_shift_fork_printed,
    build_P12_bearing_plate_front_printed,
    build_P13_bearing_plate_rear_printed,
    build_P14_rotor_magnet_cage,
    build_P14B_magnet_retainer_cap,
    build_P15_coil_bobbin,
    build_P17_detent_bar,
    build_P19_M1_groove_spacers,
)

ROOT = Path(__file__).resolve().parent.parent
STL_DIR = ROOT / "output" / "stl"
IMG_DIR = ROOT / "docs" / "images"
IMG_DIR.mkdir(parents=True, exist_ok=True)

BAMBU_H2D_PRO_MAX = (300.0, 320.0, 325.0)
VOL_TOL = 1e-3  # mm^3


def check_stl_watertight_and_bbox() -> tuple[bool, list[str]]:
    stl_files = sorted(STL_DIR.glob("*.stl"))
    if not stl_files:
        return False, ["未找到任何 STL 文件，请先运行 cad/assembly.py"]

    all_ok = len(stl_files) == 24
    lines: list[str] = [f"  STL count = {len(stl_files)} (expected 24)"]
    for p in stl_files:
        mesh = trimesh.load_mesh(str(p))
        wt = bool(mesh.is_watertight)
        ext = tuple(float(x) for x in mesh.extents)
        fits = all(ext[i] <= BAMBU_H2D_PRO_MAX[i] for i in range(3))
        if not wt or not fits:
            all_ok = False
        lines.append(
            f"  {p.name:<32s} watertight={wt}  bbox=({ext[0]:.1f}, {ext[1]:.1f}, {ext[2]:.1f}) mm  fits={fits}"
        )
    return all_ok, lines


def brep_intersect_vol(a: cq.Workplane, b: cq.Workplane) -> float:
    """使用 OpenCASCADE B-Rep 计算两实体真实交集体积 (mm^3)。"""
    # 快速包围盒预筛：若包围盒不相交则直接返回 0.0
    bba = a.val().BoundingBox()
    bbb = b.val().BoundingBox()
    if (
        bba.xmax < bbb.xmin
        or bbb.xmax < bba.xmin
        or bba.ymax < bbb.ymin
        or bbb.ymax < bba.ymin
        or bba.zmax < bbb.zmin
        or bbb.zmax < bba.zmin
    ):
        return 0.0
    inter = a.intersect(b)
    return float(inter.val().Volume())


def check_brep_interferences() -> tuple[bool, list[str]]:
    p1 = build_P1_gear_Z64_input()
    p2 = build_P2_gear_Z17_stage1()
    p4 = build_P4_output_gear_cluster()
    p5a = build_P5A_housing_base()
    p5b = build_P5B_housing_front_wall()
    p5c = build_P5C_housing_rear_wall()
    p6a = build_P6A_stator_ring()
    p6b = build_P6B_electronics_console()
    p7 = build_P7_shift_gate_top_rail()
    p8a_0 = build_P8A_shift_slider(0.0)
    p8b_0 = build_P8B_shift_knob(0.0)
    p9_arm = build_P9_crank_arm()
    m1 = build_M1_intermediate_sliding_shaft()
    m2 = build_M2_rotor_yoke_flywheel()
    m4_f = build_M4_bearing_plate_front()
    m4_r = build_M4_bearing_plate_rear()
    p12_f = build_P12_bearing_plate_front_printed()
    p13_r = build_P13_bearing_plate_rear_printed()
    p14 = build_P14_rotor_magnet_cage()
    p14b = build_P14B_magnet_retainer_cap()
    p17 = build_P17_detent_bar()
    p19 = build_P19_M1_groove_spacers()
    p15_list = [build_P15_coil_bobbin(angle_deg=i * (360.0 / GEN_NUM_SLOTS)) for i in range(GEN_NUM_SLOTS)]
    p15_all = cq.Workplane("XY").newObject([cq.Compound.makeCompound([b.val() for b in p15_list])])
    rod = build_REF_shift_rod()
    in_shaft = build_REF_input_shaft()
    out_shaft = build_REF_output_shaft()
    acrylic = build_REF_acrylic_lid()
    acrylic_l = build_REF_acrylic_left()
    acrylic_r = build_REF_acrylic_right()
    ref_magnets = build_REF_magnets()
    ref_cores = build_REF_stator_cores()

    all_ok = True
    lines: list[str] = []

    # 静态检查（与挡位无关）
    static_pairs = [
        ("P1 vs P2 (一级啮合)", p1, p2),
        ("P5A vs P5B", p5a, p5b),
        ("P5A vs P5C", p5a, p5c),
        ("P5B vs P5C", p5b, p5c),
        ("P6A vs P6B", p6a, p6b),
        ("P6A vs P5C", p6a, p5c),
        ("P6B vs P5C", p6b, p5c),
        ("P6A vs P5A", p6a, p5a),
        ("P6B vs P5A", p6b, p5a),
        ("P1 vs P5A_housing", p1, p5a),
        ("P1 vs P5B_front", p1, p5b),
        ("P2 vs P5A_housing", p2, p5a),
        ("P4 vs P5A_housing", p4, p5a),
        ("P4 vs P5C_rear", p4, p5c),
        ("P1 vs M4_front", p1, m4_f),
        ("P4 vs M4_rear", p4, m4_r),
        ("P4 vs M2_flywheel", p4, m2),
        ("REF_acrylic vs P7", acrylic, p7),
        ("REF_acrylic vs P5A", acrylic, p5a),
        ("REF_acrylic vs P5B", acrylic, p5b),
        ("REF_acrylic vs P5C", acrylic, p5c),
        ("REF_acrylic_left vs P5A", acrylic_l, p5a),
        ("REF_acrylic_left vs P5B", acrylic_l, p5b),
        ("REF_acrylic_left vs P5C", acrylic_l, p5c),
        ("REF_acrylic_left vs REF_lid", acrylic_l, acrylic),
        ("REF_acrylic_left vs P1", acrylic_l, p1),
        ("REF_acrylic_left vs P12_front", acrylic_l, p12_f),
        ("REF_acrylic_left vs P13_rear", acrylic_l, p13_r),
        ("REF_acrylic_right vs P5A", acrylic_r, p5a),
        ("REF_acrylic_right vs P5B", acrylic_r, p5b),
        ("REF_acrylic_right vs P5C", acrylic_r, p5c),
        ("REF_acrylic_right vs REF_lid", acrylic_r, acrylic),
        ("REF_acrylic_right vs P4", acrylic_r, p4),
        ("REF_acrylic_right vs P12_front", acrylic_r, p12_f),
        ("REF_acrylic_right vs P13_rear", acrylic_r, p13_r),
        ("P19 vs M1", p19, m1),
        ("P19 vs S_in", p19, in_shaft),
        ("P19 vs P1", p19, p1),
        ("P19 vs P2", p19, p2),
        ("P19 vs P12_front", p19, p12_f),
        ("P8A vs P8B (s=0)", p8a_0, p8b_0),
        ("P12_front vs P1", p12_f, p1),
        ("P12_front vs P4", p12_f, p4),
        ("P12_front vs P5A", p12_f, p5a),
        ("P12_front vs P5B", p12_f, p5b),
        ("P13_rear vs P1", p13_r, p1),
        ("P13_rear vs P4", p13_r, p4),
        ("P13_rear vs P5A", p13_r, p5a),
        ("P13_rear vs P5C", p13_r, p5c),
        # 自制 12 极 9 槽永磁发电机全套干涉校验
        ("GEN: M2 vs P14", m2, p14),
        ("GEN: P14 vs REF_magnets (12)", p14, ref_magnets),
        ("GEN: P14 vs REF_stator_cores (9)", p14, ref_cores),
        ("GEN: P14 vs P15 (9)", p14, p15_all),
        ("GEN: P15[0] vs P15[1]", p15_list[0], p15_list[1]),
        ("GEN: P15 vs P6A", p15_all, p6a),
        ("GEN: M2 vs P6A", m2, p6a),
        ("GEN: M2 vs P5C", m2, p5c),
        ("GEN: M2 vs REF_output_shaft", m2, out_shaft),
        ("GEN: P14B vs P14", p14b, p14),
        ("GEN: P14B vs M2", p14b, m2),
        ("GEN: P14B vs REF_magnets", p14b, ref_magnets),
        ("GEN: P14B vs REF_output_shaft", p14b, out_shaft),
        ("GEN: P14B vs P6A", p14b, p6a),
        ("DFA: P17 vs P12_front", p17, p12_f),
        ("DFA: P17 vs P13_rear", p17, p13_r),
        ("DFA: P17 vs M4_front", p17, m4_f),
        ("DFA: P17 vs M4_rear", p17, m4_r),
        ("DFA: P17 vs P5A", p17, p5a),
        ("DFA: P17 vs P7", p17, p7),
        ("DFA: P17 vs Rod", p17, rod),
        ("DFA: P9_arm vs REF_input_shaft", p9_arm, in_shaft),
        ("DFA: P9_arm vs P5B", p9_arm, p5b),
        ("DFA: M1 vs P2", m1, p2),
        ("DFA: M1 vs P12_front", m1, p12_f),
        ("DFA: M1 vs P13_rear", m1, p13_r),
    ]
    for label, sa, sb in static_pairs:
        vol = brep_intersect_vol(sa, sb)
        ok = vol <= VOL_TOL
        if not ok:
            all_ok = False
        lines.append(f"  [STATIC] {label:<28s} vol = {vol:.6f} mm^3  ({'PASS' if ok else 'FAIL'})")

    # 四挡动态检查
    for gear_name, s_val in SHIFT_POSITIONS.items():
        p3 = build_P3_triple_sliding_cluster(s_val)
        m3 = build_M3_shift_fork(s_val)
        p11 = build_P11_shift_fork_printed(s_val)
        p8a = build_P8A_shift_slider(s_val)
        p8b = build_P8B_shift_knob(s_val)

        dyn_pairs = [
            (f"G{gear_name}(s={s_val:.0f}) P1 vs P3", p1, p3),
            (f"G{gear_name}(s={s_val:.0f}) P3 vs P4", p3, p4),
            (f"G{gear_name}(s={s_val:.0f}) M3 vs P3", m3, p3),
            (f"G{gear_name}(s={s_val:.0f}) M3 vs P4", m3, p4),
            (f"G{gear_name}(s={s_val:.0f}) M3 vs P5A", m3, p5a),
            (f"G{gear_name}(s={s_val:.0f}) M3 vs P7", m3, p7),
            (f"G{gear_name}(s={s_val:.0f}) M3 vs Rod", m3, rod),
            (f"G{gear_name}(s={s_val:.0f}) P11 vs P3", p11, p3),
            (f"G{gear_name}(s={s_val:.0f}) P11 vs P4", p11, p4),
            (f"G{gear_name}(s={s_val:.0f}) P11 vs P5A", p11, p5a),
            (f"G{gear_name}(s={s_val:.0f}) P11 vs P7", p11, p7),
            (f"G{gear_name}(s={s_val:.0f}) P11 vs Rod", p11, rod),
            (f"G{gear_name}(s={s_val:.0f}) P12_front vs P3", p12_f, p3),
            (f"G{gear_name}(s={s_val:.0f}) P13_rear vs P3", p13_r, p3),
            (f"G{gear_name}(s={s_val:.0f}) P3 vs P5A", p3, p5a),
            (f"G{gear_name}(s={s_val:.0f}) P3 vs P5B", p3, p5b),
            (f"G{gear_name}(s={s_val:.0f}) P3 vs P5C", p3, p5c),
            (f"G{gear_name}(s={s_val:.0f}) P3 vs M4_rear", p3, m4_r),
            (f"G{gear_name}(s={s_val:.0f}) P8A vs P7", p8a, p7),
            (f"G{gear_name}(s={s_val:.0f}) P8B vs P7", p8b, p7),
            (f"G{gear_name}(s={s_val:.0f}) REF_acrylic vs P8A", acrylic, p8a),
            (f"G{gear_name}(s={s_val:.0f}) REF_acrylic vs P8B", acrylic, p8b),
            (f"G{gear_name}(s={s_val:.0f}) P8A vs P8B", p8a, p8b),
            (f"G{gear_name}(s={s_val:.0f}) P3 vs M1", p3, m1),
            (f"G{gear_name}(s={s_val:.0f}) P3 vs P19", p3, p19),
            (f"G{gear_name}(s={s_val:.0f}) P8A vs M3", p8a, m3),
            (f"G{gear_name}(s={s_val:.0f}) P8A vs P11", p8a, p11),
            (f"G{gear_name}(s={s_val:.0f}) P8A vs P17", p8a, p17),
        ]
        for label, sa, sb in dyn_pairs:
            vol = brep_intersect_vol(sa, sb)
            ok = vol <= VOL_TOL
            if not ok:
                all_ok = False
            lines.append(f"  [GEAR {gear_name}] {label:<28s} vol = {vol:.6f} mm^3  ({'PASS' if ok else 'FAIL'})")

    return all_ok, lines


def check_dfa_assertions() -> tuple[bool, list[str]]:
    """v1.4.2 自动化 DFA 物理可装配性与 0 支撑快打断言（DFA-1 ~ DFA-12）。"""
    results: list[tuple[str, bool, str]] = []

    # DFA-1: P3 后端 Ø16.3/14.3 单 D 孔从 M1 后端 Ø10 滑入，全 4 挡整体在 [24, 119.5] 内且后端 12 mm 单 D 孔全程在 [58, 119.5] 内；
    #        M1 无槽延段 61.50 mm，P2 (7.8 mm 轮毂) 与 M1 Ø16 台肩间隙 >= 0.15 mm，P19 (OD=13.6 < 14.8) 零干涉；旋转 90°/180° 显著干涉
    p3_s0_min = P3_CENTERS_S0[0] - B2 / 2.0
    p3_s0_max = P3_CENTERS_S0[-1] + B2 / 2.0
    p3_sn_max = P3_CENTERS_S0[-1] + SHIFT_POSITIONS["N"] + B2 / 2.0
    p3_flat_s0_min = p3_s0_max - P3_FLAT_BORE_LEN
    p2_bb = build_P2_gear_Z17_stage1().val().BoundingBox()
    p2_shoulder_gap = S_MID_MID_X[0] - p2_bb.xmax
    m1_flat_len = S_MID_FLAT_X[1] - S_MID_FLAT_X[0]
    p3_flat_r_dist = P3_BORE_SINGLE_D_H - P3_BORE_DIA / 2.0
    m1_check = build_M1_intermediate_sliding_shaft()
    p3_check = build_P3_triple_sliding_cluster(0.0)
    p3_rot90 = p3_check.rotate((0.0, Y_MID, Z_SHAFT), (1.0, Y_MID, Z_SHAFT), 90.0)
    p3_rot180 = p3_check.rotate((0.0, Y_MID, Z_SHAFT), (1.0, Y_MID, Z_SHAFT), 180.0)
    rot90_vol = brep_intersect_vol(m1_check, p3_rot90)
    rot180_vol = brep_intersect_vol(m1_check, p3_rot180)
    dfa1 = (
        p3_flat_r_dist > S_MID_REAR_DIA / 2.0
        and P3_BORE_DIA > S_MID_FLAT_DIA
        and P3_BORE_SINGLE_D_H > S_MID_SINGLE_D_H
        and abs(m1_flat_len - 61.5) < 1e-6
        and p3_s0_min >= S_MID_MID_X[0]
        and p3_sn_max <= S_MID_MID_X[1]
        and p3_flat_s0_min >= S_MID_FLAT_X[0]
        and p3_sn_max <= S_MID_FLAT_X[1]
        and p2_shoulder_gap >= 0.15 - 1e-6
        and P19_OD < 14.8
        and rot90_vol > 50.0
        and rot180_vol > 50.0
    )
    results.append((
        "DFA-1 (M1无槽61.5+P3单D+P2/P19)",
        dfa1,
        f"flat_len={m1_flat_len:.2f}mm, P2_gap={p2_shoulder_gap:.2f}mm>=0.15, P19_OD={P19_OD:.1f}<14.8, rot90={rot90_vol:.1f}mm³, rot180={rot180_vol:.1f}mm³, P3=[{p3_s0_min:.1f},{p3_sn_max:.1f}] in {S_MID_MID_X}, flat=[{p3_flat_s0_min:.1f},{p3_sn_max:.1f}] in {S_MID_FLAT_X}",
    ))

    # DFA-2: P8A 底部 -X 下垂耳片 Z∈[132,139] 与 M3/P11 水平同轴
    p8a_0 = build_P8A_shift_slider(0.0)
    bb_p8 = p8a_0.val().BoundingBox()
    dfa2 = bb_p8.zmin <= 132.05 and bb_p8.xmin <= 56.0 - 9.8 + 0.05
    results.append((
        "DFA-2 (P8A+M3/P11 水平同轴)",
        dfa2,
        f"P8A zmin={bb_p8.zmin:.2f} (<=132.0), xmin={bb_p8.xmin:.2f} (<=46.2)",
    ))

    # DFA-3: P5B/P5C 顶部四角亚克力固定台与 4×M3 热熔孔（用探针实体校验 Z∈[149.5,155.0] 实壁存在）
    p5a = build_P5A_housing_base()
    p5b_chk = build_P5B_housing_front_wall()
    p5c_chk = build_P5C_housing_rear_wall()
    corner_ok = True
    for cx, wall_chk in ((ACRYLIC_TOP_CORNER_XS[0], p5b_chk), (ACRYLIC_TOP_CORNER_XS[1], p5c_chk)):
        for cy in ACRYLIC_TOP_CORNER_YS:
            probe = (
                cq.Workplane("XY")
                .workplane(offset=149.5)
                .center(cx, cy)
                .circle(3.8)
                .circle(2.3)
                .extrude(5.0)
            )
            if brep_intersect_vol(wall_chk, probe) < 10.0:
                corner_ok = False
    results.append((
        "DFA-3 (P5B/P5C 亚克力顶角孔)",
        corner_ok,
        f"4 corners at X={ACRYLIC_TOP_CORNER_XS}, Y={ACRYLIC_TOP_CORNER_YS} Z∈[149.5,155.0] verified",
    ))

    # DFA-4: P14 后端开口滑槽 + P14B 后端压盖圆环
    p14 = build_P14_rotor_magnet_cage()
    p14b = build_P14B_magnet_retainer_cap()
    # 探针在 0° 磁铁槽后端开口 (X∈[168.5, 170.0], R=30.5) 处应无实体
    slot_probe = (
        cq.Workplane("YZ")
        .workplane(offset=168.5)
        .center(Y_OUT + 30.5, Z_SHAFT)
        .rect(2.0, 4.0)
        .extrude(1.4)
    )
    open_vol = brep_intersect_vol(p14, slot_probe)
    bb_14b = p14b.val().BoundingBox()
    dfa4 = (
        open_vol <= VOL_TOL
        and abs(bb_14b.xmin - P14B_X[0]) < 0.05
        and abs(bb_14b.xmax - P14B_X[1]) < 0.05
        and P14B_ID > SHAFT_DIA_STD
    )
    results.append((
        "DFA-4 (P14 开口槽 + P14B 压盖)",
        dfa4,
        f"open_slot_vol={open_vol:.4f}, P14B_X=[{bb_14b.xmin:.2f},{bb_14b.xmax:.2f}], ID={P14B_ID}>{SHAFT_DIA_STD}",
    ))

    # DFA-5: P2 轮毂兼容 + P9 开口抱紧夹头 + P9_handle(85mm) 配 3×M8 平垫片(4.8mm) 后 M8×110 末端 <= -17.5 mm
    p2 = build_P2_gear_Z17_stage1()
    bb_p2 = p2.val().BoundingBox()
    p9_arm = build_P9_crank_arm()
    bb_p9 = p9_arm.val().BoundingBox()
    bb_handle = build_P9_crank_handle().val().BoundingBox()
    washer_stack_mm = 3 * 1.6  # 3 片 M8 平垫片 = 4.8 mm
    bolt_end_x = bb_handle.xmin - washer_stack_mm + 110.0
    dfa5 = (
        bb_p2.xmax <= S_MID_MID_X[0] + 0.05
        and bb_p9.zmin <= 61.05
        and bb_p9.xmin >= -38.05
        and bolt_end_x <= -17.5 + 1e-6
    )
    results.append((
        "DFA-5 (P2+P9抱紧+M8垫片)",
        dfa5,
        f"P2 xmax={bb_p2.xmax:.2f}<={S_MID_FLAT_X[0]}, P9 zmin={bb_p9.zmin:.2f}<=61.0, M8_end_x={bolt_end_x:.2f}<=-17.5",
    ))

    # DFA-6: P8 钢珠盲孔留 0.9 mm 实壁 (Y∈[3.1, 4.0]) + P17 4挡定位条
    wall_probe = (
        cq.Workplane("XZ")
        .workplane(offset=-(Y_ROD + 3.95))
        .center(56.0, Z_ROD)
        .circle(2.2)
        .extrude(0.8)  # Y ∈ [3.15, 3.95]
    )
    wall_vol = brep_intersect_vol(p8a_0, wall_probe)
    expected_wall_vol = np.pi * (2.2**2) * 0.8
    p17 = build_P17_detent_bar()
    bb_17 = p17.val().BoundingBox()
    dfa6 = (
        abs(wall_vol - expected_wall_vol) < 0.5
        and bb_17.xmin <= -3.25
        and bb_17.xmax >= 123.25
        and P17_Y[0] - 13.0 >= 1.0
    )
    results.append((
        "DFA-6 (P8A 实壁 + P17 定位条)",
        dfa6,
        f"P8A_wall_vol={wall_vol:.2f}/{expected_wall_vol:.2f}, P17_X=[{bb_17.xmin:.2f},{bb_17.xmax:.2f}], gap_to_P8={P17_Y[0]-13.0:.1f}",
    ))

    # DFA-7: P6A 外环 R=72.0 (实壁厚 6.5 mm >= 6.0) 与 P6B 净空 >= 4.0 mm
    wall_t = P6_STATOR_R_OUT - 65.5
    gap_p6a_p6b = P6A_Y[0] - P6B_Y[1]
    dfa7 = wall_t >= 6.5 - 1e-6 and gap_p6a_p6b >= 4.0 - 1e-6 and HEAT_INSERT_M3_DIA == 4.2
    results.append((
        "DFA-7 (P6A 外环增厚+4mm净空)",
        dfa7,
        f"P6_R_out={P6_STATOR_R_OUT}, wall_t={wall_t:.1f}mm, gap_P6A_P6B={gap_p6a_p6b:.1f}mm",
    ))

    # DFA-8: 旧 P7 位置 (41/107, ±13) M3 螺母 vs P5B/P5C & P8A/P8B(1/2/3/N) 严格零干涉 + M8×110(含3垫片) 净空
    nut_z0 = HOUSING_Z[1] - ACRYLIC_THICK - 2.4  # 152.6 mm
    nuts_list = []
    for hx in P7_HOLE_XS:
        for hy in P7_HOLE_YS:
            nut = (
                cq.Workplane("XY")
                .workplane(offset=nut_z0)
                .center(hx, hy)
                .polygon(6, 6.01)
                .extrude(2.4)
            )
            nuts_list.append(nut.val())
    m3_nuts = cq.Workplane("XY").newObject([cq.Compound.makeCompound(nuts_list)])
    vol_nuts_p5 = max(brep_intersect_vol(m3_nuts, p5a), brep_intersect_vol(m3_nuts, p5b_chk), brep_intersect_vol(m3_nuts, p5c_chk))
    vol_nuts_p8_max = max(
        max(brep_intersect_vol(m3_nuts, build_P8A_shift_slider(s_val)), brep_intersect_vol(m3_nuts, build_P8B_shift_knob(s_val)))
        for s_val in SHIFT_POSITIONS.values()
    )
    bb_p5b = p5b_chk.val().BoundingBox()
    gap_m8_p5b = bb_p5b.xmin - bolt_end_x
    dfa8 = (
        vol_nuts_p5 <= VOL_TOL
        and vol_nuts_p8_max <= VOL_TOL
        and gap_m8_p5b >= 2.5 - 1e-6
        and P2_HUB_LEN >= 3.0 - 1e-6
        and bb_p2.xmax <= S_MID_MID_X[0] + 0.05
    )
    results.append((
        "DFA-8 (旧P7螺母+M8净空+P2)",
        dfa8,
        f"Nuts_P5={vol_nuts_p5:.6f}, Nuts_P8_max={vol_nuts_p8_max:.6f} mm^3, M8_gap_P5B={gap_m8_p5b:.2f}mm, P2_hub={P2_HUB_LEN:.1f}mm",
    ))

    # DFA-9: M2 线切割单 D 孔配合与轴向锁紧体检
    m2 = build_M2_rotor_yoke_flywheel()
    out_shaft = build_REF_output_shaft()
    bb_m2 = m2.val().BoundingBox()
    env_ok = (
        abs(bb_m2.xmin - M2_DRUM_X[0]) < 0.05
        and abs(bb_m2.xmax - M2_DRUM_X[1]) < 0.05
    )
    rot0_vol = brep_intersect_vol(m2, out_shaft)
    fit_ok = (
        rot0_vol <= VOL_TOL
        and M2_BORE_ID > SHAFT_DIA_STD
        and M2_BORE_SINGLE_D_H > S_OUT_SINGLE_D_H
    )
    m2_rot90 = m2.rotate((0.0, Y_OUT, Z_SHAFT), (1.0, Y_OUT, Z_SHAFT), 90.0)
    rot90_vol = brep_intersect_vol(m2_rot90, out_shaft)
    m2_rot180 = m2.rotate((0.0, Y_OUT, Z_SHAFT), (1.0, Y_OUT, Z_SHAFT), 180.0)
    rot180_vol = brep_intersect_vol(m2_rot180, out_shaft)
    left_gap = M2_DRUM_X[0] - WALL_REAR_3DP_X[1]
    right_gap = S_OUT_REAR_X - P14B_X[1]
    dfa9 = (
        env_ok
        and fit_ok
        and rot90_vol > 30.0
        and rot180_vol > 50.0
        and left_gap >= 10.0 - 1e-6
        and right_gap >= 12.0 - 1e-6
    )
    results.append((
        "DFA-9 (M2单D配合+防转+轴向留空)",
        dfa9,
        f"M2_X=[{bb_m2.xmin:.1f},{bb_m2.xmax:.1f}], bore={M2_BORE_ID}/{M2_BORE_SINGLE_D_H}>shaft={SHAFT_DIA_STD}/{S_OUT_SINGLE_D_H}, rot0={rot0_vol:.6f}, rot90={rot90_vol:.1f}>30, rot180={rot180_vol:.1f}>50, left_gap={left_gap:.1f}mm, right_gap={right_gap:.1f}mm",
    ))

    # DFA-10: v1.4.0 全机装配可及性与穿孔校验
    # (1) P8A 顶杆 Ø6.0 <= 6.2 < 7.0 且全 4 挡与 P7/顶盖零干涉
    p7_chk = build_P7_shift_gate_top_rail()
    lid_chk = build_REF_acrylic_lid()
    p8a_rod_clear = max(
        max(brep_intersect_vol(build_P8A_shift_slider(sv), p7_chk), brep_intersect_vol(build_P8A_shift_slider(sv), lid_chk))
        for sv in SHIFT_POSITIONS.values()
    )
    # (2) P6A 4 孔 +X Ø8 扳手通道 0 遮挡
    p6a_chk = build_P6A_stator_ring()
    p6b_chk = build_P6B_electronics_console()
    wrench_block_vol = 0.0
    for hy, hz in P6A_FLANGE_HOLES_YZ:
        ch = (
            cq.Workplane("YZ")
            .workplane(offset=138.2)
            .center(hy, hz)
            .circle(4.0)
            .extrude(80.0)
        )
        wrench_block_vol = max(wrench_block_vol, brep_intersect_vol(ch, p6a_chk), brep_intersect_vol(ch, p6b_chk))
    # (3) P6A 9 个背面轴向 Ø6.0 扳手通道 (X ∈ [178.0, 240.0]) 与 P6A/P6B/P5C/M2/P14/P14B 零干涉，
    #     且在 (163.0, R=62.5) 切穿入 Ø10.2 铁芯槽、在 (158.0, R=66.5) 为实心盲底 (>0 体积)
    p5c_chk = build_P5C_housing_rear_wall()
    m2_chk = build_M2_rotor_yoke_flywheel()
    p14_chk = build_P14_rotor_magnet_cage()
    p14b_chk = build_P14B_magnet_retainer_cap()
    core_hole_block = 0.0
    core_through_block = 0.0
    blind_min_vol = float("inf")
    for i in range(9):
        rad = math.radians(i * 40.0)
        hy = Y_OUT + 62.5 * math.cos(rad)
        hz = Z_SHAFT + 62.5 * math.sin(rad)
        probe_wrench = (
            cq.Workplane("YZ")
            .workplane(offset=178.0)
            .center(hy, hz)
            .circle(3.0)
            .extrude(62.0)
        )
        core_hole_block = max(
            core_hole_block,
            brep_intersect_vol(probe_wrench, p6a_chk),
            brep_intersect_vol(probe_wrench, p6b_chk),
            brep_intersect_vol(probe_wrench, p5c_chk),
            brep_intersect_vol(probe_wrench, m2_chk),
            brep_intersect_vol(probe_wrench, p14_chk),
            brep_intersect_vol(probe_wrench, p14b_chk),
        )
        probe_through = (
            cq.Workplane("YZ")
            .workplane(offset=162.8)
            .center(hy, hz)
            .circle(0.5)
            .extrude(0.4)
        )
        core_through_block = max(core_through_block, brep_intersect_vol(probe_through, p6a_chk))
        by = Y_OUT + 66.5 * math.cos(rad)
        bz = Z_SHAFT + 66.5 * math.sin(rad)
        probe_blind = (
            cq.Workplane("YZ")
            .workplane(offset=157.5)
            .center(by, bz)
            .circle(1.0)
            .extrude(1.0)
        )
        blind_min_vol = min(blind_min_vol, brep_intersect_vol(probe_blind, p6a_chk))
    # (4) P6B 表头槽(-Y)与进线孔(+Y)贯通且内腔可放 50×70 洞洞板与 48×29×26 电压表
    meter_probe = (
        cq.Workplane("XZ")
        .workplane(offset=-(P6B_Y[0] - 0.5))
        .center(173.0, 46.0)
        .rect(40.0, 22.0)
        .extrude(-6.0)
    )
    wire_probe = (
        cq.Workplane("XZ")
        .workplane(offset=-(P6B_Y[1] + 0.5))
        .center(X_GEN, 22.0)
        .circle(4.0)
        .extrude(6.0)
    )
    p6b_cut_block = max(brep_intersect_vol(meter_probe, p6b_chk), brep_intersect_vol(wire_probe, p6b_chk))
    cav_x = (P6B_X[1] - P6B_X[0]) - 10.0  # 70.0
    cav_y = (P6B_Y[1] - P6B_Y[0]) - 8.0   # 82.0
    cav_z = (P6B_Z[1] - P6B_Z[0]) - 6.0   # 76.0
    dfa10 = (
        p8a_rod_clear <= VOL_TOL
        and wrench_block_vol <= VOL_TOL
        and core_hole_block <= VOL_TOL
        and core_through_block <= VOL_TOL
        and blind_min_vol > 0.0
        and p6b_cut_block <= VOL_TOL
        and cav_x >= 70.0 - 1e-6
        and cav_y >= 82.0 - 1e-6
        and cav_z >= 76.0 - 1e-6
    )
    results.append((
        "DFA-10 (P8A穿槽/P6A扳手与背面90°侧顶/P6B内腔)",
        dfa10,
        f"P8A_clear={p8a_rod_clear:.4f}, wrench={wrench_block_vol:.4f}, 9cores_rear={core_hole_block:.6f}, through={core_through_block:.6f}, blind_min={blind_min_vol:.4f}, P6B_cuts={p6b_cut_block:.4f}, cav=({cav_x:.0f}×{cav_y:.0f}×{cav_z:.0f})",
    ))

    # DFA-11: 0 支撑快打真实大平面悬空面积校验 (单块共面悬空 > 30 mm^2 且 z > 2.0 mm, nz < -0.95 之和 < 150 mm^2)
    overhang_targets = [
        "P5A_housing_base",
        "P5B_housing_front_wall",
        "P5C_housing_rear_wall",
        "P6A_stator_ring",
        "P8B_shift_knob",
        "P19_M1_groove_spacers",
    ]
    max_flat_oh = 0.0
    oh_details: list[str] = []
    for tname in overhang_targets:
        m = trimesh.load_mesh(str(STL_DIR / f"{tname}.stl"))
        flat_oh = 0.0
        for f_idx, f_area in zip(m.facets, m.facets_area):
            nz = float(m.face_normals[f_idx, 2].mean())
            zc = float(m.triangles_center[f_idx, 2].mean())
            if zc > 2.0 and nz < -0.95 and float(f_area) > 30.0:
                flat_oh += float(f_area)
        tot_mask = (m.triangles_center[:, 2] > 4.0) & (m.face_normals[:, 2] < -0.7)
        tot_oh = float(m.area_faces[tot_mask].sum())
        max_flat_oh = max(max_flat_oh, flat_oh)
        oh_details.append(f"{tname.split('_')[0]}={flat_oh:.1f}(tot:{tot_oh:.1f})")
    dfa11 = max_flat_oh < 150.0
    results.append((
        "DFA-11 (0支撑大平面悬空<150mm²)",
        dfa11,
        ", ".join(oh_details),
    ))

    # DFA-12: P6A 90°侧顶与 P14 开窗无脆皮校验
    p6a_mesh = trimesh.load_mesh(str(STL_DIR / "P6A_stator_ring.stl"))
    p6a_flat_oh = 0.0
    for f_idx, f_area in zip(p6a_mesh.facets, p6a_mesh.facets_area):
        nz = float(p6a_mesh.face_normals[f_idx, 2].mean())
        zc = float(p6a_mesh.triangles_center[f_idx, 2].mean())
        if zc > 2.0 and nz < -0.95 and float(f_area) > 30.0:
            p6a_flat_oh += float(f_area)
    p14_solids = len(p14_chk.val().Solids())
    p14_mesh = trimesh.load_mesh(str(STL_DIR / "P14_rotor_magnet_cage.stl"))
    p14_probe_outer = (
        cq.Workplane("YZ")
        .workplane(offset=X_GEN - 0.5)
        .center(Y_OUT + 33.5, Z_SHAFT)
        .circle(0.2)
        .extrude(1.0)
    )
    p14_outer_skin_vol = brep_intersect_vol(p14_probe_outer, p14_chk)
    r_rib_root = 28.5
    p14_rib_root = 2.0 * r_rib_root * math.sin(math.radians(15.0) - math.asin((P14_SLOT_SIZE[1] / 2.0) / r_rib_root))
    p14_front_rim = (X_GEN - P14_SLOT_SIZE[0] / 2.0) - P14_X[0]
    p14_m3_wall = P14B_HOLE_R * math.sin(math.radians(15.0)) - (P14_SLOT_SIZE[1] / 2.0) - 1.4
    dfa12 = (
        blind_min_vol > 0.0
        and p6a_flat_oh <= 1e-6
        and p14_solids == 1
        and p14_mesh.is_watertight
        and p14_outer_skin_vol <= VOL_TOL
        and p14_rib_root >= 4.5
        and p14_front_rim >= 1.80 - 1e-6
        and p14_m3_wall >= 1.40
    )
    results.append((
        "DFA-12 (P6A 90°侧顶与P14开窗无脆皮)",
        dfa12,
        f"blind={blind_min_vol:.2f}>0, P6A_oh={p6a_flat_oh:.1f}, P14_solids={p14_solids}, skin_vol={p14_outer_skin_vol:.6f}, rib={p14_rib_root:.2f}>=4.5, rim={p14_front_rim:.2f}>=1.80, m3_wall={p14_m3_wall:.2f}>=1.40",
    ))

    all_ok = all(ok for _, ok, _ in results)
    lines = [f"  [{('PASS' if ok else 'FAIL')}] {name:<26s} | {desc}" for name, ok, desc in results]
    return all_ok, lines


# ==============================================================================
# Matplotlib 渲染三张检查图
# ==============================================================================

def _cq_to_tris(wp: cq.Workplane, tol: float = 0.8):
    verts, tris = wp.val().tessellate(tol)
    v_arr = np.array([[v.x, v.y, v.z] for v in verts])
    t_arr = np.array(tris)
    return v_arr[t_arr]


def render_assembly_iso() -> None:
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
    plt.rcParams["axes.unicode_minus"] = False

    fig = plt.figure(figsize=(12, 9), dpi=150)
    ax = fig.add_subplot(111, projection="3d")
    ax.set_facecolor("#F7F9FC")

    p15_all = cq.Workplane("XY").newObject(
        [cq.Compound.makeCompound([build_P15_coil_bobbin(i * (360.0 / GEN_NUM_SLOTS)).val() for i in range(GEN_NUM_SLOTS)])]
    )
    items = [
        (build_P5A_housing_base(), "#4A5568", 0.25, 1.2),
        (build_P5B_housing_front_wall(), "#2D3748", 0.25, 1.2),
        (build_P5C_housing_rear_wall(), "#2D3748", 0.25, 1.2),
        (build_REF_acrylic_lid(), "#90CDF4", 0.15, 1.5),
        (build_REF_acrylic_left(), "#90CDF4", 0.15, 1.5),
        (build_REF_acrylic_right(), "#90CDF4", 0.15, 1.5),
        (build_P6A_stator_ring(), "#2B6CB0", 0.30, 1.2),
        (build_P6B_electronics_console(), "#3182CE", 0.35, 1.2),
        (build_P1_gear_Z64_input(), "#DD6B20", 0.85, 0.8),
        (build_P2_gear_Z17_stage1(), "#38A169", 0.85, 0.8),
        (build_P3_triple_sliding_cluster(0.0), "#E53E3E", 0.85, 0.8),
        (build_P4_output_gear_cluster(), "#319795", 0.85, 0.8),
        (build_P19_M1_groove_spacers(), "#68D391", 0.90, 0.8),
        (build_M2_rotor_yoke_flywheel(), "#718096", 0.90, 0.8),
        (build_P14_rotor_magnet_cage(), "#ED8936", 0.75, 0.8),
        (build_P14B_magnet_retainer_cap(), "#C05621", 0.85, 0.8),
        (build_P17_detent_bar(), "#B83280", 0.90, 0.8),
        (build_REF_magnets(), "#CBD5E0", 0.95, 0.8),
        (build_REF_stator_cores(), "#2D3748", 0.95, 0.8),
        (p15_all, "#ECC94B", 0.85, 0.8),
        (build_M3_shift_fork(0.0), "#D69E2E", 0.95, 0.8),
        (build_P7_shift_gate_top_rail(), "#805AD5", 0.75, 0.8),
        (build_P8A_shift_slider(0.0), "#D53F8C", 0.90, 0.8),
        (build_P8B_shift_knob(0.0), "#B83280", 0.95, 0.8),
    ]

    for wp, color, alpha, tol in items:
        polys = _cq_to_tris(wp, tol=tol)
        # 抽样最多 12000 个三角面保证渲染流畅且不缺面
        if len(polys) > 12000:
            step = max(1, len(polys) // 12000)
            polys = polys[::step]
        coll = Poly3DCollection(polys, facecolors=color, alpha=alpha, edgecolors="none")
        ax.add_collection3d(coll)

    ax.set_xlim(-45, 220)
    ax.set_ylim(-165, 130)
    ax.set_zlim(0, 200)
    ax.set_box_aspect((265, 295, 200))
    ax.view_init(elev=25, azim=-45)
    ax.set_xlabel("X 轴向 (mm)")
    ax.set_ylabel("Y 横向 (mm)")
    ax.set_zlabel("Z 高度 (mm)")
    ax.set_title("手摇两级变速发电机总装三维等轴测视图 (1挡 s=0)", fontsize=13, fontweight="bold")
    plt.tight_layout()
    plt.savefig(str(IMG_DIR / "assembly_iso.png"), dpi=150)
    plt.close(fig)


def _draw_top_cutaway_ax(ax, shift_s: float, title: str, show_housing: bool = True) -> None:
    if show_housing:
        # 箱体轮廓
        ax.add_patch(
            patches.Rectangle(
                (HOUSING_X[0], HOUSING_Y[0]),
                HOUSING_X[1] - HOUSING_X[0],
                HOUSING_Y[1] - HOUSING_Y[0],
                fill=False,
                edgecolor="#2D3748",
                lw=2.0,
                label="P5 主箱体",
            )
        )
        # M2 导磁背铁飞轮（纯圆柱 Ø56×24，无台肩）
        ax.add_patch(
            patches.Rectangle(
                (M2_DRUM_X[0], Y_OUT - M2_DRUM_OD / 2),
                M2_DRUM_X[1] - M2_DRUM_X[0],
                M2_DRUM_OD,
                facecolor="#A0AEC0",
                edgecolor="#4A5568",
                alpha=0.8,
                label="M2 导磁背铁飞轮",
            )
        )
        # P14 转子保持架外包络
        ax.add_patch(
            patches.Rectangle(
                (P14_X[0], Y_OUT - P14_OD / 2),
                P14_X[1] - P14_X[0],
                P14_OD,
                fill=False,
                edgecolor="#ED8936",
                lw=1.8,
                label="P14 转子磁铁保持架",
            )
        )
        # P6A 定子外环与 P6B 电控盒包络
        ax.add_patch(
            patches.Rectangle(
                (P6_STATOR_X[0], Y_OUT - P6_STATOR_R_OUT),
                P6_STATOR_X[1] - P6_STATOR_X[0],
                P6_STATOR_R_OUT * 2.0,
                fill=False,
                edgecolor="#2B6CB0",
                lw=1.8,
                label="P6A 定子外环",
            )
        )
        ax.add_patch(
            patches.Rectangle(
                (P6B_X[0], P6B_Y[0]),
                P6B_X[1] - P6B_X[0],
                P6B_Y[1] - P6B_Y[0],
                fill=False,
                edgecolor="#3182CE",
                lw=1.8,
                label="P6B 电控数显盒",
            )
        )

    # 三轴中心线
    for y_ax, lbl in [(Y_IN, "输入轴"), (Y_MID, "中间轴"), (Y_OUT, "输出轴")]:
        ax.axhline(y_ax, color="#A0AEC0", ls="-.", lw=0.8)
        if show_housing:
            ax.text(-10, y_ax + 4, lbl, fontsize=8, color="#4A5568")

    # 一级齿轮 P1 / P2
    for z_t, y_c, col in [(Z1, Y_IN, "#DD6B20"), (Z2, Y_MID, "#38A169")]:
        da = gear_tip_diameter(z_t)
        ax.add_patch(
            patches.Rectangle(
                (X1_CENTER - B1 / 2, y_c - da / 2),
                B1,
                da,
                facecolor=col,
                edgecolor="#1A202C",
                alpha=0.8,
            )
        )

    # P3 三联滑移齿轮
    for z_t, xc0 in zip(P3_TEETH, P3_CENTERS_S0):
        da = gear_tip_diameter(z_t)
        ax.add_patch(
            patches.Rectangle(
                (xc0 + shift_s - B2 / 2, Y_MID - da / 2),
                B2,
                da,
                facecolor="#E53E3E",
                edgecolor="#1A202C",
                alpha=0.75,
            )
        )

    # M3 拨叉位置
    gx0 = P3_GROOVE_X_S0[0] + shift_s + 6.0
    ax.add_patch(
        patches.Rectangle(
            (gx0, Y_MID - 26.0),
            4.0,
            52.0,
            facecolor="#D69E2E",
            edgecolor="#744210",
            alpha=0.9,
        )
    )

    # P4 输出轴三联齿轮
    for z_t, xc in zip(P4_TEETH, P4_CENTERS):
        da = gear_tip_diameter(z_t)
        ax.add_patch(
            patches.Rectangle(
                (xc - B2 / 2, Y_OUT - da / 2),
                B2,
                da,
                facecolor="#319795",
                edgecolor="#1A202C",
                alpha=0.75,
            )
        )

    ax.set_title(title, fontsize=10, fontweight="bold")
    ax.set_aspect("equal")
    ax.grid(True, linestyle=":", alpha=0.5)


def render_top_cutaway() -> None:
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
    plt.rcParams["axes.unicode_minus"] = False

    fig, ax = plt.subplots(figsize=(13, 8), dpi=150)
    _draw_top_cutaway_ax(ax, 0.0, "主变速箱水平剖面图 (Z = 82.0 mm 轴心平面，1 挡 s = 0)", show_housing=True)
    ax.set_xlim(-25, 260)
    ax.set_ylim(-170, 130)
    ax.set_xlabel("X 轴向坐标 (mm)")
    ax.set_ylabel("Y 横向坐标 (mm)")
    plt.tight_layout()
    plt.savefig(str(IMG_DIR / "assembly_top_cutaway.png"), dpi=150)
    plt.close(fig)


def render_gears_4positions() -> None:
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
    plt.rcParams["axes.unicode_minus"] = False

    fig, axes = plt.subplots(2, 2, figsize=(14, 10), dpi=150)
    titles = {
        "1": "1 挡 (s = 0 mm): P3[35T] <-> P4[35T]",
        "2": "2 挡 (s = 13 mm): P3[46T] <-> P4[24T]",
        "3": "3 挡 (s = 26 mm): P3[53T] <-> P4[17T]",
        "N": "N 空挡 (s = 39 mm): 全脱开无啮合",
    }
    for ax, (g_name, s_val) in zip(axes.flat, SHIFT_POSITIONS.items()):
        _draw_top_cutaway_ax(ax, s_val, titles[g_name], show_housing=False)
        ax.set_xlim(0, 125)
        ax.set_ylim(-95, 115)
        ax.set_xlabel("X (mm)")
        ax.set_ylabel("Y (mm)")

    fig.suptitle("四挡位滑移齿轮 P3 与输出齿轮 P4 / 拨叉 M3 轴向啮合位置校验", fontsize=13, fontweight="bold")
    plt.tight_layout()
    plt.savefig(str(IMG_DIR / "gears_4positions.png"), dpi=150)
    plt.close(fig)


def main() -> int:
    t0 = time.perf_counter()
    print("=== [1/3] Checking STL watertightness & Bambu H2D Pro bounding boxes ===")
    stl_ok, stl_lines = check_stl_watertight_and_bbox()
    for ln in stl_lines:
        print(ln)

    print("\n=== [2/3] Checking OpenCASCADE B-Rep interference volumes (1/2/3/N) ===")
    brep_ok, brep_lines = check_brep_interferences()
    for ln in brep_lines:
        print(ln)
    print(f"  Total B-Rep checks = {len(brep_lines)}")

    print("\n=== [3/4] Checking v1.4.2 DFA Assertions (DFA-1 ~ DFA-12) ===")
    dfa_ok, dfa_lines = check_dfa_assertions()
    for ln in dfa_lines:
        print(ln)

    print("\n=== [4/4] Rendering 3 verification images ===")
    render_assembly_iso()
    render_top_cutaway()
    render_gears_4positions()

    elapsed = time.perf_counter() - t0
    print(f"\nVerification finished in {elapsed:.1f}s | STL_OK={stl_ok} | BREP_OK={brep_ok} | DFA_OK={dfa_ok}")
    sys.stdout.flush()
    os._exit(0 if (stl_ok and brep_ok and dfa_ok) else 1)


if __name__ == "__main__":
    main()
