"""
总装导出、STL/3MF 3D 打印打包、ezdxf 金属件二维工程图与工程蓝图渲染。
所有尺寸与公差直接从 cad.params 导入。
"""

from __future__ import annotations

import math
import os
import sys
import time
from pathlib import Path

import cadquery as cq
import ezdxf
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import numpy as np
import trimesh

from cad.params import (
    A1,
    A2,
    BASE_THICKNESS,
    BEARING_6000_W,
    BEARING_BORE_AL,
    BEARING_FRONT_X,
    BEARING_REAR_X,
    FORK_INNER_DIA,
    FORK_THICKNESS,
    GEN_NUM_SLOTS,
    HOUSING_Z,
    L_INNER,
    M2_BORE_ID,
    M2_BORE_SINGLE_D_H,
    M2_DRUM_OD,
    M2_DRUM_W,
    M2_DRUM_X,
    P3_GROOVE_CENTER_S0,
    P17_PIN_HOLE_DIA,
    P17_PIN_YZ,
    PLATE_FRONT_AL_X,
    PLATE_REAR_AL_X,
    ROD_DIA,
    S_MID_FLAT_DIA,
    S_MID_FLAT_X,
    S_MID_GROOVE_DIA,
    S_MID_GROOVE_W,
    S_MID_GROOVE_X0S,
    S_MID_MID_X,
    S_MID_REAR_DIA,
    S_MID_ROUND_X,
    S_MID_SINGLE_D_H,
    SHAFT_DIA_STD,
    Y_IN,
    Y_MID,
    Y_OUT,
    Y_ROD,
    Z_ROD,
    Z_SHAFT,
)
from cad.parts_metal import (
    PLATE_M4_HOLES_YZ,
    PLATE_Y_MAX,
    PLATE_Y_MIN,
    PLATE_Z_MAX,
    PLATE_Z_MIN,
    build_M1_intermediate_sliding_shaft,
    build_M2_rotor_yoke_flywheel,
    build_M3_shift_fork,
    build_M4_bearing_plate_front,
    build_M4_bearing_plate_rear,
    build_REF_acrylic_left,
    build_REF_acrylic_lid,
    build_REF_acrylic_right,
    build_REF_bearings,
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
    build_P10_tolerance_test_jig,
    build_P11_shift_fork_printed,
    build_P12_bearing_plate_front_printed,
    build_P13_bearing_plate_rear_printed,
    build_P14_rotor_magnet_cage,
    build_P14B_magnet_retainer_cap,
    build_P15_coil_bobbin,
    build_P16_winding_jig,
    build_P17_detent_bar,
    build_P19_M1_groove_spacers,
    orient_for_print,
)

ROOT = Path(__file__).resolve().parent.parent
STEP_DIR = ROOT / "output" / "step"
STL_DIR = ROOT / "output" / "stl"
THREEMF_DIR = ROOT / "output" / "3mf"
DXF_DIR = ROOT / "output" / "dxf"
IMG_DIR = ROOT / "docs" / "images"

for d in (STEP_DIR, STL_DIR, THREEMF_DIR, DXF_DIR, IMG_DIR):
    d.mkdir(parents=True, exist_ok=True)


def cleanup_legacy_outputs() -> None:
    """清理旧版方案残余文件（含 v1.0.0 单体 P5/P6）。"""
    legacy_files = [
        STEP_DIR / "REF_XD3420_motor.step",
        STEP_DIR / "REF_coupling.step",
        STEP_DIR / "P6_rear_generator_cradle.step",
        STL_DIR / "P6_rear_generator_cradle.stl",
        STEP_DIR / "M2_inertia_flywheel.step",
        STEP_DIR / "P5_main_housing.step",
        STL_DIR / "P5_main_housing.stl",
        STEP_DIR / "P6_stator_housing_and_console.step",
        STL_DIR / "P6_stator_housing_and_console.stl",
        IMG_DIR / "parts" / "P5_main_housing.png",
        IMG_DIR / "parts" / "P6_stator_housing_and_console.png",
        STEP_DIR / "M1B_rear_bushing.step",
        STEP_DIR / "P18_M1_rear_bushing.step",
        STL_DIR / "P18_M1_rear_bushing.stl",
        DXF_DIR / "M1B_bushing.dxf",
        ROOT / "output" / "drawings" / "M1B_后端过渡衬套.pdf",
        IMG_DIR / "drawings" / "M1B_bushing.png",
        IMG_DIR / "parts" / "M1B_rear_bushing.png",
        IMG_DIR / "parts" / "P18_M1_rear_bushing.png",
        STEP_DIR / "P5A_housing_u_body.step",
        STL_DIR / "P5A_housing_u_body.stl",
        IMG_DIR / "parts" / "P5A_housing_u_body.png",
        STEP_DIR / "P8_shift_slider_and_lever.step",
        STL_DIR / "P8_shift_slider_and_lever.stl",
        IMG_DIR / "parts" / "P8_shift_slider_and_lever.png",
    ]
    for p in legacy_files:
        if p.exists():
            p.unlink()


def export_all_step_and_stl() -> dict[str, cq.Workplane]:
    """构建全部零件，导出 STEP、STL，打包 3MF，并导出 FULL_ASSEMBLY.step。"""
    cleanup_legacy_outputs()

    metal_parts = {
        "M1_intermediate_sliding_shaft": build_M1_intermediate_sliding_shaft(),
        "M2_rotor_yoke_flywheel": build_M2_rotor_yoke_flywheel(),
        "M3_shift_fork": build_M3_shift_fork(0.0),
        "M4_bearing_plate_front": build_M4_bearing_plate_front(),
        "M4_bearing_plate_rear": build_M4_bearing_plate_rear(),
    }
    ref_parts = {
        "REF_input_shaft": build_REF_input_shaft(),
        "REF_output_shaft": build_REF_output_shaft(),
        "REF_shift_rod": build_REF_shift_rod(),
        "REF_bearings": build_REF_bearings(),
        "REF_acrylic_lid": build_REF_acrylic_lid(),
        "REF_acrylic_left": build_REF_acrylic_left(),
        "REF_acrylic_right": build_REF_acrylic_right(),
        "REF_magnets": build_REF_magnets(),
        "REF_stator_cores": build_REF_stator_cores(),
    }
    printed_parts = {
        "P1_gear_Z64_input": build_P1_gear_Z64_input(),
        "P2_gear_Z17_stage1": build_P2_gear_Z17_stage1(),
        "P3_triple_sliding_cluster": build_P3_triple_sliding_cluster(0.0),
        "P4_output_gear_cluster": build_P4_output_gear_cluster(),
        "P5A_housing_base": build_P5A_housing_base(),
        "P5B_housing_front_wall": build_P5B_housing_front_wall(),
        "P5C_housing_rear_wall": build_P5C_housing_rear_wall(),
        "P6A_stator_ring": build_P6A_stator_ring(),
        "P6B_electronics_console": build_P6B_electronics_console(),
        "P7_shift_gate_top_rail": build_P7_shift_gate_top_rail(),
        "P8A_shift_slider": build_P8A_shift_slider(0.0),
        "P8B_shift_knob": build_P8B_shift_knob(0.0),
        "P9_crank_arm": build_P9_crank_arm(),
        "P9_crank_handle": build_P9_crank_handle(),
        "P10_tolerance_test_jig": build_P10_tolerance_test_jig(),
        "P11_shift_fork_printed": build_P11_shift_fork_printed(0.0),
        "P12_bearing_plate_front_printed": build_P12_bearing_plate_front_printed(),
        "P13_bearing_plate_rear_printed": build_P13_bearing_plate_rear_printed(),
        "P14_rotor_magnet_cage": build_P14_rotor_magnet_cage(),
        "P14B_magnet_retainer_cap": build_P14B_magnet_retainer_cap(),
        "P15_coil_bobbin": build_P15_coil_bobbin(),
        "P16_winding_jig": build_P16_winding_jig(),
        "P17_detent_bar": build_P17_detent_bar(),
        "P19_M1_groove_spacers": build_P19_M1_groove_spacers(),
    }

    all_parts: dict[str, cq.Workplane] = {}
    all_parts.update(metal_parts)
    all_parts.update(ref_parts)
    all_parts.update(printed_parts)

    # 1. 导出独立 STEP
    for name, wp in all_parts.items():
        cq.exporters.export(wp, str(STEP_DIR / f"{name}.step"))

    # 2. 导出总装 FULL_ASSEMBLY.step（不含 P10 公差校准卡与 P16 绕线工装，含 9 个定位后的 P15 线轴）
    assy = cq.Assembly(name="hand_crank_gearbox_v1")
    color_map = {
        "M": cq.Color(0.75, 0.78, 0.82, 1.0),
        "R": cq.Color(0.45, 0.50, 0.55, 0.6),
        "P": cq.Color(0.18, 0.52, 0.85, 1.0),
    }
    for name, wp in all_parts.items():
        if name in ("P10_tolerance_test_jig", "P15_coil_bobbin", "P16_winding_jig"):
            continue
        col = color_map.get(name[0], cq.Color(0.5, 0.5, 0.5, 1.0))
        if name in ("P5A_housing_base", "P5B_housing_front_wall", "P5C_housing_rear_wall"):
            col = cq.Color(0.22, 0.25, 0.28, 0.85)
        elif name in ("REF_acrylic_lid", "REF_acrylic_left", "REF_acrylic_right"):
            col = cq.Color(0.70, 0.88, 0.96, 0.35)
        elif name in ("P6A_stator_ring", "P6B_electronics_console"):
            col = cq.Color(0.16, 0.44, 0.72, 0.85)
        elif name in ("P1_gear_Z64_input", "P3_triple_sliding_cluster"):
            col = cq.Color(0.90, 0.45, 0.15, 1.0)
        elif name in ("P2_gear_Z17_stage1", "P4_output_gear_cluster"):
            col = cq.Color(0.15, 0.65, 0.45, 1.0)
        elif name in ("P14_rotor_magnet_cage", "P14B_magnet_retainer_cap"):
            col = cq.Color(0.85, 0.35, 0.20, 1.0)
        elif name == "P17_detent_bar":
            col = cq.Color(0.84, 0.25, 0.55, 1.0)
        elif name == "REF_magnets":
            col = cq.Color(0.82, 0.85, 0.90, 1.0)
        elif name == "REF_stator_cores":
            col = cq.Color(0.35, 0.38, 0.42, 1.0)
        assy.add(wp, name=name, color=col)

    for i in range(GEN_NUM_SLOTS):
        ang_deg = i * (360.0 / GEN_NUM_SLOTS)
        bobbin_i = build_P15_coil_bobbin(angle_deg=ang_deg)
        assy.add(bobbin_i, name=f"P15_coil_bobbin_{i}", color=cq.Color(0.95, 0.72, 0.20, 1.0))

    assy.save(str(STEP_DIR / "FULL_ASSEMBLY.step"))

    # 3. 导出所有打印件 STL（按最佳免支撑打印朝向摆正）并打包为 3MF
    scene = trimesh.Scene()
    cursor_x = 0.0
    cursor_y = 0.0
    row_max_y = 0.0
    plate_max_x = 290.0
    gap = 10.0

    for name, wp in printed_parts.items():
        oriented = orient_for_print(name, wp)
        stl_path = STL_DIR / f"{name}.stl"
        cq.exporters.export(oriented, str(stl_path), tolerance=0.05, angularTolerance=0.1)

        mesh = trimesh.load_mesh(str(stl_path))
        ext = mesh.extents
        if cursor_x + ext[0] > plate_max_x and cursor_x > 0:
            cursor_x = 0.0
            cursor_y += row_max_y + gap
            row_max_y = 0.0
        tf = np.eye(4)
        tf[0, 3] = cursor_x - mesh.bounds[0, 0]
        tf[1, 3] = cursor_y - mesh.bounds[0, 1]
        tf[2, 3] = -mesh.bounds[0, 2]
        scene.add_geometry(mesh, node_name=name, transform=tf)
        cursor_x += ext[0] + gap
        row_max_y = max(row_max_y, ext[1])

    scene.export(str(THREEMF_DIR / "bambu_h2d_pro_all_printed.3mf"))
    return all_parts


# ==============================================================================
# ezdxf 金属件二维工程图生成
# ==============================================================================

def _setup_dxf_doc() -> tuple[ezdxf.document.Drawing, ezdxf.layouts.Modelspace]:
    doc = ezdxf.new("R2010")
    doc.units = ezdxf.units.MM
    for lname, color in [("OUTLINE", 7), ("CENTER", 1), ("DIM", 3), ("TEXT", 2)]:
        if lname not in doc.layers:
            doc.layers.add(lname, color=color)
    return doc, doc.modelspace()


def _add_dxf_text(msp, text: str, pos: tuple[float, float], height: float = 3.5, layer: str = "TEXT"):
    msp.add_text(text, height=height, dxfattribs={"layer": layer}).set_placement(pos)


def export_metal_dxf_drawings() -> None:
    # 1. M1_shaft.dxf (主视图：X ∈ [-8, 128] 对齐到 0..136 + 右侧单 D 断面图)
    doc, msp = _setup_dxf_doc()
    x_off = 8.0  # 将 X=-8 平移至 X=0
    r16 = S_MID_FLAT_DIA / 2.0
    hf = S_MID_SINGLE_D_H - r16
    segs = [
        (0.0, S_MID_ROUND_X[0] + x_off, -SHAFT_DIA_STD / 2.0, SHAFT_DIA_STD / 2.0),
        (S_MID_ROUND_X[0] + x_off, S_MID_ROUND_X[1] + x_off, -r16, r16),
        (S_MID_FLAT_X[0] + x_off, S_MID_FLAT_X[1] + x_off, -r16, hf),
        (S_MID_FLAT_X[1] + x_off, 128.0 + x_off, -S_MID_REAR_DIA / 2.0, S_MID_REAR_DIA / 2.0),
    ]
    for x0, x1, y_bot, y_top in segs:
        msp.add_lwpolyline([(x0, y_bot), (x1, y_bot), (x1, y_top), (x0, y_top), (x0, y_bot)], dxfattribs={"layer": "OUTLINE"})
    msp.add_line((-5.0, 0.0), (141.0, 0.0), dxfattribs={"layer": "CENTER"})
    # 右侧单 D 断面图 (中心在 X=165, Y=0)
    cx = 165.0
    ang = math.degrees(math.asin(hf / r16))
    msp.add_arc((cx, 0.0), r16, (180.0 - ang) % 360.0, (360.0 + ang) % 360.0, dxfattribs={"layer": "OUTLINE"})
    dx = math.sqrt(r16**2 - hf**2)
    msp.add_line((cx - dx, hf), (cx + dx, hf), dxfattribs={"layer": "OUTLINE"})
    _add_dxf_text(
        msp,
        f"M1 中间滑移轴 (45钢调质) 总长 136.0 mm | 前端 Ø{SHAFT_DIA_STD:.0f} g6 | 中左纯圆 Ø{S_MID_FLAT_DIA:.0f} | 中右单D {S_MID_SINGLE_D_H:.1f} / Ø{S_MID_FLAT_DIA:.0f} | 后端 Ø{S_MID_REAR_DIA:.0f} | 2×槽宽{S_MID_GROOVE_W:.1f}",
        (0.0, 18.0),
    )
    doc.saveas(str(DXF_DIR / "M1_shaft.dxf"))

    # 2. M2_flywheel.dxf (正视图 + 全剖侧视图：Ø56×24 纯圆柱导磁背铁鼓 + 线切割单 D 孔)
    doc, msp = _setup_dxf_doc()
    msp.add_circle((0.0, 0.0), M2_DRUM_OD / 2.0, dxfattribs={"layer": "OUTLINE"})
    r_b = M2_BORE_ID / 2.0
    yf_b = M2_BORE_SINGLE_D_H - r_b
    ang_b = math.degrees(math.asin(yf_b / r_b))
    dx_b = math.sqrt(r_b**2 - yf_b**2)
    msp.add_arc((0.0, 0.0), r_b, (180.0 - ang_b) % 360.0, (360.0 + ang_b) % 360.0, dxfattribs={"layer": "OUTLINE"})
    msp.add_line((-dx_b, yf_b), (dx_b, yf_b), dxfattribs={"layer": "OUTLINE"})
    msp.add_line((-34.0, 0.0), (34.0, 0.0), dxfattribs={"layer": "CENTER"})
    msp.add_line((0.0, -34.0), (0.0, 34.0), dxfattribs={"layer": "CENTER"})
    # 侧视图 (X 对齐到 55..79，Ø56×24 纯圆柱)
    x_dr0 = 55.0
    x_dr1 = x_dr0 + M2_DRUM_W
    r_dr = M2_DRUM_OD / 2.0
    msp.add_lwpolyline([(x_dr0, -r_dr), (x_dr1, -r_dr), (x_dr1, r_dr), (x_dr0, r_dr), (x_dr0, -r_dr)], dxfattribs={"layer": "OUTLINE"})
    msp.add_line((x_dr0, yf_b), (x_dr1, yf_b), dxfattribs={"layer": "CENTER"})
    msp.add_line((x_dr0, -r_b), (x_dr1, -r_b), dxfattribs={"layer": "CENTER"})
    _add_dxf_text(
        msp,
        f"M2 导磁背铁飞轮 (45钢) Ø{M2_DRUM_OD:.0f}×{M2_DRUM_W:.0f} | 线切割单D孔 Ø{M2_BORE_ID:.2f} / 单D 8.55",
        (-34.0, 38.0),
    )
    doc.saveas(str(DXF_DIR / "M2_flywheel.dxf"))

    # 3. M3_shift_fork.dxf (线切割外轮廓)
    doc, msp = _setup_dxf_doc()
    r_in = FORK_INNER_DIA / 2.0
    r_out = 26.0
    msp.add_arc((0.0, 0.0), r_out, 0.0, 180.0, dxfattribs={"layer": "OUTLINE"})
    msp.add_arc((0.0, 0.0), r_in, 0.0, 180.0, dxfattribs={"layer": "OUTLINE"})
    msp.add_lwpolyline([(-r_out, 0.0), (-r_out, -4.0), (-r_in, -4.0), (-r_in, 0.0)], dxfattribs={"layer": "OUTLINE"})
    msp.add_lwpolyline([(r_in, 0.0), (r_in, -4.0), (r_out, -4.0), (r_out, 0.0)], dxfattribs={"layer": "OUTLINE"})
    msp.add_lwpolyline([(-8.0, 24.5), (-8.0, 50.0), (-13.0, 50.0), (-13.0, 57.0), (13.0, 57.0), (13.0, 50.0), (8.0, 50.0), (8.0, 24.5)], dxfattribs={"layer": "OUTLINE"})
    for hx in (-8.0, 8.0):
        msp.add_circle((hx, 53.5), 1.6, dxfattribs={"layer": "OUTLINE"})
    _add_dxf_text(msp, f"M3 U形拨叉 (45钢线切割 厚度 {FORK_THICKNESS:.1f} mm) | 叉口 Ø{FORK_INNER_DIA:.1f} (+0.1/0) | 2×Ø3.2", (-35.0, 64.0))
    doc.saveas(str(DXF_DIR / "M3_shift_fork.dxf"))

    # 4. M4_bearing_plates.dxf (6061 铝基准板)
    doc, msp = _setup_dxf_doc()
    wy = PLATE_Y_MAX - PLATE_Y_MIN
    wz = PLATE_Z_MAX - PLATE_Z_MIN
    msp.add_lwpolyline(
        [(PLATE_Y_MIN, PLATE_Z_MIN), (PLATE_Y_MAX, PLATE_Z_MIN), (PLATE_Y_MAX, PLATE_Z_MAX), (PLATE_Y_MIN, PLATE_Z_MAX), (PLATE_Y_MIN, PLATE_Z_MIN)],
        dxfattribs={"layer": "OUTLINE"},
    )
    for y_ax in (Y_IN, Y_MID, Y_OUT):
        msp.add_circle((y_ax, Z_SHAFT), BEARING_BORE_AL / 2.0, dxfattribs={"layer": "OUTLINE"})
    msp.add_circle((Y_ROD, Z_ROD), (ROD_DIA + 0.05) / 2.0, dxfattribs={"layer": "OUTLINE"})
    msp.add_circle((P17_PIN_YZ[0], P17_PIN_YZ[1]), P17_PIN_HOLE_DIA / 2.0, dxfattribs={"layer": "OUTLINE"})
    for hy, hz in PLATE_M4_HOLES_YZ:
        msp.add_circle((hy, hz), 4.3 / 2.0, dxfattribs={"layer": "OUTLINE"})
    _add_dxf_text(
        msp,
        f"M4 前/后 6061 铝基准板 (厚 4.0 mm, 共 2 件) | 外形 {wy:.0f}×{wz:.0f} | 中心距 A1={A1:.1f}, A2={A2:.1f} | 3×Ø{BEARING_BORE_AL:.2f} H7",
        (PLATE_Y_MIN, PLATE_Z_MAX + 6.0),
    )
    doc.saveas(str(DXF_DIR / "M4_bearing_plates.dxf"))


def render_metal_blueprint_png() -> None:
    """使用 matplotlib 渲染 4 件金属件带尺寸/公差/中心距标注的工程蓝图预览。"""
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
    plt.rcParams["axes.unicode_minus"] = False

    fig, axes = plt.subplots(2, 2, figsize=(16, 11), dpi=160)
    fig.patch.set_facecolor("#0B1F3A")

    def style_ax(ax, title: str):
        ax.set_facecolor("#0F294A")
        ax.set_title(title, color="#FFFFFF", fontsize=12, fontweight="bold", pad=10)
        ax.set_aspect("equal")
        ax.tick_params(colors="#8FB3D9", labelsize=8)
        for sp in ax.spines.values():
            sp.set_color("#356196")
        ax.grid(True, color="#1D416E", linestyle=":", linewidth=0.6)

    # 1. M1 中间滑移轴 (4段阶梯 + 2道宽3.2mm槽)
    ax = axes[0, 0]
    style_ax(ax, "M1 中间滑移轴 (45钢调质) — 总长 136.0 mm (无需衬套)")
    r16 = S_MID_FLAT_DIA / 2.0
    hf_d = S_MID_SINGLE_D_H - r16
    for x0, x1, y_bot, y_top in [
        (-8, S_MID_ROUND_X[0], -SHAFT_DIA_STD / 2.0, SHAFT_DIA_STD / 2.0),
        (S_MID_ROUND_X[0], S_MID_ROUND_X[1], -r16, r16),
        (S_MID_FLAT_X[0], S_MID_FLAT_X[1], -r16, hf_d),
        (S_MID_FLAT_X[1], 128, -S_MID_REAR_DIA / 2.0, S_MID_REAR_DIA / 2.0),
    ]:
        ax.add_patch(patches.Rectangle((x0, y_bot), x1 - x0, y_top - y_bot, fill=False, edgecolor="#E6F1FF", lw=1.6))
    for gx0 in S_MID_GROOVE_X0S:
        ax.add_patch(patches.Rectangle((gx0, -S_MID_GROOVE_DIA / 2), S_MID_GROOVE_W, S_MID_GROOVE_DIA, fill=False, edgecolor="#FFD166", lw=1.0))
    ax.axhline(0, color="#FF6B6B", ls="-.", lw=0.8)
    ax.annotate("前端 Ø10 g6 (2槽宽3.2)", xy=(6, 5), xytext=(-10, 12), color="#FFD166", fontsize=8.5, arrowprops=dict(arrowstyle="->", color="#FFD166"))
    ax.annotate(f"中左纯圆 Ø{S_MID_FLAT_DIA:.0f}", xy=(41, S_MID_FLAT_DIA / 2.0), xytext=(22, 14), color="#9EE493", fontsize=8.5, arrowprops=dict(arrowstyle="->", color="#9EE493"))
    ax.annotate(f"中右单D Ø{S_MID_FLAT_DIA:.0f}/{S_MID_SINGLE_D_H:.0f}", xy=(86, hf_d), xytext=(68, 14), color="#FFD166", fontsize=8.5, arrowprops=dict(arrowstyle="->", color="#FFD166"))
    ax.annotate(f"后端 Ø{S_MID_REAR_DIA:.0f} 直进轴承", xy=(121, -S_MID_REAR_DIA / 2.0), xytext=(88, -16), color="#9EE493", fontsize=8.5, arrowprops=dict(arrowstyle="->", color="#9EE493"))
    ax.set_xlim(-18, 138)
    ax.set_ylim(-20, 22)

    # 2. M2 导磁背铁飞轮
    ax = axes[0, 1]
    style_ax(ax, f"M2 导磁背铁飞轮 (45钢) — Ø{M2_DRUM_OD:.0f}×{M2_DRUM_W:.0f} 线切割单D孔")
    ax.add_patch(patches.Circle((0, 0), M2_DRUM_OD / 2.0, fill=False, edgecolor="#E6F1FF", ls="-", lw=1.5))
    r_b = M2_BORE_ID / 2.0
    yf_b = M2_BORE_SINGLE_D_H - r_b
    ang_b = math.degrees(math.asin(yf_b / r_b))
    dx_b = math.sqrt(r_b**2 - yf_b**2)
    ax.add_patch(patches.Arc((0, 0), 2 * r_b, 2 * r_b, theta1=180.0 - ang_b, theta2=360.0 + ang_b, edgecolor="#7CC6FE", lw=1.5))
    ax.plot([-dx_b, dx_b], [yf_b, yf_b], color="#7CC6FE", lw=1.5)
    ax.axhline(0, color="#FF6B6B", ls="-.", lw=0.8)
    ax.axvline(0, color="#FF6B6B", ls="-.", lw=0.8)
    ax.annotate(f"导磁背铁鼓 Ø{M2_DRUM_OD:.0f}×{M2_DRUM_W:.0f}", xy=(20, 20), xytext=(24, 28), color="#FFD166", fontsize=9, arrowprops=dict(arrowstyle="->", color="#FFD166"))
    ax.annotate(f"线切割单D孔 Ø{M2_BORE_ID:.2f} / 单D {M2_BORE_SINGLE_D_H:.2f}", xy=(0, yf_b), xytext=(-42, -32), color="#FFD166", fontsize=9, arrowprops=dict(arrowstyle="->", color="#FFD166"))
    ax.set_xlim(-45, 55)
    ax.set_ylim(-40, 40)

    # 3. M3 U 形拨叉
    ax = axes[1, 0]
    style_ax(ax, f"M3 线切割拨叉 (45钢, 厚 {FORK_THICKNESS:.1f} mm) — 叉口 Ø{FORK_INNER_DIA:.1f}")
    theta = np.linspace(0, np.pi, 100)
    ax.plot(26 * np.cos(theta), 26 * np.sin(theta), color="#E6F1FF", lw=1.6)
    ax.plot(19 * np.cos(theta), 19 * np.sin(theta), color="#E6F1FF", lw=1.6)
    ax.plot([-26, -26, -19, -19], [0, -4, -4, 0], color="#E6F1FF", lw=1.6)
    ax.plot([19, 19, 26, 26], [0, -4, -4, 0], color="#E6F1FF", lw=1.6)
    ax.add_patch(patches.Rectangle((-8, 24.5), 16, 25.5, fill=False, edgecolor="#E6F1FF", lw=1.4))
    ax.add_patch(patches.Rectangle((-13, 50), 26, 7, fill=False, edgecolor="#E6F1FF", lw=1.6))
    for hx in (-8, 8):
        ax.add_patch(patches.Circle((hx, 53.5), 1.6, fill=False, edgecolor="#7CC6FE", lw=1.2))
    ax.annotate("Ø38 (+0.1/0)", xy=(13, 13), xytext=(22, 18), color="#FFD166", fontsize=9, arrowprops=dict(arrowstyle="->", color="#FFD166"))
    ax.annotate("2×Ø3.2 接滑块", xy=(8, 53.5), xytext=(20, 48), color="#FFD166", fontsize=9, arrowprops=dict(arrowstyle="->", color="#FFD166"))
    ax.set_xlim(-45, 55)
    ax.set_ylim(-15, 68)

    # 4. M4 铝基准板
    ax = axes[1, 1]
    style_ax(ax, f"M4 前/后 6061 铝基准板 (厚 4.0 mm) — 中心距 A1={A1:.1f}, A2={A2:.1f}")
    ax.add_patch(patches.Rectangle((PLATE_Y_MIN, PLATE_Z_MIN), PLATE_Y_MAX - PLATE_Y_MIN, PLATE_Z_MAX - PLATE_Z_MIN, fill=False, edgecolor="#E6F1FF", lw=1.6))
    for y_ax, lbl in [(Y_IN, "输入轴\nY=-81"), (Y_MID, "中间轴\nY=0"), (Y_OUT, "输出轴\nY=+70")]:
        ax.add_patch(patches.Circle((y_ax, Z_SHAFT), BEARING_BORE_AL / 2, fill=False, edgecolor="#7CC6FE", lw=1.5))
        ax.text(y_ax, Z_SHAFT - 26, lbl, color="#9EE493", fontsize=8, ha="center")
    ax.add_patch(patches.Circle((Y_ROD, Z_ROD), ROD_DIA / 2, fill=False, edgecolor="#FFD166", lw=1.4))
    ax.add_patch(patches.Circle((P17_PIN_YZ[0], P17_PIN_YZ[1]), P17_PIN_HOLE_DIA / 2, fill=False, edgecolor="#FF6B6B", lw=1.2))
    for hy, hz in PLATE_M4_HOLES_YZ:
        ax.add_patch(patches.Circle((hy, hz), 2.15, fill=False, edgecolor="#8FB3D9", lw=1.0))
    ax.annotate("", xy=(Y_MID, Z_SHAFT + 22), xytext=(Y_IN, Z_SHAFT + 22), arrowprops=dict(arrowstyle="<->", color="#FFD166"))
    ax.text(0.5 * (Y_IN + Y_MID), Z_SHAFT + 25, f"A1={A1:.1f} mm", color="#FFD166", fontsize=9, ha="center")
    ax.annotate("", xy=(Y_OUT, Z_SHAFT + 22), xytext=(Y_MID, Z_SHAFT + 22), arrowprops=dict(arrowstyle="<->", color="#FFD166"))
    ax.text(0.5 * (Y_MID + Y_OUT), Z_SHAFT + 25, f"A2={A2:.1f} mm", color="#FFD166", fontsize=9, ha="center")
    ax.set_xlim(PLATE_Y_MIN - 15, PLATE_Y_MAX + 15)
    ax.set_ylim(PLATE_Z_MIN - 15, PLATE_Z_MAX + 22)

    plt.tight_layout()
    plt.savefig(str(IMG_DIR / "drawing_metal_parts.png"), facecolor=fig.get_facecolor(), dpi=160)
    plt.close(fig)


def main() -> None:
    t0 = time.perf_counter()
    print("[assembly] 1/3 Exporting STEP, STL, and 3MF...")
    all_parts = export_all_step_and_stl()
    print(f"[assembly] Exported {len(all_parts)} parts + FULL_ASSEMBLY.step in {time.perf_counter() - t0:.1f}s")

    print("[assembly] 2/3 Generating 2D GB/T engineering drawings (DXF + PDF + PNG)...")
    from scripts.export_engineering_drawings import export_all_drawings
    export_all_drawings()

    print("[assembly] 3/3 Rendering metal blueprint PNG...")
    render_metal_blueprint_png()
    print(f"[assembly] Done! Total time: {time.perf_counter() - t0:.1f}s")
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
