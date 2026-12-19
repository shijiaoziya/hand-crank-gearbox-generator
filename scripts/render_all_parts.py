"""
生成全套高清零件展示图与总览图鉴：
1. 17 个 3D 打印件 (output/stl/*.stl) -> docs/images/parts/<name>.png + docs/images/parts_catalog_printed.png
2. 5 个金属加工件 (cad/parts_metal.py) -> docs/images/parts/<name>.png + docs/images/parts_catalog_metal.png
"""

from __future__ import annotations

import math
import os
import sys
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np
import trimesh
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from PIL import Image, ImageDraw, ImageFont

# 确保可导入 cad.*
ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from cad.parts_metal import (  # noqa: E402
    build_M1_intermediate_sliding_shaft,
    build_M2_rotor_yoke_flywheel,
    build_M3_shift_fork,
    build_M4_bearing_plate_front,
    build_M4_bearing_plate_rear,
)

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False

STL_DIR = ROOT_DIR / "output" / "stl"
OUT_PARTS_DIR = ROOT_DIR / "docs" / "images" / "parts"
CATALOG_PRINTED_PATH = ROOT_DIR / "docs" / "images" / "parts_catalog_printed.png"
CATALOG_METAL_PATH = ROOT_DIR / "docs" / "images" / "parts_catalog_metal.png"

MAX_FACES = 4000
TARGET_FACES = 3500

# 17 个 3D 打印件元数据：(文件名不含扩展名, 中文名, 打印数量, 类别颜色RGB)
C_GEAR = np.array([0.85, 0.48, 0.18])      # 齿轮：工程橙
C_HOUSING = np.array([0.33, 0.47, 0.62])   # 箱体/端板：石板蓝
C_MECH = np.array([0.20, 0.56, 0.50])      # 换挡/曲柄/工装：青绿
C_GEN = np.array([0.38, 0.44, 0.72])       # 发电机骨架：靛蓝

PRINTED_PARTS: list[tuple[str, str, int, np.ndarray]] = [
    ("P1_gear_Z64_input", "一级主动大齿轮 (64T)", 1, C_GEAR),
    ("P2_gear_Z17_stage1", "一级从动小齿轮 (17T)", 1, C_GEAR),
    ("P3_triple_sliding_cluster", "二级三联滑移齿轮 (35/46/53T · 后端单D孔)", 1, C_GEAR),
    ("P4_output_gear_cluster", "输出轴三联齿轮 (35/24/17T)", 1, C_GEAR),
    ("P5A_housing_base", "主箱体 8mm 镂空平底板 (0支撑)", 1, C_HOUSING),
    ("P5B_housing_front_wall", "主箱体前壁板 (平放0支撑)", 1, C_HOUSING),
    ("P5C_housing_rear_wall", "主箱体后壁板 (平放0支撑)", 1, C_HOUSING),
    ("P6A_stator_ring", "发电机定子外环 (9×背面M3侧顶·0支撑)", 1, C_GEN),
    ("P6B_electronics_console", "加大电控数显盒 (平放5×7洞洞板)", 1, C_GEN),
    ("P7_shift_gate_top_rail", "顶部换挡导槽压条 (1/2/3/N)", 1, C_MECH),
    ("P8A_shift_slider", "导杆滑块与Ø6光杆顶杆", 1, C_MECH),
    ("P8B_shift_knob", "独立免支撑快拆球头 (M3×12)", 1, C_MECH),
    ("P9_crank_arm", "手摇曲柄臂 (R=110 mm)", 1, C_MECH),
    ("P9_crank_handle", "手摇自由旋转握把", 1, C_MECH),
    ("P10_tolerance_test_jig", "10分钟公差校准卡", 1, C_MECH),
    ("P11_shift_fork_printed", "3D打印换挡拨叉 (替代M3)", 1, C_HOUSING),
    ("P12_bearing_plate_front_printed", "3D打印前轴承基准板 (替代M4A)", 1, C_HOUSING),
    ("P13_bearing_plate_rear_printed", "3D打印后轴承基准板 (替代M4B)", 1, C_HOUSING),
    ("P14_rotor_magnet_cage", "12极开窗厚筋保持架 (Ø67.6无脆皮)", 1, C_GEN),
    ("P14B_magnet_retainer_cap", "转子磁铁后端压盖圆环 (3×M3)", 1, C_GEN),
    ("P15_coil_bobbin", "工字绕线骨架 (9槽专用)", 9, C_GEN),
    ("P16_winding_jig", "手电钻快速绕线工装", 1, C_MECH),
    ("P17_detent_bar", "4挡钢珠定位条 (1/2/3/N)", 1, C_MECH),
    ("P19_M1_groove_spacers", "通用前端轴承隔套 (Ø10.2/13.6×5.9 ×2)", 1, C_MECH),
]

# 5 个金属加工件元数据：(名称, 中文名, 需求说明, 构建函数, 金属色RGB)
C_STEEL = np.array([0.46, 0.55, 0.65])     # 45钢：钢蓝灰
C_ALUM = np.array([0.62, 0.68, 0.74])      # 6061铝：银灰

METAL_PARTS: list[tuple[str, str, str, object, np.ndarray]] = [
    (
        "M1_intermediate_sliding_shaft",
        "中间滑移单D轴 (Ø16/14.00)",
        "必做核心件 (×1) · 45钢车削+单面铣平",
        build_M1_intermediate_sliding_shaft,
        C_STEEL,
    ),
    (
        "M2_rotor_yoke_flywheel",
        "导磁背铁飞轮 (0.45 kg · 线切割单D孔)",
        "必做核心件 (×1) · 45钢车外圆+线切割",
        build_M2_rotor_yoke_flywheel,
        C_STEEL,
    ),
    (
        "M3_shift_fork",
        "线切割 U 形拨叉",
        "可选金属升级件 (×1) · 默认可用P11替代",
        build_M3_shift_fork,
        C_STEEL,
    ),
    (
        "M4_bearing_plate_front",
        "前轴承基准板 (M4A)",
        "可选金属升级件 (×1) · 默认可用P12替代",
        build_M4_bearing_plate_front,
        C_ALUM,
    ),
    (
        "M4_bearing_plate_rear",
        "后轴承基准板 (M4B)",
        "可选金属升级件 (×1) · 默认可用P13替代",
        build_M4_bearing_plate_rear,
        C_ALUM,
    ),
]


def _decimate_mesh(
    vertices: np.ndarray, faces: np.ndarray, max_faces: int = MAX_FACES, target_faces: int = TARGET_FACES
) -> tuple[np.ndarray, np.ndarray]:
    """若面数超过 max_faces，使用 VTK QuadricDecimation 均匀抽稀至 ~target_faces，保持实体封闭无破洞。"""
    n = len(faces)
    if n <= max_faces:
        return vertices, faces

    import vtk
    from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray

    poly = vtk.vtkPolyData()
    pts = vtk.vtkPoints()
    pts.SetData(numpy_to_vtk(np.ascontiguousarray(vertices, dtype=np.float64), deep=True))
    poly.SetPoints(pts)

    n_tris = len(faces)
    cells_arr = np.hstack([np.full((n_tris, 1), 3, dtype=np.int64), faces.astype(np.int64)]).ravel()
    cells = vtk.vtkCellArray()
    cells.SetCells(n_tris, numpy_to_vtkIdTypeArray(cells_arr, deep=True))
    poly.SetPolys(cells)

    decimator = vtk.vtkQuadricDecimation()
    decimator.SetInputData(poly)
    decimator.SetTargetReduction(max(0.0, min(0.95, 1.0 - target_faces / float(n))))
    decimator.Update()
    out = decimator.GetOutput()

    out_pts = out.GetPoints()
    out_verts = np.array([out_pts.GetPoint(i) for i in range(out.GetNumberOfPoints())], dtype=np.float64)
    out_polys = out.GetPolys()
    out_polys.InitTraversal()
    id_list = vtk.vtkIdList()
    out_faces = []
    while out_polys.GetNextCell(id_list):
        if id_list.GetNumberOfIds() == 3:
            out_faces.append((id_list.GetId(0), id_list.GetId(1), id_list.GetId(2)))
    return out_verts, np.array(out_faces, dtype=np.int64)


def _cq_to_trimesh(shape_wp) -> trimesh.Trimesh:
    """将 CadQuery Workplane 通过 tessellate(0.1) 转换为 trimesh.Trimesh。"""
    verts_cq, tris = shape_wp.val().tessellate(0.1)
    verts = np.array([(v.x, v.y, v.z) for v in verts_cq], dtype=np.float64)
    faces = np.array(tris, dtype=np.int64)
    return trimesh.Trimesh(vertices=verts, faces=faces, process=False)


def _compute_face_colors(
    verts: np.ndarray, faces: np.ndarray, base_rgb: np.ndarray, metallic: bool = False
) -> np.ndarray:
    """计算带定向主光 + 补光的 Lambertian 面片着色。"""
    tri_verts = verts[faces]
    v0 = tri_verts[:, 0]
    v1 = tri_verts[:, 1]
    v2 = tri_verts[:, 2]
    normals = np.cross(v1 - v0, v2 - v0)
    norms = np.linalg.norm(normals, axis=1, keepdims=True)
    norms = np.where(norms < 1e-12, 1.0, norms)
    normals = normals / norms

    light1 = np.array([0.45, -0.55, 0.70])
    light1 /= np.linalg.norm(light1)
    light2 = np.array([-0.60, 0.45, 0.65])
    light2 /= np.linalg.norm(light2)

    ndotl1 = np.clip(normals @ light1, 0.0, 1.0)
    ndotl2 = np.clip(normals @ light2, 0.0, 1.0)

    if metallic:
        # 金属高对比高光感
        intensity = 0.30 + 0.58 * ndotl1 + 0.22 * ndotl2 + 0.14 * (ndotl1 ** 3)
    else:
        intensity = 0.34 + 0.56 * ndotl1 + 0.18 * ndotl2

    intensity = np.clip(intensity, 0.18, 1.12)[:, None]
    rgb = np.clip(base_rgb[None, :] * intensity, 0.0, 1.0)
    alpha = np.ones((len(faces), 1), dtype=np.float64)
    return np.hstack([rgb, alpha])


def render_part_image(
    mesh: trimesh.Trimesh,
    out_path: Path,
    title_line1: str,
    title_line2: str,
    base_rgb: np.ndarray,
    metallic: bool = False,
    azim: float = -46.0,
    elev: float = 26.0,
    decimate: bool = True,
) -> tuple[float, float, float, int]:
    """渲染单件等轴测高清 PNG，返回 (dx, dy, dz, orig_faces)。"""
    bounds = mesh.bounds
    extents = bounds[1] - bounds[0]
    dx, dy, dz = float(extents[0]), float(extents[1]), float(extents[2])
    orig_faces = len(mesh.faces)

    verts_raw = np.asarray(mesh.vertices, dtype=np.float64)
    faces_raw = np.asarray(mesh.faces, dtype=np.int64)
    if decimate:
        verts, faces = _decimate_mesh(verts_raw, faces_raw)
    else:
        verts, faces = verts_raw, faces_raw
    tri_verts = verts[faces]
    face_colors = _compute_face_colors(verts, faces, base_rgb, metallic=metallic)

    fig = plt.figure(figsize=(6.4, 5.4), dpi=180, facecolor="#FFFFFF")
    ax = fig.add_axes([0.04, 0.06, 0.92, 0.80], projection="3d", facecolor="#F8FAFC")

    poly = Poly3DCollection(
        tri_verts,
        facecolors=face_colors,
        edgecolors=(0.15, 0.18, 0.22, 0.08) if metallic else (0.12, 0.14, 0.18, 0.06),
        linewidths=0.12,
        antialiased=True,
    )
    ax.add_collection3d(poly)

    center = 0.5 * (bounds[0] + bounds[1])
    half_span = max(dx, dy, dz) * 0.50
    if half_span < 1.0:
        half_span = 1.0

    ax.set_xlim(center[0] - half_span, center[0] + half_span)
    ax.set_ylim(center[1] - half_span, center[1] + half_span)
    ax.set_zlim(center[2] - half_span, center[2] + half_span)
    ax.set_box_aspect([1.0, 1.0, 1.0])
    ax.view_init(elev=elev, azim=azim)
    ax.set_axis_off()

    fig.text(
        0.5,
        0.955,
        title_line1,
        ha="center",
        va="top",
        fontsize=12.5,
        fontweight="bold",
        color="#0F172A",
    )
    fig.text(
        0.5,
        0.900,
        title_line2,
        ha="center",
        va="top",
        fontsize=9.8,
        color="#334155",
    )
    fig.text(
        0.5,
        0.022,
        f"包络尺寸: {dx:.1f} × {dy:.1f} × {dz:.1f} mm  |  原始面数: {orig_faces:,}  |  等轴测着色视图",
        ha="center",
        va="bottom",
        fontsize=8.5,
        color="#64748B",
    )

    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=180, facecolor="#FFFFFF")
    plt.close(fig)
    return dx, dy, dz, orig_faces


def build_catalog_grid(
    image_paths: list[Path],
    out_path: Path,
    cols: int,
    rows: int,
    header_title: str,
    header_subtitle: str,
    summary_lines: list[str],
) -> None:
    """将单件高清 PNG 拼接为清晰的总览图鉴。"""
    sample = Image.open(image_paths[0])
    cell_w, cell_h = sample.size
    sample.close()

    # 适当缩放单格尺寸，保持高清同时控制总图鉴文件体积与加载速度
    scale = 0.65
    tw = int(cell_w * scale)
    th = int(cell_h * scale)
    pad = 24
    header_h = 130

    canvas_w = cols * tw + (cols + 1) * pad
    canvas_h = header_h + rows * th + (rows + 1) * pad

    canvas = Image.new("RGB", (canvas_w, canvas_h), (241, 245, 249))
    draw = ImageDraw.Draw(canvas)

    # 尝试加载微软雅黑字体用于标题栏与说明卡
    font_paths = [
        "C:/Windows/Fonts/msyhbd.ttc",
        "C:/Windows/Fonts/msyh.ttc",
        "C:/Windows/Fonts/simhei.ttf",
    ]
    font_path = next((p for p in font_paths if Path(p).exists()), None)
    if font_path:
        f_title = ImageFont.truetype(font_path, 42)
        f_sub = ImageFont.truetype(font_path, 24)
        f_card_t = ImageFont.truetype(font_path, 30)
        f_card_b = ImageFont.truetype(font_path, 22)
    else:
        f_title = ImageFont.load_default()
        f_sub = f_title
        f_card_t = f_title
        f_card_b = f_title

    # 顶部深色标题横幅
    draw.rectangle([0, 0, canvas_w, header_h], fill=(15, 23, 42))
    draw.text((40, 24), header_title, fill=(248, 250, 252), font=f_title)
    draw.text((40, 82), header_subtitle, fill=(148, 163, 184), font=f_sub)

    for idx, img_path in enumerate(image_paths):
        r = idx // cols
        c = idx % cols
        x = pad + c * (tw + pad)
        y = header_h + pad + r * (th + pad)

        with Image.open(img_path) as im:
            resized = im.convert("RGB").resize((tw, th), Image.Resampling.LANCZOS)
        # 细边框卡片
        draw.rectangle([x - 2, y - 2, x + tw + 2, y + th + 2], outline=(203, 213, 225), width=2)
        canvas.paste(resized, (x, y))

    # 若最后一个格子空余，绘制说明汇总卡
    total_slots = cols * rows
    if len(image_paths) < total_slots:
        idx = len(image_paths)
        r = idx // cols
        c = idx % cols
        x = pad + c * (tw + pad)
        y = header_h + pad + r * (th + pad)
        draw.rectangle(
            [x, y, x + tw, y + th],
            fill=(255, 255, 255),
            outline=(148, 163, 184),
            width=2,
        )
        draw.rectangle([x, y, x + tw, y + 66], fill=(30, 58, 138))
        draw.text((x + 28, y + 16), "图鉴说明与打印/加工提示", fill=(255, 255, 255), font=f_card_t)
        cy = y + 96
        for line in summary_lines:
            draw.text((x + 28, cy), line, fill=(51, 65, 85), font=f_card_b)
            cy += 42

    out_path.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(out_path, format="PNG", optimize=True)


def main() -> int:
    t0 = time.perf_counter()
    OUT_PARTS_DIR.mkdir(parents=True, exist_ok=True)

    printed_paths: list[Path] = []
    print(f"=== [1/2] 渲染 {len(PRINTED_PARTS)} 个 3D 打印件 ===")
    for name, cn_name, qty, color in PRINTED_PARTS:
        stl_path = STL_DIR / f"{name}.stl"
        if not stl_path.exists():
            raise FileNotFoundError(f"缺少 STL 文件: {stl_path}")
        mesh = trimesh.load(stl_path, force="mesh")
        out_png = OUT_PARTS_DIR / f"{name}.png"
        title1 = f"{name} (×{qty})"
        title2 = cn_name
        is_p3 = name == "P3_triple_sliding_cluster"
        dx, dy, dz, n_faces = render_part_image(
            mesh,
            out_png,
            title1,
            title2,
            color,
            metallic=False,
            elev=19.0 if is_p3 else 26.0,
            decimate=not is_p3,
        )
        printed_paths.append(out_png)
        print(f"  [OK] {name} (×{qty}) | {dx:.1f}×{dy:.1f}×{dz:.1f} mm | faces={n_faces} -> {out_png.name}")

    total_printed_qty = sum(q for _, _, q, _ in PRINTED_PARTS)
    build_catalog_grid(
        image_paths=printed_paths,
        out_path=CATALOG_PRINTED_PATH,
        cols=6,
        rows=4,
        header_title=f"拓竹 H2D Pro 全套 3D 打印件图鉴 ({len(PRINTED_PARTS)} 种 STL / 共 {total_printed_qty} 个实体件)",
        header_subtitle="三挡+空挡手摇发电变速箱 · P1–P17 全部打印件 · 橙=齿轮  蓝=箱体/基准板  青=换挡/曲柄/工装  靛=发电机骨架",
        summary_lines=[
            "• 平台要求：Bambu Lab H2D Pro (300×320×325 mm)",
            "• 关键必打数量：P15_coil_bobbin 需打印 9 个，其余各 1 个",
            "• 公差先行：先打 P10 校准卡验证 Ø26.15 轴承孔与 8.3 扁方槽",
            "• 黄金懒人高分组合：P11/P12/P13 默认替代金属件 M3/M4",
            "• 整盘工程：output/3mf/bambu_h2d_pro_all_printed.3mf",
            "• 详细切片参数见：docs/02_拓竹H2D_Pro打印与切片指南.md",
        ],
    )
    print(f"  [OK] 打印件总览图鉴 -> {CATALOG_PRINTED_PATH}")

    metal_paths: list[Path] = []
    print(f"\n=== [2/2] 渲染 {len(METAL_PARTS)} 个金属加工件 ===")
    for name, cn_name, note, builder_fn, color in METAL_PARTS:
        wp = builder_fn()
        mesh = _cq_to_trimesh(wp)
        out_png = OUT_PARTS_DIR / f"{name}.png"
        title1 = name
        title2 = f"{cn_name}  |  {note}"
        is_m2 = name == "M2_rotor_yoke_flywheel"
        azim = -155.0 if is_m2 else -46.0
        elev = 18.0 if is_m2 else 26.0
        dx, dy, dz, n_faces = render_part_image(
            mesh, out_png, title1, title2, color, metallic=True, azim=azim, elev=elev
        )
        metal_paths.append(out_png)
        print(f"  [OK] {name} | {dx:.1f}×{dy:.1f}×{dz:.1f} mm | faces={n_faces} -> {out_png.name}")

    build_catalog_grid(
        image_paths=metal_paths,
        out_path=CATALOG_METAL_PATH,
        cols=3,
        rows=2,
        header_title=f"金工车间金属加工件图鉴 (M1–M4 共 {len(METAL_PARTS)} 件)",
        header_subtitle="黄金懒人高分组合：必做 M1 + M2 核心 2 件；M3/M4 为可选金属升级件（默认可由 3D 打印 P11/P12/P13 替代）",
        summary_lines=[
            "• 必做核心 2 件：",
            "  1) M1 滑移单D轴 (45钢, Ø16/14.0单D+后端Ø10)",
            "  2) M2 导磁背铁飞轮 (45钢, Ø56×24 线切割单D孔, 0.45 kg)",
            "• 可选升级件 (若机床空余可加工)：",
            "  3) M3 线切割拨叉 / M4A·M4B 6061铝基准板",
            "• 工艺卡与 DXF：docs/03_金工车间加工工艺卡.md",
        ],
    )
    print(f"  [OK] 金属件总览图鉴 -> {CATALOG_METAL_PATH}")

    elapsed = time.perf_counter() - t0
    total_imgs = len(printed_paths) + len(metal_paths)
    print(f"\n全部 {total_imgs} 张单件图 + 2 张总览图鉴生成完成，总耗时: {elapsed:.2f} s")
    return 0


if __name__ == "__main__":
    rc = main()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(rc)
