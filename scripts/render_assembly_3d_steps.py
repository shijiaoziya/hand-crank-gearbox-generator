# -*- coding: utf-8 -*-
"""
手摇两级变速发电机 —— 高清 3D 装配步骤图与核心件 VTK 渲染管线
使用 CadQuery (tessellate 0.05) + VTK (OffScreenRendering + 三点柔和光照 + 边线轮廓) + Pillow (中文标注/序号圆标/爆炸箭头)
严禁修改 cad/ 或 output/ 已有文件！

输出共 11 张高清图：
  1. docs/images/rotor_magnet_guide.png
  2-9. docs/images/assembly_steps/step01_heat_inserts_3d.png ~ step08_console_crank_3d.png
  10. docs/images/parts/REF_output_shaft.png
  11. docs/images/parts/REF_acrylic_3panels.png
"""

from __future__ import annotations

import math
import sys
import time
from pathlib import Path

import numpy as np
import vtk
from PIL import Image, ImageDraw, ImageFont
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray, vtk_to_numpy

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

import cadquery as cq  # noqa: E402
from cad import parts_metal as pm  # noqa: E402
from cad import parts_printed as pp  # noqa: E402
from cad.params import (  # noqa: E402
    ACRYLIC_SIDE_HOLES_XZ,
    ACRYLIC_TOP_CORNER_XS,
    ACRYLIC_TOP_CORNER_YS,
    BEARING_6000_ID,
    BEARING_6000_OD,
    BEARING_6000_W,
    GEN_NUM_POLES,
    GEN_NUM_SLOTS,
    MAGNET_LEN,
    MAGNET_R_IN,
    MAGNET_THICK,
    MAGNET_WIDTH,
    MAGNET_X,
    P5_BASE_JOINT_YS,
    P6A_FLANGE_HOLES_YZ,
    P6B_MOUNT_HOLES_YZ,
    P7_HOLE_XS,
    P7_HOLE_YS,
    P14B_HOLE_ANGLES,
    P14B_HOLE_R,
    STATOR_CORE_DIA,
    STATOR_CORE_LEN,
    STATOR_CORE_R_IN,
    X_GEN,
    Y_IN,
    Y_MID,
    Y_OUT,
    Z_SHAFT,
)

# 输出目录
OUT_IMG_DIR = ROOT_DIR / "docs" / "images"
OUT_STEPS_DIR = OUT_IMG_DIR / "assembly_steps"
OUT_PARTS_DIR = OUT_IMG_DIR / "parts"
OUT_IMG_DIR.mkdir(parents=True, exist_ok=True)
OUT_STEPS_DIR.mkdir(parents=True, exist_ok=True)
OUT_PARTS_DIR.mkdir(parents=True, exist_ok=True)

# 字体路径
FONT_BOLD_PATH = r"C:\Windows\Fonts\msyhbd.ttc"
FONT_REG_PATH = r"C:\Windows\Fonts\msyh.ttc"

# 材质配色 (RGB 0~1)
MAT_STEEL = (0.64, 0.69, 0.75)       # 45钢银灰
MAT_ALUM = (0.74, 0.78, 0.83)        # 6061铝银白
MAT_GEAR = (0.91, 0.47, 0.16)        # PETG齿轮橙
MAT_HOUSING = (0.31, 0.47, 0.64)     # 壳体石板蓝
MAT_STATOR = (0.36, 0.42, 0.75)      # 定子/转子靛蓝
MAT_SHIFTER = (0.65, 0.25, 0.56)     # 换挡紫红
MAT_CRANK = (0.18, 0.56, 0.50)       # 曲柄/隔套青绿
MAT_BOBBIN = (0.86, 0.64, 0.18)      # 绕线骨架金橙
MAT_COPPER = (0.74, 0.38, 0.14)      # 漆包铜线
MAT_BEARING = (0.28, 0.32, 0.38)     # 轴承深钢灰
MAT_MAG_N = (0.86, 0.18, 0.18)       # 磁铁N极正红
MAT_MAG_S = (0.15, 0.39, 0.82)       # 磁铁S极深蓝
MAT_MAG_GRAY = (0.56, 0.59, 0.64)    # 磁铁中性侧面
MAT_ACRYLIC = (0.55, 0.83, 0.96)     # 半透明浅蓝亚克力
MAT_M4_RED = (0.88, 0.18, 0.18)      # M4 热熔螺母/螺栓红
MAT_M3_BLUE = (0.16, 0.45, 0.88)     # M3 热熔螺母/螺栓蓝
MAT_BRASS = (0.82, 0.66, 0.24)       # 铜螺母/黄铜
MAT_RING = (0.20, 0.22, 0.26)        # 固定环/钢珠黑灰

BG_RGB = (0.973, 0.980, 0.988)       # #F8FAFC


# ==============================================================================
# 1. CadQuery -> VTK 转换与几何缓存
# ==============================================================================
_POLY_CACHE: dict[str, vtk.vtkPolyData] = {}


def cq_to_vtk_polydata(shape_obj: cq.Workplane | cq.Shape, tol: float = 0.05) -> vtk.vtkPolyData:
    """将 CadQuery Workplane 或 Shape 通过 tessellate(tol) 转为 vtkPolyData。"""
    shape = shape_obj.val() if isinstance(shape_obj, cq.Workplane) else shape_obj
    verts_cq, tris = shape.tessellate(tol)
    verts = np.array([(v.x, v.y, v.z) for v in verts_cq], dtype=np.float64)
    faces = np.array(tris, dtype=np.int64)

    poly = vtk.vtkPolyData()
    pts = vtk.vtkPoints()
    pts.SetData(numpy_to_vtk(np.ascontiguousarray(verts), deep=True))
    poly.SetPoints(pts)

    n_tris = len(faces)
    cells_arr = np.hstack([np.full((n_tris, 1), 3, dtype=np.int64), faces]).ravel()
    cells = vtk.vtkCellArray()
    cells.SetCells(n_tris, numpy_to_vtkIdTypeArray(cells_arr, deep=True))
    poly.SetPolys(cells)

    normals = vtk.vtkPolyDataNormals()
    normals.SetInputData(poly)
    normals.SetFeatureAngle(35.0)
    normals.SplittingOn()
    normals.ConsistencyOn()
    normals.AutoOrientNormalsOn()
    normals.Update()
    return normals.GetOutput()


def get_part_poly(key: str, builder_fn, tol: float = 0.05) -> vtk.vtkPolyData:
    if key not in _POLY_CACHE:
        _POLY_CACHE[key] = cq_to_vtk_polydata(builder_fn(), tol=tol)
    return _POLY_CACHE[key]


def make_box_poly(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float) -> vtk.vtkPolyData:
    cube = vtk.vtkCubeSource()
    cube.SetBounds(x0, x1, y0, y1, z0, z1)
    cube.Update()
    return cube.GetOutput()


def make_cyl_x_poly(x0: float, x1: float, y: float, z: float, dia: float, res: int = 32) -> vtk.vtkPolyData:
    cyl = vtk.vtkCylinderSource()
    cyl.SetRadius(dia / 2.0)
    cyl.SetHeight(abs(x1 - x0))
    cyl.SetResolution(res)
    cyl.Update()
    tf = vtk.vtkTransform()
    tf.Translate((x0 + x1) / 2.0, y, z)
    tf.RotateZ(-90.0)
    tf_f = vtk.vtkTransformPolyDataFilter()
    tf_f.SetInputData(cyl.GetOutput())
    tf_f.SetTransform(tf)
    tf_f.Update()
    return tf_f.GetOutput()


def make_cyl_z_poly(x: float, y: float, z0: float, z1: float, dia: float, res: int = 32) -> vtk.vtkPolyData:
    cyl = vtk.vtkCylinderSource()
    cyl.SetRadius(dia / 2.0)
    cyl.SetHeight(abs(z1 - z0))
    cyl.SetResolution(res)
    cyl.Update()
    tf = vtk.vtkTransform()
    tf.Translate(x, y, (z0 + z1) / 2.0)
    tf.RotateX(90.0)
    tf_f = vtk.vtkTransformPolyDataFilter()
    tf_f.SetInputData(cyl.GetOutput())
    tf_f.SetTransform(tf)
    tf_f.Update()
    return tf_f.GetOutput()


def make_sphere_poly(x: float, y: float, z: float, dia: float) -> vtk.vtkPolyData:
    sp = vtk.vtkSphereSource()
    sp.SetCenter(x, y, z)
    sp.SetRadius(dia / 2.0)
    sp.SetThetaResolution(24)
    sp.SetPhiResolution(24)
    sp.Update()
    return sp.GetOutput()


def translate_poly(poly: vtk.vtkPolyData, dx: float = 0.0, dy: float = 0.0, dz: float = 0.0) -> vtk.vtkPolyData:
    if dx == 0.0 and dy == 0.0 and dz == 0.0:
        return poly
    tf = vtk.vtkTransform()
    tf.Translate(dx, dy, dz)
    tf_f = vtk.vtkTransformPolyDataFilter()
    tf_f.SetInputData(poly)
    tf_f.SetTransform(tf)
    tf_f.Update()
    return tf_f.GetOutput()


def transform_poly(poly: vtk.vtkPolyData, mat_tf: vtk.vtkTransform) -> vtk.vtkPolyData:
    tf_f = vtk.vtkTransformPolyDataFilter()
    tf_f.SetInputData(poly)
    tf_f.SetTransform(mat_tf)
    tf_f.Update()
    return tf_f.GetOutput()


# ==============================================================================
# 2. VTK 离屏渲染引擎（三点光照 + 轮廓边线 + 坐标投影）
# ==============================================================================
class VTKScene:
    def __init__(self, width: int = 1800, height: int = 1050, bg: tuple[float, float, float] = BG_RGB):
        self.width = width
        self.height = height
        self.ren = vtk.vtkRenderer()
        self.ren.SetBackground(*bg)
        self.ren.TwoSidedLightingOn()

        self.ren_win = vtk.vtkRenderWindow()
        self.ren_win.SetOffScreenRendering(1)
        self.ren_win.SetSize(width, height)
        self.ren_win.SetMultiSamples(4)
        self.ren_win.AddRenderer(self.ren)

        self._all_bounds: list[tuple[float, float, float, float, float, float]] = []

    def add_poly(
        self,
        poly: vtk.vtkPolyData,
        color: tuple[float, float, float],
        opacity: float = 1.0,
        metallic: bool = False,
        edges: bool = True,
        edge_opacity: float = 0.24,
        offset: tuple[float, float, float] = (0.0, 0.0, 0.0),
    ) -> vtk.vtkActor:
        if offset != (0.0, 0.0, 0.0):
            poly = translate_poly(poly, *offset)

        mapper = vtk.vtkPolyDataMapper()
        mapper.SetInputData(poly)
        mapper.ScalarVisibilityOff()

        actor = vtk.vtkActor()
        actor.SetMapper(mapper)
        prop = actor.GetProperty()
        prop.SetColor(*color)
        prop.SetOpacity(opacity)
        if metallic:
            prop.SetAmbient(0.18)
            prop.SetDiffuse(0.72)
            prop.SetSpecular(0.45)
            prop.SetSpecularPower(35.0)
        elif opacity < 0.99:
            prop.SetAmbient(0.25)
            prop.SetDiffuse(0.65)
            prop.SetSpecular(0.50)
            prop.SetSpecularPower(45.0)
        else:
            prop.SetAmbient(0.22)
            prop.SetDiffuse(0.76)
            prop.SetSpecular(0.20)
            prop.SetSpecularPower(18.0)

        self.ren.AddActor(actor)
        self._all_bounds.append(poly.GetBounds())

        if edges:
            fe = vtk.vtkFeatureEdges()
            fe.SetInputData(poly)
            fe.FeatureEdgesOn()
            fe.BoundaryEdgesOff()
            fe.ManifoldEdgesOff()
            fe.NonManifoldEdgesOff()
            fe.SetFeatureAngle(42.0)
            fe.Update()
            if fe.GetOutput().GetNumberOfCells() > 0:
                emapper = vtk.vtkPolyDataMapper()
                emapper.SetInputData(fe.GetOutput())
                eactor = vtk.vtkActor()
                eactor.SetMapper(emapper)
                eprop = eactor.GetProperty()
                eprop.SetColor(0.12, 0.15, 0.20)
                eprop.SetOpacity(edge_opacity if opacity > 0.8 else 0.42)
                eprop.SetLineWidth(1.0)
                self.ren.AddActor(eactor)

        return actor

    def setup_camera_and_lights(
        self,
        azim_deg: float = -48.0,
        elev_deg: float = 24.0,
        zoom: float = 1.0,
        focal_shift: tuple[float, float, float] = (0.0, 0.0, 0.0),
    ):
        if not self._all_bounds:
            return
        xmin = min(b[0] for b in self._all_bounds)
        xmax = max(b[1] for b in self._all_bounds)
        ymin = min(b[2] for b in self._all_bounds)
        ymax = max(b[3] for b in self._all_bounds)
        zmin = min(b[4] for b in self._all_bounds)
        zmax = max(b[5] for b in self._all_bounds)

        cx = (xmin + xmax) / 2.0 + focal_shift[0]
        cy = (ymin + ymax) / 2.0 + focal_shift[1]
        cz = (zmin + zmax) / 2.0 + focal_shift[2]
        diag = math.sqrt((xmax - xmin) ** 2 + (ymax - ymin) ** 2 + (zmax - zmin) ** 2)
        dist = max(diag * 1.85 / zoom, 50.0)

        az = math.radians(azim_deg)
        el = math.radians(elev_deg)
        vx = math.cos(el) * math.cos(az)
        vy = math.cos(el) * math.sin(az)
        vz = math.sin(el)

        cam = self.ren.GetActiveCamera()
        cam.SetFocalPoint(cx, cy, cz)
        cam.SetPosition(cx + dist * vx, cy + dist * vy, cz + dist * vz)
        cam.SetViewUp(0.0, 0.0, 1.0)
        cam.SetViewAngle(28.0)
        self.ren.ResetCameraClippingRange()

        # 三点柔和光照（基于相机方位角动态布置）
        self.ren.RemoveAllLights()
        self.ren.SetAmbient(0.24, 0.25, 0.27)

        def _add_light(d_az: float, d_el: float, color: tuple[float, float, float], intensity: float):
            la = math.radians(azim_deg + d_az)
            le = math.radians(max(-80.0, min(80.0, elev_deg + d_el)))
            lx = cx + dist * 2.0 * math.cos(le) * math.cos(la)
            ly = cy + dist * 2.0 * math.cos(le) * math.sin(la)
            lz = cz + dist * 2.0 * math.sin(le)
            lt = vtk.vtkLight()
            lt.SetLightTypeToSceneLight()
            lt.SetPositional(False)
            lt.SetPosition(lx, ly, lz)
            lt.SetFocalPoint(cx, cy, cz)
            lt.SetColor(*color)
            lt.SetIntensity(intensity)
            self.ren.AddLight(lt)

        _add_light(-35.0, 32.0, (1.00, 0.98, 0.95), 0.85)  # 主光
        _add_light(+55.0, 10.0, (0.90, 0.95, 1.00), 0.45)  # 补光
        _add_light(165.0, 28.0, (0.95, 0.97, 1.00), 0.35)  # 背/轮廓光

    def project(self, x: float, y: float, z: float) -> tuple[float, float]:
        """将 3D 世界坐标精确投影为 Pillow 2D 像素坐标 (px, py)。"""
        self.ren.SetWorldPoint(x, y, z, 1.0)
        self.ren.WorldToDisplay()
        dx, dy, _ = self.ren.GetDisplayPoint()
        return float(dx), float(self.height - dy)

    def render_pil(self) -> Image.Image:
        self.ren_win.Render()
        w2i = vtk.vtkWindowToImageFilter()
        w2i.SetInput(self.ren_win)
        w2i.SetInputBufferTypeToRGB()
        w2i.ReadFrontBufferOff()
        w2i.Update()
        img_vtk = w2i.GetOutput()
        dims = img_vtk.GetDimensions()
        if dims[0] <= 0 or dims[1] <= 0:
            raise RuntimeError(f"VTK 离屏渲染输出异常 dimensions={dims}")
        arr = vtk_to_numpy(img_vtk.GetPointData().GetScalars()).reshape((dims[1], dims[0], 3))
        arr = np.flipud(arr)
        return Image.fromarray(arr, mode="RGB")


# ==============================================================================
# 3. Pillow 标注工具（标题栏、序号圆标、引线框、爆炸箭头）
# ==============================================================================
def _font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont:
    return ImageFont.truetype(FONT_BOLD_PATH if bold else FONT_REG_PATH, size=size)


def draw_header_footer(
    img: Image.Image,
    step_badge: str,
    title: str,
    subtitle: str,
    warning_text: str | None = None,
) -> Image.Image:
    draw = ImageDraw.Draw(img)
    w, h = img.size

    # 顶部深蓝标题条
    draw.rectangle([0, 0, w, 86], fill=(22, 34, 56))
    draw.rectangle([0, 86, w, 90], fill=(41, 128, 185))

    # 步骤徽章
    f_badge = _font(24, bold=True)
    bw = int(draw.textlength(step_badge, font=f_badge)) + 34
    draw.rounded_rectangle([24, 18, 24 + bw, 68], radius=10, fill=(230, 126, 34))
    draw.text((24 + 17, 26), step_badge, font=f_badge, fill=(255, 255, 255))

    # 主标题与副标题
    f_title = _font(30, bold=True)
    f_sub = _font(18, bold=False)
    tx = 24 + bw + 20
    draw.text((tx, 14), title, font=f_title, fill=(255, 255, 255))
    draw.text((tx, 52), subtitle, font=f_sub, fill=(203, 213, 225))

    # 底部防呆警示条
    if warning_text:
        draw.rectangle([0, h - 52, w, h], fill=(254, 242, 242))
        draw.line([(0, h - 52), (w, h - 52)], fill=(220, 38, 38), width=2)
        f_warn = _font(20, bold=True)
        draw.text((28, h - 40), warning_text, font=f_warn, fill=(185, 28, 28))

    return img


def draw_dashed_arrow(
    draw: ImageDraw.ImageDraw,
    p0: tuple[float, float],
    p1: tuple[float, float],
    color: tuple[int, int, int] = (211, 84, 0),
    width: int = 3,
    dash: int = 10,
    gap: int = 7,
    arrow_head: bool = True,
):
    x0, y0 = p0
    x1, y1 = p1
    dx, dy = x1 - x0, y1 - y0
    dist = math.hypot(dx, dy)
    if dist < 2.0:
        return
    ux, uy = dx / dist, dy / dist
    end_d = dist - (12.0 if arrow_head else 0.0)
    cur = 0.0
    while cur < end_d:
        nxt = min(cur + dash, end_d)
        draw.line(
            [(x0 + ux * cur, y0 + uy * cur), (x0 + ux * nxt, y0 + uy * nxt)],
            fill=color,
            width=width,
        )
        cur += dash + gap
    if arrow_head:
        tip = (x1, y1)
        bx, by = x1 - ux * 15.0, y1 - uy * 15.0
        px, py = -uy * 6.5, ux * 6.5
        draw.polygon([tip, (bx + px, by + py), (bx - px, by - py)], fill=color)


def draw_solid_arrow(
    draw: ImageDraw.ImageDraw,
    p0: tuple[float, float],
    p1: tuple[float, float],
    color: tuple[int, int, int] = (211, 84, 0),
    width: int = 4,
):
    x0, y0 = p0
    x1, y1 = p1
    dx, dy = x1 - x0, y1 - y0
    dist = math.hypot(dx, dy)
    if dist < 2.0:
        return
    ux, uy = dx / dist, dy / dist
    draw.line([(x0, y0), (x1 - ux * 12.0, y1 - uy * 12.0)], fill=color, width=width)
    tip = (x1, y1)
    bx, by = x1 - ux * 16.0, y1 - uy * 16.0
    px, py = -uy * 7.5, ux * 7.5
    draw.polygon([tip, (bx + px, by + py), (bx - px, by - py)], fill=color)


def draw_callout(
    draw: ImageDraw.ImageDraw,
    anchor_px: tuple[float, float],
    box_xy: tuple[float, float],
    badge: str | None,
    lines: list[str],
    accent: tuple[int, int, int] = (30, 64, 175),
    bg_fill: tuple[int, int, int] = (255, 255, 255),
    align: str = "left",
):
    """绘制带序号圆标与引线的标注卡片。"""
    f_main = _font(19, bold=True)
    f_sub = _font(16, bold=False)
    f_num = _font(18, bold=True)

    pad_x, pad_y = 12, 8
    max_tw = 0
    line_heights = []
    for idx, line in enumerate(lines):
        f = f_main if idx == 0 else f_sub
        tw = int(draw.textlength(line, font=f))
        max_tw = max(max_tw, tw)
        line_heights.append(24 if idx == 0 else 21)

    badge_w = 34 if badge else 0
    bw = pad_x * 2 + badge_w + max_tw
    bh = pad_y * 2 + sum(line_heights) + max(0, len(lines) - 1) * 3

    bx, by = box_xy
    if align == "right":
        bx = bx - bw
    elif align == "center":
        bx = bx - bw / 2.0

    # 引线从卡片最近边中点连到 anchor_px
    cx = max(bx, min(bx + bw, anchor_px[0]))
    cy = max(by, min(by + bh, anchor_px[1]))
    draw.line([(cx, cy), anchor_px], fill=accent, width=2)
    ax, ay = anchor_px
    draw.ellipse([ax - 4, ay - 4, ax + 4, ay + 4], fill=accent, outline=(255, 255, 255), width=1)

    # 卡片背景
    draw.rounded_rectangle([bx, by, bx + bw, by + bh], radius=8, fill=bg_fill, outline=accent, width=2)

    tx = bx + pad_x
    if badge:
        # 序号圆标
        r = 13
        ncx, ncy = tx + r, by + pad_y + 12
        draw.ellipse([ncx - r, ncy - r, ncx + r, ncy + r], fill=accent)
        btw = draw.textlength(badge, font=f_num)
        draw.text((ncx - btw / 2.0, ncy - 12), badge, font=f_num, fill=(255, 255, 255))
        tx += badge_w

    ty = by + pad_y
    for idx, line in enumerate(lines):
        f = f_main if idx == 0 else f_sub
        col = (15, 23, 42) if idx == 0 else (51, 65, 85)
        draw.text((tx, ty), line, font=f, fill=col)
        ty += line_heights[idx] + 3


# ==============================================================================
# 4. 十一张高清图渲染函数
# ==============================================================================
def _build_single_magnet_faces_vtk(cx: float, cy: float, cz: float, lx: float, wy: float, hz: float, n_top: bool = True):
    """构建严格比例长方体磁铁，最大面 (lx×wy 或沿指定方向) 分别着色 N 红 / S 蓝。"""
    # 这里 lx=20 (X), wy=10 (Y), hz=5 (Z): 最大面是 Z 顶面与 Z 底面 (20×10 mm)
    x0, x1 = cx - lx / 2.0, cx + lx / 2.0
    y0, y1 = cy - wy / 2.0, cy + wy / 2.0
    z0, z1 = cz - hz / 2.0, cz + hz / 2.0
    body = make_box_poly(x0, x1, y0, y1, z0 + 0.12, z1 - 0.12)
    top_cap = make_box_poly(x0, x1, y0, y1, z1 - 0.12, z1)
    bot_cap = make_box_poly(x0, x1, y0, y1, z0, z0 + 0.12)
    c_top = MAT_MAG_N if n_top else MAT_MAG_S
    c_bot = MAT_MAG_S if n_top else MAT_MAG_N
    return body, (top_cap, c_top), (bot_cap, c_bot)


def render_rotor_magnet_guide():
    """图 1: docs/images/rotor_magnet_guide.png (VTK 真实比例 20×10×5 磁铁解剖 + 辨极 + 3D转子)."""
    # --- 左区 (780x820): 单块 20×10×5 真实比例磁铁 ---
    s1 = VTKScene(780, 820, bg=(0.985, 0.988, 0.992))
    body, (tcap, ct), (bcap, cb) = _build_single_magnet_faces_vtk(0, 0, 0, 20.0, 10.0, 5.0, n_top=True)
    s1.add_poly(body, MAT_MAG_GRAY, metallic=True, edge_opacity=0.35)
    s1.add_poly(tcap, ct, edge_opacity=0.35)
    s1.add_poly(bcap, cb, edge_opacity=0.35)
    s1.setup_camera_and_lights(azim_deg=-42.0, elev_deg=30.0, zoom=0.82, focal_shift=(0, 0, -1.0))
    im1 = s1.render_pil()
    d1 = ImageDraw.Draw(im1)
    # 投影关键点
    p_top = s1.project(0, 0, 2.5)
    p_bot = s1.project(2.0, -5.0, -2.5)
    p_len0, p_len1 = s1.project(-10.0, -6.5, -2.5), s1.project(10.0, -6.5, -2.5)
    p_wid0, p_wid1 = s1.project(11.5, -5.0, -2.5), s1.project(11.5, 5.0, -2.5)
    p_thk0, p_thk1 = s1.project(-11.5, 5.0, -2.5), s1.project(-11.5, 5.0, 2.5)

    draw_solid_arrow(d1, p_len0, p_len1, color=(30, 41, 59), width=3)
    draw_solid_arrow(d1, p_len1, p_len0, color=(30, 41, 59), width=3)
    draw_solid_arrow(d1, p_wid0, p_wid1, color=(15, 118, 110), width=3)
    draw_solid_arrow(d1, p_wid1, p_wid0, color=(15, 118, 110), width=3)
    draw_solid_arrow(d1, p_thk0, p_thk1, color=(185, 28, 28), width=3)
    draw_solid_arrow(d1, p_thk1, p_thk0, color=(185, 28, 28), width=3)

    draw_callout(
        d1, p_top, (30, 50), "N",
        ["20×10 mm 最大面 = 充磁面 (N/S 极)", "记号笔标在此面！内侧吸贴 M2 钢轮，外侧朝铁芯"],
        accent=(200, 30, 30),
    )
    draw_callout(
        d1, p_bot, (30, 680), "S",
        ["底面为另一磁极 (20×10 mm)", "与顶面 N/S 极性相反"],
        accent=(25, 80, 185),
    )
    draw_callout(
        d1, ((p_len0[0] + p_len1[0]) / 2, (p_len0[1] + p_len1[1]) / 2), (24, 540), None,
        ["20.0 mm 长边 → 沿轴向（前后方向）"],
        accent=(51, 65, 85),
    )
    draw_callout(
        d1, ((p_wid0[0] + p_wid1[0]) / 2, (p_wid0[1] + p_wid1[1]) / 2), (756, 480), None,
        ["10.0 mm 宽边 → 沿圆周切向", "卡在 P14 隔筋之间"],
        accent=(15, 118, 110), align="right",
    )
    draw_callout(
        d1, ((p_thk0[0] + p_thk1[0]) / 2, (p_thk0[1] + p_thk1[1]) / 2), (24, 210), None,
        ["5.0 mm 厚度 → 沿径向", "N→S 充磁厚度方向"],
        accent=(185, 28, 28),
    )

    # --- 中区 (780x820): 母铁吸斥辨极法 + 桌面分列 6N + 6S ---
    s2 = VTKScene(780, 820, bg=(0.985, 0.988, 0.992))
    # 上排：母铁(下, N朝上) + 待测磁铁(上, S朝下吸合, N朝上)
    b_m, (t_m, ct_m), (bo_m, cb_m) = _build_single_magnet_faces_vtk(-8.0, 0, 14.0, 20.0, 10.0, 5.0, n_top=True)
    b_t, (t_t, ct_t), (bo_t, cb_t) = _build_single_magnet_faces_vtk(-8.0, 0, 20.5, 20.0, 10.0, 5.0, n_top=True)
    for b, (tc, c1), (bc, c2) in [(b_m, (t_m, ct_m), (bo_m, cb_m)), (b_t, (t_t, ct_t), (bo_t, cb_t))]:
        s2.add_poly(b, MAT_MAG_GRAY, metallic=True, edge_opacity=0.35)
        s2.add_poly(tc, c1, edge_opacity=0.35)
        s2.add_poly(bc, c2, edge_opacity=0.35)

    # 下排：桌面分列 6 N + 6 S（间距拉开防碎防夹手）
    for i in range(6):
        dx = -28.0 + (i % 3) * 14.0
        dy = -16.0 - (i // 3) * 14.0
        b, (tc, c1), (bc, c2) = _build_single_magnet_faces_vtk(dx, dy, -10.0, 10.0, 6.0, 3.0, n_top=True)
        s2.add_poly(b, MAT_MAG_GRAY, edge_opacity=0.3)
        s2.add_poly(tc, c1, edge_opacity=0.3)
    for i in range(6):
        dx = 16.0 + (i % 3) * 14.0
        dy = -16.0 - (i // 3) * 14.0
        b, (tc, c1), (bc, c2) = _build_single_magnet_faces_vtk(dx, dy, -10.0, 10.0, 6.0, 3.0, n_top=False)
        s2.add_poly(b, MAT_MAG_GRAY, edge_opacity=0.3)
        s2.add_poly(tc, c1, edge_opacity=0.3)

    s2.setup_camera_and_lights(azim_deg=-52.0, elev_deg=34.0, zoom=0.95)
    im2 = s2.render_pil()
    d2 = ImageDraw.Draw(im2)
    draw_callout(
        d2, s2.project(-8.0, 0, 23.0), (24, 38), "1",
        ["母铁吸斥辨极法（20×10 最大面相吸）", "母铁 N 朝上 → 吸住的底面必为 S，背面标 N", "翻面即得 S 朝外组！"],
        accent=(185, 28, 28),
    )
    draw_callout(
        d2, s2.project(-8.0, 0, 14.0), (756, 200), "2",
        ["母铁（任意固定一面为 N）", "6 块标 N · 6 块标 S"],
        accent=(30, 64, 175), align="right",
    )
    draw_callout(
        d2, s2.project(-14.0, -23.0, -8.5), (24, 650), "N",
        ["6 块 N 朝外组", "桌面间隔 ≥ 5 cm 摆放！"],
        accent=(200, 30, 30),
    )
    draw_callout(
        d2, s2.project(30.0, -23.0, -8.5), (756, 650), "S",
        ["6 块 S 朝外组", "严禁直接对撞吸合防碎防夹手"],
        accent=(25, 80, 185), align="right",
    )

    # --- 右区 (840x820): M2 + P14 + 12 块交替磁铁（几块略拉出演示轴向推入）---
    s3 = VTKScene(840, 820, bg=(0.985, 0.988, 0.992))
    s3.add_poly(get_part_poly("M2", pm.build_M2_rotor_yoke_flywheel), MAT_STEEL, metallic=True)
    s3.add_poly(get_part_poly("P14", pp.build_P14_rotor_magnet_cage), MAT_STATOR, opacity=0.92)
    mx0 = MAGNET_X[0]
    pull_out_idx = {1, 2, 11}
    for i in range(GEN_NUM_POLES):
        ang_deg = i * (360.0 / GEN_NUM_POLES)
        dx_pull = 16.0 if i in pull_out_idx else 0.0
        mag = (
            cq.Workplane("YZ")
            .workplane(offset=mx0 + dx_pull)
            .center(MAGNET_R_IN + MAGNET_THICK / 2.0, 0.0)
            .rect(MAGNET_THICK, MAGNET_WIDTH)
            .extrude(MAGNET_LEN)
            .rotate((0, 0, 0), (1, 0, 0), ang_deg)
            .translate((0.0, Y_OUT, Z_SHAFT))
        )
        col = MAT_MAG_N if i % 2 == 0 else MAT_MAG_S
        s3.add_poly(cq_to_vtk_polydata(mag, tol=0.05), col, edge_opacity=0.32)

    s3.setup_camera_and_lights(azim_deg=32.0, elev_deg=20.0, zoom=0.88)
    im3 = s3.render_pil()
    d3 = ImageDraw.Draw(im3)
    # 爆炸推入箭头
    for idx in [1, 2]:
        ang = math.radians(idx * 30.0)
        r_m = MAGNET_R_IN + MAGNET_THICK / 2.0
        ym = Y_OUT + r_m * math.cos(ang)
        zm = Z_SHAFT + r_m * math.sin(ang)
        draw_dashed_arrow(d3, s3.project(mx0 + MAGNET_LEN + 18.0, ym, zm), s3.project(mx0 + MAGNET_LEN + 1.0, ym, zm), color=(211, 84, 0), width=3)

    draw_callout(
        d3, s3.project(168.0, Y_OUT + 31.0, Z_SHAFT), (24, 36), "①",
        ["12 极 N-S-N-S 交替排布", "沿 20 mm 轴向依次推入 P14 槽"],
        accent=(200, 30, 30),
    )
    draw_callout(
        d3, s3.project(158.0, Y_OUT, Z_SHAFT + 33.8), (816, 110), "②",
        ["P14 保持架 + M2 导磁钢轮", "外圈缠 1 圈胶带 (~0.15 mm) 防甩飞"],
        accent=(49, 46, 129), align="right",
    )
    draw_callout(
        d3, s3.project(158.0, Y_OUT - 31.0, Z_SHAFT - 10.0), (24, 670), "③",
        ["参考磁铁绕圈 12 次“斥-吸”复检", "必须严格交替斥/吸，无连续同极"],
        accent=(15, 118, 110),
    )

    # 拼合 2400×950 终图
    canvas = Image.new("RGB", (2400, 950), (248, 250, 252))
    canvas.paste(im1, (0, 90))
    canvas.paste(im2, (780, 90))
    canvas.paste(im3, (1560, 90))
    dc = ImageDraw.Draw(canvas)
    dc.line([(780, 90), (780, 910)], fill=(203, 213, 225), width=2)
    dc.line([(1560, 90), (1560, 910)], fill=(203, 213, 225), width=2)

    # 子区标题条
    f_sec = _font(20, bold=True)
    for sx, txt in [(24, "A. 单块 20×10×5 mm 磁铁真实比例解剖"), (804, "B. 母铁吸斥辨极法与桌面防撞分列"), (1584, "C. 12 极转子交替装入与复检")]:
        dc.text((sx, 98), txt, font=f_sec, fill=(30, 41, 59))

    canvas = draw_header_footer(
        canvas,
        "磁铁指南",
        "12 极转子钕铁硼磁铁 (20×10×5 mm) 辨极、排布与防错指南",
        "先用母铁在 20×10 mm 最大充磁面标出 6N+6S → 沿轴向推入 P14 槽 → 外圈胶带绑扎 → 绕圈 12 次斥吸复检",
        "安全警告：20×10×5 N52 强磁对撞极易碎裂飞溅或夹伤手指！桌面分组必须间隔 ≥ 5 cm。",
    )
    out = OUT_IMG_DIR / "rotor_magnet_guide.png"
    canvas.save(out, dpi=(200, 200))
    print(f"[OK] {out.relative_to(ROOT_DIR)}")


def render_step01_heat_inserts():
    """图 2: step01_heat_inserts_3d.png — 全机热熔铜螺母压装 3D 总览图 (M4=37, M3=34)."""
    s = VTKScene(1800, 1050)
    # 主箱体三件适当拉开爆炸，便于看清所有压装面
    s.add_poly(get_part_poly("P5A", pp.build_P5A_housing_base), MAT_HOUSING, offset=(0, 0, -45))
    s.add_poly(get_part_poly("P5B", pp.build_P5B_housing_front_wall), MAT_HOUSING, offset=(-65, 0, 0))
    s.add_poly(get_part_poly("P5C", pp.build_P5C_housing_rear_wall), MAT_HOUSING, offset=(65, 0, 0))

    # P6A / P6B 拉向后右
    s.add_poly(get_part_poly("P6A", pp.build_P6A_stator_ring), MAT_STATOR, offset=(160, 65, 0))
    s.add_poly(get_part_poly("P6B", pp.build_P6B_electronics_console), MAT_STATOR, offset=(160, -85, 0))

    # P1 / P2 / P4 / P8A / P9_arm 错开平铺在左前/上方，确保零遮挡
    off_p1 = (-155.0, -90.0, 95.0)
    off_p2 = (-145.0, -135.0, 115.0)
    off_p4 = (-205.0, -210.0, 20.0)
    off_p8a = (-10.0, 0.0, 75.0)
    off_p9 = (-205.0, -125.0, -45.0)

    s.add_poly(get_part_poly("P1", pp.build_P1_gear_Z64_input), MAT_GEAR, offset=off_p1)
    s.add_poly(get_part_poly("P2", pp.build_P2_gear_Z17_stage1), MAT_GEAR, offset=off_p2)
    s.add_poly(get_part_poly("P4", pp.build_P4_output_gear_cluster), MAT_GEAR, offset=off_p4)
    s.add_poly(get_part_poly("P8A", pp.build_P8A_shift_slider), MAT_SHIFTER, offset=off_p8a)
    s.add_poly(get_part_poly("P9_arm", pp.build_P9_crank_arm), MAT_CRANK, offset=off_p9)

    # 在关键热熔孔位放置红(M4)/蓝(M3)铜螺母指示柱
    # P5A: 3前+3后 M4, 2左+2右 M3
    for hy in P5_BASE_JOINT_YS:
        s.add_poly(make_cyl_x_poly(-14, -4, hy, -41, 6.2), MAT_M4_RED, edges=False)
        s.add_poly(make_cyl_x_poly(124, 134, hy, -41, 6.2), MAT_M4_RED, edges=False)
    for hx in (30.0, 90.0):
        s.add_poly(make_cyl_x_poly(hx - 2, hx + 2, -166, -41, 5.0), MAT_M3_BLUE, edges=False)
        s.add_poly(make_cyl_x_poly(hx - 2, hx + 2, 127, -41, 5.0), MAT_M3_BLUE, edges=False)

    # P5C +X面 4 P6A + 4 P6B M4
    for hy, hz in P6A_FLANGE_HOLES_YZ:
        s.add_poly(make_cyl_x_poly(197, 207, hy, hz, 6.2), MAT_M4_RED, edges=False)
    for hy, hz in P6B_MOUNT_HOLES_YZ:
        s.add_poly(make_cyl_x_poly(197, 207, hy, hz, 6.2), MAT_M4_RED, edges=False)

    # P6A 9×M3 背面轴向侧顶螺母 (X=178 端面, R=62.5 mm)
    for i in range(GEN_NUM_SLOTS):
        ang = math.radians(i * 40.0)
        yc = Y_OUT + 65 + 62.5 * math.cos(ang)
        zc = Z_SHAFT + 62.5 * math.sin(ang)
        s.add_poly(make_cyl_x_poly(176.0 + 160.0, 183.0 + 160.0, yc, zc, 5.0), MAT_M3_BLUE, edges=False)

    # P4 套筒 2×M4 指示点
    s.add_poly(make_sphere_poly(43.0 + off_p4[0], Y_OUT + off_p4[1], Z_SHAFT + 14.0 + off_p4[2], 6.0), MAT_M4_RED, edges=False)
    s.add_poly(make_sphere_poly(75.5 + off_p4[0], Y_OUT + off_p4[1], Z_SHAFT + 14.0 + off_p4[2], 6.0), MAT_M4_RED, edges=False)
    # P9_arm 抱紧+顶丝 2×M4 指示点
    s.add_poly(make_sphere_poly(-32.0 + off_p9[0], Y_IN + 12.0 + off_p9[1], Z_SHAFT + off_p9[2], 6.0), MAT_M4_RED, edges=False)

    s.setup_camera_and_lights(azim_deg=-48.0, elev_deg=26.0, zoom=0.92)
    im = s.render_pil()
    d = ImageDraw.Draw(im)

    draw_callout(d, s.project(23.0 + off_p1[0], Y_IN + off_p1[1], Z_SHAFT + 16.0 + off_p1[2]), (28, 112), "1", ["P1 轮毂：3×M4 (红)", "120° 均布 · 径向压入"], accent=(200, 30, 30))
    draw_callout(d, s.project(19.9 + off_p2[0], Y_MID + off_p2[1], Z_SHAFT + 12.0 + off_p2[2]), (28, 225), "2", ["P2 轮毂：3×M3 (蓝)", "120° 均布 · 径向压入"], accent=(25, 80, 185))
    draw_callout(d, s.project(59.0 + off_p4[0], Y_OUT + off_p4[1], Z_SHAFT + 14.0 + off_p4[2]), (28, 430), "3", ["P4 套筒：2×M4 (红)", "顶丝锁输出轴"], accent=(200, 30, 30))
    draw_callout(d, s.project(-32.0 + off_p9[0], Y_IN + 12.0 + off_p9[1], Z_SHAFT + off_p9[2]), (28, 720), "4", ["P9 曲柄：2×M4 (红)", "抱紧耳+径向顶丝"], accent=(200, 30, 30))

    draw_callout(d, s.project(-73, -20, 80), (380, 110), "5", ["P5B 前壁：8×M4 + 6×M3", "内侧压 M4，顶/左右压 M3"], accent=(200, 30, 30))
    draw_callout(d, s.project(45, 0, 220), (960, 110), "6", ["P8A 滑块：2×M3 (蓝)", "水平压入同轴孔"], accent=(25, 80, 185))
    draw_callout(d, s.project(60, -20, -41), (620, 890), "7", ["P5A 底板：前后 6×M4 (红) + 左右 4×M3 (蓝)"], accent=(200, 30, 30))

    draw_callout(d, s.project(197, 20, 80), (1770, 130), "8", ["P5C 后壁：16×M4 + 6×M3", "含 P13 8贯通 + P6A 4 + P6B 4"], accent=(200, 30, 30), align="right")
    draw_callout(d, s.project(178.0 + 160.0, Y_OUT + 65 + 62.5, Z_SHAFT), (1770, 330), "9", ["P6A 定子环背面：9×M3 (90°侧顶铁芯)"], accent=(25, 80, 185), align="right")
    draw_callout(d, s.project(332, -150, 40), (1770, 740), "10", ["P6B 电控盒：4×M3 (蓝)", "盒底压入固定 5×7 洞洞板"], accent=(25, 80, 185), align="right")

    im = draw_header_footer(
        im,
        "STEP 01",
        "全机热熔铜螺母压装 3D 总览图（红 = M4 共 37 颗 · 蓝 = M3 共 34 颗）",
        "烙铁 210~230°C 垂直缓慢压入，趁热用平板压平端面；严禁斜压或堵死通孔！",
        "总计核对：M4 = 37 颗 (P5A 6 + P5B 8 + P5C 16 + P1 3 + P4 2 + P9 2)  |  M3 = 34 颗 (P2 3 + P5A 4 + P5B 6 + P5C 6 + P6A 9 + P6B 4 + P8A 2)",
    )
    out = OUT_STEPS_DIR / "step01_heat_inserts_3d.png"
    im.save(out, dpi=(200, 200))
    print(f"[OK] {out.relative_to(ROOT_DIR)}")


def render_step02_bearings():
    """图 3: step02_bearings_3d.png — 6 颗 6000-2RS 轴承压入 P12 / P13 3D 爆炸图."""
    s = VTKScene(1800, 1050)
    s.add_poly(get_part_poly("P12", pp.build_P12_bearing_plate_front_printed), MAT_HOUSING, offset=(-40, 0, 0))
    s.add_poly(get_part_poly("P13", pp.build_P13_bearing_plate_rear_printed), MAT_HOUSING, offset=(40, 0, 0))

    # 6 颗 6000-2RS 轴承（向各自外侧爆炸拉开 45 mm）
    for y in (Y_IN, Y_MID, Y_OUT):
        # 前轴承：实际在 [-8, 0]，爆炸至 [-85, -77]
        s.add_poly(make_cyl_x_poly(-85, -77, y, Z_SHAFT, BEARING_6000_OD), MAT_BEARING, metallic=True)
        s.add_poly(make_cyl_x_poly(-85.3, -76.7, y, Z_SHAFT, BEARING_6000_ID), MAT_STEEL, metallic=True)
        # 后轴承：实际在 [120, 128]，爆炸至 [197, 205]
        s.add_poly(make_cyl_x_poly(197, 205, y, Z_SHAFT, BEARING_6000_OD), MAT_BEARING, metallic=True)
        s.add_poly(make_cyl_x_poly(196.7, 205.3, y, Z_SHAFT, BEARING_6000_ID), MAT_STEEL, metallic=True)

    s.setup_camera_and_lights(azim_deg=-45.0, elev_deg=22.0, zoom=0.95)
    im = s.render_pil()
    d = ImageDraw.Draw(im)

    for y in (Y_IN, Y_MID, Y_OUT):
        draw_dashed_arrow(d, s.project(-75, y, Z_SHAFT), s.project(-45, y, Z_SHAFT), color=(211, 84, 0), width=3)
        draw_dashed_arrow(d, s.project(195, y, Z_SHAFT), s.project(165, y, Z_SHAFT), color=(211, 84, 0), width=3)

    draw_callout(d, s.project(-81, Y_IN, Z_SHAFT + 13), (30, 140), "①", ["3× 6000-2RS 前轴承", "ID=10 · OD=26 · W=8 mm", "从外侧压入 P12，向外凸出 4.0 mm"], accent=(211, 84, 0))
    draw_callout(d, s.project(-42, Y_MID, Z_SHAFT + 60), (420, 120), "②", ["P12 前轴承基准板", "（若做铝件则为 M4A）"], accent=(30, 64, 175))
    draw_callout(d, s.project(162, Y_MID, Z_SHAFT + 60), (1380, 120), "③", ["P13 后轴承基准板", "（若做铝件则为 M4B）"], accent=(30, 64, 175), align="right")
    draw_callout(d, s.project(201, Y_OUT, Z_SHAFT + 13), (1770, 650), "④", ["3× 6000-2RS 后轴承", "从外侧压入 P13，向外凸出 4.0 mm"], accent=(211, 84, 0), align="right")

    im = draw_header_footer(
        im,
        "STEP 02",
        "6 颗 6000-2RS 深沟球轴承压入 P12 / P13 基准板 3D 爆炸图",
        "轴承宽 8.0 mm，基准板厚 4.0 mm —— 压平内侧后，外侧必然凸出 4.0 mm 以嵌入 P5B/P5C 轴承窝",
        "防装坏铁律：只准用套筒压轴承【外圈】！严禁敲击内圈或防尘盖，否则滚道压痕卡死。",
    )
    out = OUT_STEPS_DIR / "step02_bearings_3d.png"
    im.save(out, dpi=(200, 200))
    print(f"[OK] {out.relative_to(ROOT_DIR)}")


def render_step03_shafts():
    """图 4: step03_shafts_3d.png — 三轴系预组装 3D 爆炸三联图."""
    s = VTKScene(1800, 1050)
    # 沿 Y 轴明显拉开三根轴系，便于清晰展示各自爆炸零件
    dy_in, dy_mid, dy_out = -60.0, 0.0, 70.0

    # --- 1) S_in 系 ---
    s.add_poly(get_part_poly("S_in", pm.build_REF_input_shaft), MAT_STEEL, metallic=True, offset=(0, dy_in, 0))
    p19_solids = pp.build_P19_M1_groove_spacers().val().Solids()
    p19_in = cq_to_vtk_polydata(p19_solids[0])
    p19_mid = cq_to_vtk_polydata(p19_solids[1])
    s.add_poly(p19_in, MAT_CRANK, offset=(-25, dy_in, 0))
    s.add_poly(get_part_poly("P1", pp.build_P1_gear_Z64_input), MAT_GEAR, offset=(45, dy_in, 0))
    s.add_poly(make_cyl_x_poly(-25, -20, Y_IN + dy_in, Z_SHAFT, 18.0), MAT_RING, metallic=True)

    # --- 2) M1 系 ---
    s.add_poly(get_part_poly("M1", pm.build_M1_intermediate_sliding_shaft), MAT_STEEL, metallic=True, offset=(0, dy_mid, 0))
    s.add_poly(p19_mid, MAT_CRANK, offset=(-28, dy_mid, 0))
    s.add_poly(get_part_poly("P2", pp.build_P2_gear_Z17_stage1), MAT_GEAR, offset=(-5, dy_mid, 0))
    s.add_poly(get_part_poly("P3", pp.build_P3_triple_sliding_cluster), MAT_GEAR, offset=(85, dy_mid, 0))

    # --- 3) S_out 系 ---
    s.add_poly(get_part_poly("S_out", pm.build_REF_output_shaft), MAT_STEEL, metallic=True, offset=(0, dy_out, 0))
    s.add_poly(get_part_poly("P4", pp.build_P4_output_gear_cluster), MAT_GEAR, offset=(30, dy_out, 0))
    s.add_poly(make_cyl_x_poly(-5, 0, Y_OUT + dy_out, Z_SHAFT, 18.0), MAT_RING, metallic=True)

    s.setup_camera_and_lights(azim_deg=-42.0, elev_deg=26.0, zoom=0.98)
    im = s.render_pil()
    d = ImageDraw.Draw(im)

    # 爆炸箭头
    draw_dashed_arrow(d, s.project(45, Y_IN + dy_in, Z_SHAFT), s.project(15, Y_IN + dy_in, Z_SHAFT), color=(211, 84, 0), width=3)
    draw_dashed_arrow(d, s.project(115, Y_MID + dy_mid, Z_SHAFT), s.project(65, Y_MID + dy_mid, Z_SHAFT), color=(211, 84, 0), width=3)
    draw_dashed_arrow(d, s.project(75, Y_OUT + dy_out, Z_SHAFT), s.project(50, Y_OUT + dy_out, Z_SHAFT), color=(211, 84, 0), width=3)

    draw_callout(d, s.project(-22, Y_IN + dy_in, Z_SHAFT), (24, 120), "①", ["输入轴系：S_in (166 mm)", "Ø10 固定环 + P19 (5.9 mm) + P1 (64T)", "P1 轮毂朝 +X · 3×M4×12 锁紧"], accent=(211, 84, 0))
    draw_callout(d, s.project(60, Y_IN + dy_in, Z_SHAFT - 40), (30, 740), None, ["P1 轮毂朝 +X (右)", "不可装反！"], accent=(185, 28, 28))

    draw_callout(d, s.project(10, Y_MID + dy_mid, Z_SHAFT + 18), (620, 110), "②", ["中间轴系：M1 (136 mm 无槽)", "P19 (5.9 mm) + P2 (17T 轮毂朝+X顶粗段, 3×M3×8)"], accent=(30, 64, 175))
    draw_callout(d, s.project(135, Y_MID + dy_mid, Z_SHAFT + 45), (1080, 750), "③", ["P3 从右端滑入单 D 段", "35T 朝左(-X) / 53T 朝右(+X)"], accent=(185, 28, 28))

    draw_callout(d, s.project(95, Y_OUT + dy_out, Z_SHAFT + 35), (1770, 120), "④", ["输出轴系：S_out (198 mm 单D)", "P4 (35T 朝左 / 17T 朝右)", "2×M4×6 顶丝 + 仅左侧装Ø10固定环（右侧留空避空挡53T）"], accent=(15, 118, 110), align="right")

    im = draw_header_footer(
        im,
        "STEP 03",
        "三轴系预组装 3D 爆炸三联图 (S_in / M1 / S_out)",
        "依次预装隔套 P19、一级齿轮 P1/P2、二级齿轮 P3/P4 与 Ø10 固定环；P3 必须从 M1 右端滑入！",
        "防装反铁律：P1/P2 轮毂均朝 +X；P3 齿数 35T 朝左 / 53T 朝右；P4 齿数 35T 朝左 / 17T 朝右。",
    )
    out = OUT_STEPS_DIR / "step03_shafts_3d.png"
    im.save(out, dpi=(200, 200))
    print(f"[OK] {out.relative_to(ROOT_DIR)}")


def render_step04_gearbox_closure():
    """图 5: step04_gearbox_closure_3d.png — 合箱 3D 爆炸图."""
    s = VTKScene(1800, 1050)
    # 齿轮轴系保持在中间
    for key, fn, col, met in [
        ("S_in", pm.build_REF_input_shaft, MAT_STEEL, True),
        ("M1", pm.build_M1_intermediate_sliding_shaft, MAT_STEEL, True),
        ("S_out", pm.build_REF_output_shaft, MAT_STEEL, True),
        ("P1", pp.build_P1_gear_Z64_input, MAT_GEAR, False),
        ("P2", pp.build_P2_gear_Z17_stage1, MAT_GEAR, False),
        ("P3", pp.build_P3_triple_sliding_cluster, MAT_GEAR, False),
        ("P4", pp.build_P4_output_gear_cluster, MAT_GEAR, False),
        ("P19", pp.build_P19_M1_groove_spacers, MAT_CRANK, False),
    ]:
        s.add_poly(get_part_poly(key, fn), col, metallic=met)

    # P12 / P13 稍微拉开
    s.add_poly(get_part_poly("P12", pp.build_P12_bearing_plate_front_printed), MAT_HOUSING, offset=(-40, 0, 0))
    s.add_poly(get_part_poly("P13", pp.build_P13_bearing_plate_rear_printed), MAT_HOUSING, offset=(40, 0, 0))

    # P5B / P5C 进一步拉开
    s.add_poly(get_part_poly("P5B", pp.build_P5B_housing_front_wall), MAT_HOUSING, offset=(-105, 0, 0))
    s.add_poly(get_part_poly("P5C", pp.build_P5C_housing_rear_wall), MAT_HOUSING, offset=(105, 0, 0))

    # P5A 底板下移爆炸
    s.add_poly(get_part_poly("P5A", pp.build_P5A_housing_base), MAT_HOUSING, offset=(0, 0, -75))

    s.setup_camera_and_lights(azim_deg=-45.0, elev_deg=24.0, zoom=0.95)
    im = s.render_pil()
    d = ImageDraw.Draw(im)

    draw_dashed_arrow(d, s.project(-105, Y_MID, Z_SHAFT), s.project(-45, Y_MID, Z_SHAFT), color=(211, 84, 0), width=3)
    draw_dashed_arrow(d, s.project(225, Y_MID, Z_SHAFT), s.project(165, Y_MID, Z_SHAFT), color=(211, 84, 0), width=3)
    draw_dashed_arrow(d, s.project(60, Y_MID, -68), s.project(60, Y_MID, 0), color=(211, 84, 0), width=3)

    draw_callout(d, s.project(-112, -80, 120), (28, 130), "①", ["P5B 前壁扣合 P12", "8×M4×16 从外侧锁紧"], accent=(30, 64, 175))
    draw_callout(d, s.project(50, -50, 100), (680, 110), "②", ["三轴系合入 P12 / P13", "确认空档与 1/2/3 档转动顺滑"], accent=(211, 84, 0))
    draw_callout(d, s.project(232, 60, 120), (1770, 130), "③", ["P5C 后壁扣合 P13", "8×M4×16 从外侧锁紧"], accent=(30, 64, 175), align="right")
    draw_callout(d, s.project(60, -30, -70), (920, 880), "④", ["整体落位 P5A 底板", "前后各 3×M4×16 (共 6 颗) 锁紧"], accent=(15, 118, 110), align="center")

    im = draw_header_footer(
        im,
        "STEP 04",
        "主箱体合箱 3D 爆炸图（三轴合入 P12/P13 → 扣 P5B/P5C → 落位 P5A）",
        "先将三轴穿入 P12/P13 轴承 → 前后扣合 P5B/P5C 拧 16×M4×16 → 落位 P5A 底板拧 6×M4×16",
        "合箱前必检：手动拨动 P3 滑移，确认一级 64T/17T 与二级 3 档啮合均无轴向干涉再拧紧！",
    )
    out = OUT_STEPS_DIR / "step04_gearbox_closure_3d.png"
    im.save(out, dpi=(200, 200))
    print(f"[OK] {out.relative_to(ROOT_DIR)}")


def render_step05_shifter_acrylic():
    """图 6: step05_shifter_acrylic_3d.png — 换挡机构 & 三面透明亚克力 3D 分层爆炸图."""
    s = VTKScene(1800, 1050)
    # 主箱体作为参考基底
    s.add_poly(get_part_poly("P5A", pp.build_P5A_housing_base), MAT_HOUSING, opacity=0.85)
    s.add_poly(get_part_poly("P5B", pp.build_P5B_housing_front_wall), MAT_HOUSING, opacity=0.85)
    s.add_poly(get_part_poly("P5C", pp.build_P5C_housing_rear_wall), MAT_HOUSING, opacity=0.85)
    s.add_poly(get_part_poly("P3", pp.build_P3_triple_sliding_cluster), MAT_GEAR, opacity=0.75)

    # ① P11 拨叉 (略上移)
    s.add_poly(get_part_poly("P11", pp.build_P11_shift_fork_printed), MAT_SHIFTER, offset=(0, 0, 22))
    # ② Ø6×128 导杆 + P8A 滑块 + P17 定位条 + 钢珠
    s.add_poly(get_part_poly("Rod", pm.build_REF_shift_rod), MAT_STEEL, metallic=True, offset=(0, 0, 48))
    s.add_poly(get_part_poly("P8A", pp.build_P8A_shift_slider), MAT_SHIFTER, offset=(0, 0, 52))
    s.add_poly(get_part_poly("P17", pp.build_P17_detent_bar), MAT_SHIFTER, offset=(0, 25, 48))
    s.add_poly(make_sphere_poly(56.0, 15.0, 145.0 + 48, 4.5), MAT_RING, metallic=True)

    # ③ 顶面透明亚克力
    s.add_poly(get_part_poly("Acr_top", pm.build_REF_acrylic_lid), MAT_ACRYLIC, opacity=0.35, offset=(0, 0, 95))
    # ④ P7 压条
    s.add_poly(get_part_poly("P7", pp.build_P7_shift_gate_top_rail), MAT_SHIFTER, offset=(0, 0, 138))
    # ⑤ P8B 球头 (最后装)
    s.add_poly(get_part_poly("P8B", pp.build_P8B_shift_knob), MAT_SHIFTER, offset=(0, 0, 185))

    # ⑥ 左右透明亚克力侧板
    s.add_poly(get_part_poly("Acr_L", pm.build_REF_acrylic_left), MAT_ACRYLIC, opacity=0.35, offset=(0, -65, 0))
    s.add_poly(get_part_poly("Acr_R", pm.build_REF_acrylic_right), MAT_ACRYLIC, opacity=0.35, offset=(0, 65, 0))

    s.setup_camera_and_lights(azim_deg=-50.0, elev_deg=26.0, zoom=0.92, focal_shift=(0, 0, 45))
    im = s.render_pil()
    d = ImageDraw.Draw(im)

    draw_dashed_arrow(d, s.project(56, 0, 355), s.project(56, 0, 295), color=(211, 84, 0), width=3)
    draw_dashed_arrow(d, s.project(60, -225, 80), s.project(60, -165, 80), color=(211, 84, 0), width=3)
    draw_dashed_arrow(d, s.project(60, 185, 80), s.project(60, 125, 80), color=(211, 84, 0), width=3)

    draw_callout(d, s.project(56, 0, 130), (28, 120), "①", ["P11 换挡拨叉", "先卡入 P3 腰槽"], accent=(142, 36, 170))
    draw_callout(d, s.project(56, 25, 193), (28, 250), "②", ["Ø6×128 导杆 + P8A + P17", "装入剪短弹簧与 Ø4.5 钢珠"], accent=(142, 36, 170))
    draw_callout(d, s.project(10, -80, 252), (28, 390), "③", ["顶面透明亚克力 (4×M3×8)", "先扣顶盖，注意 P8A 顶杆穿槽"], accent=(14, 116, 144))

    draw_callout(d, s.project(75, 0, 302), (1770, 240), "④", ["P7 换挡压条 (4×M3×16)", "压在顶面亚克力上方"], accent=(142, 36, 170), align="right")
    draw_callout(d, s.project(56, 0, 370), (1770, 110), "⑤", ["最后装 P8B 球头 (1×M3×12)", "穿过 P7 槽后再锁球头！"], accent=(185, 28, 28), align="right")
    draw_callout(d, s.project(60, -225, 90), (28, 760), "⑥", ["左透明亚克力侧板 (6×M3×8)"], accent=(14, 116, 144))
    draw_callout(d, s.project(60, 185, 90), (1770, 760), "⑥", ["右透明亚克力侧板 (6×M3×8)", "左右共 12×M3×8 封箱"], accent=(14, 116, 144), align="right")

    im = draw_header_footer(
        im,
        "STEP 05",
        "换挡机构 & 三面透明亚克力 3D 分层爆炸图",
        "严格顺序：① P11 → ② 导杆/P8A/P17/弹簧钢珠 → ③ 顶亚克力 → ④ P7 压条 → ⑤ 最后装 P8B 球头 → ⑥ 左右亚克力",
        "顺序红线：P8B 球头必须【最后】安装！若先装 P8B，顶面亚克力与 P7 压条将无法套入。",
    )
    out = OUT_STEPS_DIR / "step05_shifter_acrylic_3d.png"
    im.save(out, dpi=(200, 200))
    print(f"[OK] {out.relative_to(ROOT_DIR)}")


def render_step06_rotor_magnets():
    """图 7: step06_rotor_magnets_3d.png — 12 极转子 3D 爆炸图."""
    s = VTKScene(1800, 1050)
    s.add_poly(get_part_poly("S_out", pm.build_REF_output_shaft), MAT_STEEL, metallic=True)
    s.add_poly(get_part_poly("P5C", pp.build_P5C_housing_rear_wall), MAT_HOUSING, opacity=0.45)

    # M2 + P14 在中间
    s.add_poly(get_part_poly("M2", pm.build_M2_rotor_yoke_flywheel), MAT_STEEL, metallic=True, offset=(35, 0, 0))
    s.add_poly(get_part_poly("P14", pp.build_P14_rotor_magnet_cage), MAT_STATOR, offset=(75, 0, 0))

    # 12 块交替红N/蓝S 磁铁沿轴向拉开
    mx0 = MAGNET_X[0]
    for i in range(GEN_NUM_POLES):
        ang_deg = i * (360.0 / GEN_NUM_POLES)
        mag = (
            cq.Workplane("YZ")
            .workplane(offset=mx0 + 120.0)
            .center(MAGNET_R_IN + MAGNET_THICK / 2.0, 0.0)
            .rect(MAGNET_THICK, MAGNET_WIDTH)
            .extrude(MAGNET_LEN)
            .rotate((0, 0, 0), (1, 0, 0), ang_deg)
            .translate((0.0, Y_OUT, Z_SHAFT))
        )
        col = MAT_MAG_N if i % 2 == 0 else MAT_MAG_S
        s.add_poly(cq_to_vtk_polydata(mag, tol=0.05), col)

    # P14B 压盖 + 3×M3×8 + 尾端 Ø10 固定环
    s.add_poly(get_part_poly("P14B", pp.build_P14B_magnet_retainer_cap), MAT_STATOR, offset=(165, 0, 0))
    for ang_d in P14B_HOLE_ANGLES:
        ar = math.radians(ang_d)
        s.add_poly(
            make_cyl_x_poly(350, 358, Y_OUT + P14B_HOLE_R * math.cos(ar), Z_SHAFT + P14B_HOLE_R * math.sin(ar), 3.4),
            MAT_M3_BLUE,
            edges=False,
        )
    s.add_poly(make_cyl_x_poly(372, 378, Y_OUT, Z_SHAFT, 18.0), MAT_RING, metallic=True)

    s.setup_camera_and_lights(azim_deg=-40.0, elev_deg=22.0, zoom=0.95)
    im = s.render_pil()
    d = ImageDraw.Draw(im)

    draw_dashed_arrow(d, s.project(372, Y_OUT, Z_SHAFT), s.project(178, Y_OUT, Z_SHAFT), color=(211, 84, 0), width=3)

    draw_callout(d, s.project(140, Y_OUT, Z_SHAFT + 8), (30, 140), "①", ["S_out 右端 42 mm 单 D 段", "转子整体滑入并由单 D 传扭"], accent=(51, 65, 85))
    draw_callout(d, s.project(193, Y_OUT, Z_SHAFT + 28), (360, 120), "②", ["M2 导磁背铁飞轮", "Ø56×24 · 线切割单 D 孔"], accent=(30, 64, 175))
    draw_callout(d, s.project(233, Y_OUT, Z_SHAFT + 34), (780, 120), "③", ["P14 12 极保持架", "套在 M2 外圆"], accent=(49, 46, 129))
    draw_callout(d, s.project(278, Y_OUT, Z_SHAFT + 32), (1220, 120), "④", ["12 块 N/S 交替磁铁", "沿轴向滑入后外圈缠 1 圈胶带"], accent=(200, 30, 30))
    draw_callout(d, s.project(336, Y_OUT, Z_SHAFT + 32), (1770, 240), "⑤", ["P14B 压盖 + 3×M3×8", "锁住磁铁轴向不脱出"], accent=(49, 46, 129), align="right")
    draw_callout(d, s.project(375, Y_OUT, Z_SHAFT - 10), (1770, 740), "⑥", ["尾端 Ø10 固定环", "轴向限位锁紧在 S_out 末端"], accent=(30, 41, 59), align="right")

    im = draw_header_footer(
        im,
        "STEP 06",
        "12 极永磁转子 3D 爆炸装配图 (M2 + P14 + 12 磁铁 + P14B + 固定环)",
        "M2 套入单 D → P14 套 M2 → 12 磁铁 N-S-N-S 轴向滑入 → 胶带绑扎 → P14B 3×M3×8 封盖 → 尾端 Ø10 固定环",
        "装入前必须完成 12 次“斥-吸”复检；P14B 螺钉拧紧即可，勿过拧压裂薄环。",
    )
    out = OUT_STEPS_DIR / "step06_rotor_magnets_3d.png"
    im.save(out, dpi=(200, 200))
    print(f"[OK] {out.relative_to(ROOT_DIR)}")


def render_step07_stator_assembly():
    """图 8: step07_stator_assembly_3d.png — 9 槽定子 3D 爆炸图."""
    s = VTKScene(1800, 1050)
    s.add_poly(get_part_poly("P5C", pp.build_P5C_housing_rear_wall), MAT_HOUSING, opacity=0.70, offset=(-40, 0, 0))
    s.add_poly(get_part_poly("P6A", pp.build_P6A_stator_ring), MAT_STATOR, offset=(40, 0, 0))

    # 9 个绕好线的 P15 + 9 根 Ø10×30 铁芯径向向外爆炸拉开 + 9 颗 M3×8
    for i in range(GEN_NUM_SLOTS):
        ang_deg = i * (360.0 / GEN_NUM_SLOTS)
        ar = math.radians(ang_deg)
        dy_e = 48.0 * math.cos(ar)
        dz_e = 48.0 * math.sin(ar)

        bob = pp.build_P15_coil_bobbin(angle_deg=ang_deg)
        s.add_poly(cq_to_vtk_polydata(bob, tol=0.05), MAT_BOBBIN, offset=(40.0 + 0.35 * 40, 0.35 * dy_e, 0.35 * dz_e))

        # 铁芯沿径向向外拉出
        core = (
            cq.Workplane("XZ")
            .workplane(offset=-STATOR_CORE_R_IN)
            .center(0.0, 0.0)
            .circle(STATOR_CORE_DIA / 2.0)
            .extrude(-STATOR_CORE_LEN)
            .rotate((0, 0, 0), (1, 0, 0), ang_deg)
            .translate((X_GEN + 40.0, Y_OUT + dy_e, Z_SHAFT + dz_e))
        )
        s.add_poly(cq_to_vtk_polydata(core, tol=0.05), MAT_STEEL, metallic=True)

        # M3×8 从 P6A 敞开背面 (+X → -X) 沿轴向在 R=62.5 mm 处拧入的 3D 爆炸形态
        hy_scr = Y_OUT + 62.5 * math.cos(ar)
        hz_scr = Z_SHAFT + 62.5 * math.sin(ar)
        s.add_poly(make_cyl_x_poly(238.0, 246.0, hy_scr, hz_scr, 3.6), MAT_M3_BLUE, edges=False)
        s.add_poly(make_cyl_x_poly(246.0, 249.0, hy_scr, hz_scr, 5.5), MAT_M3_BLUE, edges=False)

    # 4×M4×16 锁 P6A 到 P5C
    for hy, hz in P6A_FLANGE_HOLES_YZ:
        s.add_poly(make_cyl_x_poly(150, 166, hy, hz, 4.2), MAT_M4_RED, edges=False)

    s.setup_camera_and_lights(azim_deg=34.0, elev_deg=22.0, zoom=0.92)
    im = s.render_pil()
    d = ImageDraw.Draw(im)

    for i in [0, 2, 5, 7]:
        ar = math.radians(i * 40.0)
        p_out = s.project(X_GEN + 40, Y_OUT + 115 * math.cos(ar), Z_SHAFT + 115 * math.sin(ar))
        p_in = s.project(X_GEN + 40, Y_OUT + 65 * math.cos(ar), Z_SHAFT + 65 * math.sin(ar))
        draw_dashed_arrow(d, p_out, p_in, color=(211, 84, 0), width=3)
    for i in [0, 2, 5, 7]:
        ar = math.radians(i * 40.0)
        hy_scr = Y_OUT + 62.5 * math.cos(ar)
        hz_scr = Z_SHAFT + 62.5 * math.sin(ar)
        draw_dashed_arrow(d, s.project(236.0, hy_scr, hz_scr), s.project(218.0, hy_scr, hz_scr), color=(25, 80, 185), width=3)

    # 精确计算无遮挡槽位实体的世界坐标中心作为引线锚点
    # ① P15 骨架 (选 i=2, ang=80° 上方)
    a_bob = math.radians(2 * 40.0)
    r_bob = 47.0
    p_bob = (
        X_GEN + 40.0 + 0.35 * 40.0,
        Y_OUT + (r_bob + 0.35 * 48.0) * math.cos(a_bob),
        Z_SHAFT + (r_bob + 0.35 * 48.0) * math.sin(a_bob),
    )
    # ② Ø10×30 铁芯 (选 i=1, ang=40° 右上方)
    a_core = math.radians(1 * 40.0)
    r_core = STATOR_CORE_R_IN + STATOR_CORE_LEN / 2.0
    p_core = (
        X_GEN + 40.0,
        Y_OUT + (r_core + 48.0) * math.cos(a_core),
        Z_SHAFT + (r_core + 48.0) * math.sin(a_core),
    )
    # ③ M3×8 背面轴向侧顶螺钉 (选 i=0, ang=0°, X=243.5, R=62.5)
    p_scr = (
        243.5,
        Y_OUT + 62.5,
        Z_SHAFT,
    )

    draw_callout(d, s.project(*p_bob), (28, 130), "①", ["9 个绕好线的 P15 骨架", "单槽 200 匝 Ø0.40 漆包线", "套在 Ø10×30 铁芯上"], accent=(180, 83, 9))
    draw_callout(d, s.project(*p_core), (28, 340), "②", ["9 根 Ø10×30 mm 铁芯", "从外向内径向插入 P6A 槽"], accent=(51, 65, 85))
    draw_callout(d, s.project(*p_scr), (1770, 520), "③", ["9颗M3×8从背面90°侧顶锁死铁芯", "铁芯内端与转子留 1.7 mm 气隙"], accent=(25, 80, 185), align="right")
    draw_callout(d, s.project(158, 114, 148), (1770, 140), "④", ["4×M4×16 锁到 P5C 后壁", "先盘绕转子确认无扫膛再拧死"], accent=(200, 30, 30), align="right")

    im = draw_header_footer(
        im,
        "STEP 07",
        "9 槽三相定子 3D 爆炸装配图 (9×P15 + 9×铁芯 + 9×M3×8 + P6A)",
        "9 个绕线 P15 套在 Ø10×30 铁芯 → 径向插入 P6A → 9×M3×8 顶紧 → 4×M4×16 锁到 P5C 后壁",
        "气隙红线：铁芯内端面距转子磁铁外圆理论气隙 1.7 mm，装好后必须手摇检查无刮擦（不扫膛）！",
    )
    out = OUT_STEPS_DIR / "step07_stator_assembly_3d.png"
    im.save(out, dpi=(200, 200))
    print(f"[OK] {out.relative_to(ROOT_DIR)}")


def render_step08_console_crank():
    """图 9: step08_console_crank_3d.png — 电控盒 P6B + 手摇曲柄 P9 装配方向 3D 爆炸图."""
    s = VTKScene(1800, 1050)
    s.add_poly(get_part_poly("P5B", pp.build_P5B_housing_front_wall), MAT_HOUSING, opacity=0.65)
    s.add_poly(get_part_poly("P5C", pp.build_P5C_housing_rear_wall), MAT_HOUSING, opacity=0.65)
    s.add_poly(get_part_poly("P5A", pp.build_P5A_housing_base), MAT_HOUSING, opacity=0.65)
    s.add_poly(get_part_poly("S_in", pm.build_REF_input_shaft), MAT_STEEL, metallic=True)

    # 后侧：P6B + 4×M4×16 + 5×7 洞洞板 + DSN-VC288 表头示意块
    s.add_poly(get_part_poly("P6B", pp.build_P6B_electronics_console), MAT_STATOR, offset=(55, 0, 0))
    for hy, hz in P6B_MOUNT_HOLES_YZ:
        s.add_poly(make_cyl_x_poly(170, 186, hy, hz, 4.2), MAT_M4_RED, edges=False)
    # 5×7 cm 洞洞板 (绿) 与 DSN-VC288 表头 (深灰) 悬浮在 P6B 上方爆炸位置
    s.add_poly(make_box_poly(192, 262, -82, -32, 105, 107), (0.16, 0.58, 0.32))
    s.add_poly(make_box_poly(232, 258, -78, -32, 128, 156), (0.20, 0.24, 0.30))

    # 前侧：P9_arm + P9_handle + 3×M8 平垫片 + M8×110 螺栓
    s.add_poly(get_part_poly("P9_arm", pp.build_P9_crank_arm), MAT_CRANK, offset=(-35, 0, 0))
    s.add_poly(get_part_poly("P9_handle", pp.build_P9_crank_handle), MAT_CRANK, offset=(-70, 0, 0))
    # 3×M8 平垫片 (位于 P9_arm 与 P9_handle 之间)
    for k in range(3):
        wx = -106.0 - k * 2.5
        s.add_poly(make_cyl_x_poly(wx - 1.6, wx, Y_IN, 192.0, 16.0), MAT_ALUM, metallic=True)
    # M8×110 螺栓从握把左端穿过
    s.add_poly(make_cyl_x_poly(-215, -198, Y_IN, 192.0, 14.0, res=6), MAT_STEEL, metallic=True)
    s.add_poly(make_cyl_x_poly(-198, -110, Y_IN, 192.0, 8.0), MAT_STEEL, metallic=True)

    s.setup_camera_and_lights(azim_deg=-48.0, elev_deg=24.0, zoom=0.90)
    im = s.render_pil()
    d = ImageDraw.Draw(im)

    draw_dashed_arrow(d, s.project(-198, Y_IN, 192), s.project(-65, Y_IN, 192), color=(211, 84, 0), width=3)
    draw_dashed_arrow(d, s.project(-65, Y_IN, Z_SHAFT), s.project(-35, Y_IN, Z_SHAFT), color=(211, 84, 0), width=3)
    draw_dashed_arrow(d, s.project(185, -57, 45), s.project(135, -57, 45), color=(211, 84, 0), width=3)

    draw_callout(d, s.project(-180, Y_IN, 192), (28, 120), "①", ["M8×110 螺栓 + 3×M8 平垫片", "从握把外侧穿过，垫片夹在臂与握把间"], accent=(51, 65, 85))
    draw_callout(d, s.project(-140, Y_IN, 192), (28, 250), "②", ["P9_handle 手摇握把", "自由旋转不卡死"], accent=(15, 118, 110))
    draw_callout(d, s.project(-67, Y_IN, 120), (28, 390), "③", ["P9_arm 手摇曲柄臂", "套入 S_in 前端，拧紧抱紧+顶丝 M4"], accent=(15, 118, 110))

    draw_callout(d, s.project(225, -57, 107), (1770, 120), "④", ["5×7 cm 洞洞板（平放盒底）", "4×M3×6 锁入 P6B 盒底铜螺母"], accent=(22, 101, 52), align="right")
    draw_callout(d, s.project(245, -55, 145), (1770, 260), "⑤", ["DSN-VC288 电压电流表头", "卡入 P6B 倾斜面板开孔"], accent=(30, 41, 59), align="right")
    draw_callout(d, s.project(220, -57, 45), (1770, 740), "⑥", ["P6B 电控盒 (4×M4×16)", "从盒内壁向前锁入 P5C 后壁"], accent=(49, 46, 129), align="right")

    im = draw_header_footer(
        im,
        "STEP 08",
        "电控数显盒 P6B & 手摇曲柄 P9 装配方向 3D 爆炸图",
        "后端 P6B 装 5×7 洞洞板与 DSN-VC288 表头并 4×M4×16 锁 P5C；前端 P9_arm + 3×M8 垫片 + P9_handle + M8×110",
        "注意方向：M8×110 从握把外侧穿入，3 片 M8 平垫片必须垫在 P9_arm 与 P9_handle 之间以防磨死！",
    )
    out = OUT_STEPS_DIR / "step08_console_crank_3d.png"
    im.save(out, dpi=(200, 200))
    print(f"[OK] {out.relative_to(ROOT_DIR)}")


def render_ref_output_shaft():
    """图 10: docs/images/parts/REF_output_shaft.png."""
    s = VTKScene(1400, 900)
    s.add_poly(get_part_poly("S_out", pm.build_REF_output_shaft), MAT_STEEL, metallic=True)
    s.setup_camera_and_lights(azim_deg=-40.0, elev_deg=24.0, zoom=1.05)
    im = s.render_pil()
    d = ImageDraw.Draw(im)

    draw_callout(d, s.project(0, Y_OUT, Z_SHAFT), (40, 140), "1", ["左端 Ø10.00 mm 光轴段", "总长 198.0 mm (X ∈ [-10, 188])"], accent=(51, 65, 85))
    draw_callout(d, s.project(167, Y_OUT, Z_SHAFT + 4.0), (1360, 140), "2", ["右端 42.0 mm 单 D 扁方 (X ∈ [146, 188])", "单面铣平 1.50 mm → 扁高 8.50 mm", "直配 M2 线切割单 D 孔 (8.55 mm)"], accent=(185, 28, 28), align="right")

    im = draw_header_footer(
        im,
        "REF_S_out",
        "输出轴 S_out (Ø10 × 198 mm · 右端 42 mm 单 D 扁方)",
        "45 钢光轴二次单面铣扁加工，悬臂直连 M2 转子飞轮，免联轴器",
    )
    out = OUT_PARTS_DIR / "REF_output_shaft.png"
    im.save(out, dpi=(200, 200))
    print(f"[OK] {out.relative_to(ROOT_DIR)}")


def render_ref_acrylic_3panels():
    """图 11: docs/images/parts/REF_acrylic_3panels.png."""
    s = VTKScene(1400, 900)
    s.add_poly(get_part_poly("Acr_top", pm.build_REF_acrylic_lid), MAT_ACRYLIC, opacity=0.45, offset=(0, 0, 35))
    s.add_poly(get_part_poly("Acr_L", pm.build_REF_acrylic_left), MAT_ACRYLIC, opacity=0.45, offset=(0, -35, 0))
    s.add_poly(get_part_poly("Acr_R", pm.build_REF_acrylic_right), MAT_ACRYLIC, opacity=0.45, offset=(0, 35, 0))
    s.setup_camera_and_lights(azim_deg=-48.0, elev_deg=26.0, zoom=0.95)
    im = s.render_pil()
    d = ImageDraw.Draw(im)

    draw_callout(d, s.project(60, -20, 192), (40, 130), "1", ["顶盖透明亚克力 (×1)", "279 × 144 × 3.0 mm · 含换挡长槽"], accent=(14, 116, 144))
    draw_callout(d, s.project(60, -195, 75), (40, 720), "2", ["左侧透明亚克力板 (×1)", "144 × 155 × 3.0 mm · 6×Ø3.4 孔"], accent=(14, 116, 144))
    draw_callout(d, s.project(60, 157, 75), (1360, 720), "3", ["右侧透明亚克力板 (×1)", "144 × 155 × 3.0 mm · 6×Ø3.4 孔"], accent=(14, 116, 144), align="right")

    im = draw_header_footer(
        im,
        "REF_ACRYLIC",
        "三面 3 mm 透明亚克力全景观察窗套件 (1 顶盖 + 2 侧板)",
        "激光切割 3.0 mm 透明亚克力 (LASER_acrylic_3panels.dxf)，全箱共 16×M3 螺钉固定",
    )
    out = OUT_PARTS_DIR / "REF_acrylic_3panels.png"
    im.save(out, dpi=(200, 200))
    print(f"[OK] {out.relative_to(ROOT_DIR)}")


def main():
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("--only", type=str, default="", help="逗号分隔仅渲染指定任务，如 step01,step07")
    args = parser.parse_args()

    tasks = {
        "rotor": render_rotor_magnet_guide,
        "step01": render_step01_heat_inserts,
        "step02": render_step02_bearings,
        "step03": render_step03_shafts,
        "step04": render_step04_gearbox_closure,
        "step05": render_step05_shifter_acrylic,
        "step06": render_step06_rotor_magnets,
        "step07": render_step07_stator_assembly,
        "step08": render_step08_console_crank,
        "ref_sout": render_ref_output_shaft,
        "ref_acrylic": render_ref_acrylic_3panels,
    }
    selected = [k.strip() for k in args.only.split(",") if k.strip()] if args.only else list(tasks.keys())

    t0 = time.time()
    print(f"=== 开始 VTK 3D 离屏渲染 ({len(selected)} 张) ===")
    for k in selected:
        tasks[k]()
    print(f"=== 渲染完成！总耗时 {time.time() - t0:.1f}s ===")


if __name__ == "__main__":
    main()
