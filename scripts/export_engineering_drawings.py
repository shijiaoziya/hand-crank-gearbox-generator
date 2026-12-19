"""
国标 GB/T 工程图批量导出脚本 (DXF + 矢量 PDF + 200 DPI PNG)
=================================================================
输出 6 份完全基于 cad.params 单一真源的制造级工程图：
  1. M1_shaft          (A4 横向 1:1 / 2.5:1) -> output/dxf/M1_shaft.dxf, output/drawings/M1_中间滑移轴.pdf, docs/images/drawings/M1_shaft.png
  2. M2_flywheel       (A4 横向 2:1)         -> output/dxf/M2_flywheel.dxf, output/drawings/M2_导磁背铁飞轮.pdf, docs/images/drawings/M2_flywheel.png
  3. M3_shift_fork     (A4 横向 2:1)         -> output/dxf/M3_shift_fork.dxf, output/drawings/M3_换挡拨叉.pdf, docs/images/drawings/M3_shift_fork.png
  4. M4_bearing_plates (A3 横向 1:1)         -> output/dxf/M4_bearing_plates.dxf, output/drawings/M4_轴承定位基准板.pdf, docs/images/drawings/M4_bearing_plates.png
  5. REF_acrylic_lid   (A4 横向 1:1)         -> output/dxf/REF_acrylic_lid.dxf, output/drawings/REF_透明亚克力顶盖.pdf, docs/images/drawings/REF_acrylic_lid.png
  6. S_out_shaft       (A4 横向 1:1 / 3:1)   -> output/dxf/S_out_shaft.dxf, output/drawings/S_out_输出轴二次加工.pdf, docs/images/drawings/S_out_shaft.png
"""

from __future__ import annotations

import math
import os
import sys
from dataclasses import dataclass
from pathlib import Path

import ezdxf
from ezdxf import units
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import numpy as np

# 确保可作为独立脚本运行
ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from cad.params import (
    A1,
    A2,
    ACRYLIC_HOLE_DIA,
    ACRYLIC_SIDE_H,
    ACRYLIC_SIDE_HOLES_XZ,
    ACRYLIC_SIDE_L,
    ACRYLIC_THICK,
    ACRYLIC_TOP_CORNER_XS,
    ACRYLIC_TOP_CORNER_YS,
    ACRYLIC_TOP_L,
    ACRYLIC_TOP_W,
    ACRYLIC_WINDOW_L,
    ACRYLIC_WINDOW_T,
    ACRYLIC_WINDOW_W,
    BEARING_BORE_AL,
    BEARING_FRONT_X,
    BEARING_REAR_X,
    FORK_INNER_DIA,
    FORK_THICKNESS,
    HOUSING_X,
    HOUSING_Y,
    M2_BORE_ID,
    M2_BORE_SINGLE_D_H,
    M2_DRUM_OD,
    M2_DRUM_W,
    M2_DRUM_X,
    M2_WIRE_START_HOLE_DIA,
    P5_PRINT_Y,
    P7_HOLE_DIA,
    P7_HOLE_XS,
    P7_HOLE_YS,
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
    S_OUT_FLAT_X,
    S_OUT_FRONT_X,
    S_OUT_LEN,
    S_OUT_REAR_X,
    S_OUT_SINGLE_D_H,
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
)

DXF_DIR = ROOT / "output" / "dxf"
PDF_DIR = ROOT / "output" / "drawings"
PNG_DIR = ROOT / "docs" / "images" / "drawings"

for _d in (DXF_DIR, PDF_DIR, PNG_DIR):
    _d.mkdir(parents=True, exist_ok=True)

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False

DESIGN_DATE = "2026-12-19"


@dataclass(frozen=True)
class SheetMeta:
    code: str
    name: str
    material: str
    qty: str
    scale_str: str
    paper: str          # "A4" or "A3"
    dxf_name: str
    pdf_name: str
    png_name: str
    tech_notes: list[str]


# ==============================================================================
# 1. 双端绘图引擎 (ezdxf + matplotlib 同步渲染，保证图形与标注一致)
# ==============================================================================
class DualSheet:
    """在同一纸张坐标系 (mm, 左下角为 (0, 0)) 下同步绘制 DXF 与 Matplotlib 工程图。"""

    def __init__(self, meta: SheetMeta) -> None:
        self.meta = meta
        if meta.paper == "A3":
            self.W, self.H = 420.0, 297.0
        else:
            self.W, self.H = 297.0, 210.0

        # --- DXF 初始化 (彻底解决 AutoCAD 2026 中文 ????? 乱码) ---
        self.doc = ezdxf.new("R2010", setup=True)
        self.doc.units = units.MM

        st_std = self.doc.styles.get("Standard")
        st_std.dxf.font = "simhei.ttf"
        st_std.dxf.bigfont = ""

        if "GB_ZH" not in self.doc.styles:
            zh_style = self.doc.styles.new("GB_ZH", dxfattribs={"font": "simhei.ttf", "bigfont": ""})
        else:
            zh_style = self.doc.styles.get("GB_ZH")
            zh_style.dxf.font = "simhei.ttf"
            zh_style.dxf.bigfont = ""
        try:
            zh_style.set_xdata("ACAD", [(1000, "SimHei"), (1071, 0)])
        except Exception:
            pass

        if "GB_DIM" not in self.doc.dimstyles:
            self.doc.dimstyles.new(
                "GB_DIM",
                dxfattribs={
                    "dimtxsty": "GB_ZH",
                    "dimtxt": 3.5,
                    "dimasz": 2.8,
                    "dimtad": 1,
                    "dimtih": 0,
                    "dimtoh": 0,
                    "dimdec": 2,
                    "dimexo": 1.5,
                    "dimexe": 2.0,
                    "dimgap": 1.0,
                    "dimclrd": 3,
                    "dimclre": 3,
                    "dimclrt": 3,
                },
            )

        # 规范分层
        layer_specs = [
            ("01_OUTLINE", 7, None, 50),
            ("02_HIDDEN", 4, "DASHED", 25),
            ("03_CENTER", 1, "CENTER", 20),
            ("04_HATCH", 8, None, 18),
            ("05_DIM", 3, None, 25),
            ("06_FRAME", 7, None, 70),
            ("07_TEXT", 2, None, 25),
        ]
        for lname, color, ltype, lw in layer_specs:
            if lname not in self.doc.layers:
                attribs = {"color": color, "lineweight": lw}
                if ltype and ltype in self.doc.linetypes:
                    attribs["linetype"] = ltype
                self.doc.layers.add(lname, dxfattribs=attribs)

        self.msp = self.doc.modelspace()

        # --- Matplotlib 初始化 (真实毫米尺寸, 白底黑线国标样式) ---
        self.fig = plt.figure(figsize=(self.W / 25.4, self.H / 25.4), dpi=200)
        self.ax = self.fig.add_axes([0.0, 0.0, 1.0, 1.0])
        self.ax.set_xlim(0.0, self.W)
        self.ax.set_ylim(0.0, self.H)
        self.ax.set_aspect("equal")
        self.ax.axis("off")
        self.fig.patch.set_facecolor("#FFFFFF")
        self.ax.set_facecolor("#FFFFFF")

        self._draw_frame_and_title_block()

    # -------------------- 基础几何图元 --------------------
    def line(
        self,
        p1: tuple[float, float],
        p2: tuple[float, float],
        layer: str = "01_OUTLINE",
    ) -> None:
        self.msp.add_line(p1, p2, dxfattribs={"layer": layer})
        color, ls, lw = self._mpl_style(layer)
        self.ax.plot([p1[0], p2[0]], [p1[1], p2[1]], color=color, ls=ls, lw=lw, solid_capstyle="round")

    def polyline(
        self,
        pts: list[tuple[float, float]],
        closed: bool = False,
        layer: str = "01_OUTLINE",
    ) -> None:
        p_list = list(pts)
        if closed and p_list[0] != p_list[-1]:
            p_list.append(p_list[0])
        self.msp.add_lwpolyline(p_list, dxfattribs={"layer": layer})
        xs = [p[0] for p in p_list]
        ys = [p[1] for p in p_list]
        color, ls, lw = self._mpl_style(layer)
        self.ax.plot(xs, ys, color=color, ls=ls, lw=lw, solid_joinstyle="miter")

    def rect(
        self,
        x: float,
        y: float,
        w: float,
        h: float,
        layer: str = "01_OUTLINE",
    ) -> None:
        self.polyline([(x, y), (x + w, y), (x + w, y + h), (x, y + h)], closed=True, layer=layer)

    def circle(
        self,
        center: tuple[float, float],
        r: float,
        layer: str = "01_OUTLINE",
    ) -> None:
        self.msp.add_circle(center, r, dxfattribs={"layer": layer})
        color, ls, lw = self._mpl_style(layer)
        patch = patches.Circle(center, r, fill=False, edgecolor=color, ls=ls, lw=lw)
        self.ax.add_patch(patch)

    def arc(
        self,
        center: tuple[float, float],
        r: float,
        ang1: float,
        ang2: float,
        layer: str = "01_OUTLINE",
    ) -> None:
        if ang2 <= ang1:
            ang2 += 360.0
        self.msp.add_arc(center, r, ang1 % 360.0, ang2 % 360.0, dxfattribs={"layer": layer})
        color, ls, lw = self._mpl_style(layer)
        patch = patches.Arc(center, 2 * r, 2 * r, angle=0.0, theta1=ang1, theta2=ang2, edgecolor=color, ls=ls, lw=lw)
        self.ax.add_patch(patch)

    def center_cross(self, cx: float, cy: float, r: float, ext: float = 3.0) -> None:
        self.line((cx - r - ext, cy), (cx + r + ext, cy), layer="03_CENTER")
        self.line((cx, cy - r - ext), (cx, cy + r + ext), layer="03_CENTER")

    def hatch_polygon(self, pts: list[tuple[float, float]], spacing: float = 2.2) -> None:
        """在封闭多边形内绘制 45° 剖面线 (DXF ANSI31 + Matplotlib 几何裁剪线)。"""
        hatch = self.msp.add_hatch(dxfattribs={"layer": "04_HATCH"})
        hatch.set_pattern_fill("ANSI31", scale=max(0.4, spacing / 3.0), angle=0.0)
        hatch.paths.add_polyline_path(pts, is_closed=True)

        poly = patches.Polygon(pts, closed=True, fill=False, edgecolor="none")
        self.ax.add_patch(poly)
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        xmin, xmax = min(xs), max(xs)
        ymin, ymax = min(ys), max(ys)
        # u = y - x 常数直线族即 45° 斜线
        u_min = (ymin - xmax) - spacing
        u_max = (ymax - xmin) + spacing
        u_vals = np.arange(u_min, u_max, spacing)
        for u in u_vals:
            x0, x1 = xmin - 2.0, xmax + 2.0
            ln, = self.ax.plot([x0, x1], [x0 + u, x1 + u], color="#444444", lw=0.45)
            ln.set_clip_path(poly)

    def text(
        self,
        txt: str,
        pos: tuple[float, float],
        height: float = 3.2,
        ha: str = "left",
        va: str = "bottom",
        layer: str = "07_TEXT",
        color_mpl: str | None = None,
        weight: str = "normal",
    ) -> None:
        align_map = {
            ("left", "bottom"): ezdxf.enums.TextEntityAlignment.BOTTOM_LEFT,
            ("center", "bottom"): ezdxf.enums.TextEntityAlignment.BOTTOM_CENTER,
            ("right", "bottom"): ezdxf.enums.TextEntityAlignment.BOTTOM_RIGHT,
            ("left", "center"): ezdxf.enums.TextEntityAlignment.MIDDLE_LEFT,
            ("center", "center"): ezdxf.enums.TextEntityAlignment.MIDDLE_CENTER,
            ("right", "center"): ezdxf.enums.TextEntityAlignment.MIDDLE_RIGHT,
            ("left", "top"): ezdxf.enums.TextEntityAlignment.TOP_LEFT,
            ("center", "top"): ezdxf.enums.TextEntityAlignment.TOP_CENTER,
            ("right", "top"): ezdxf.enums.TextEntityAlignment.TOP_RIGHT,
        }
        ent = self.msp.add_text(
            txt,
            height=height,
            dxfattribs={"layer": layer, "style": "GB_ZH"},
        )
        ent.set_placement(pos, align=align_map.get((ha, va), ezdxf.enums.TextEntityAlignment.BOTTOM_LEFT))

        # 换算 matplotlib 字号: 1 mm ≈ 2.8346 pt, 工程图文字取 ~2.55 pt/mm 视觉最协调
        fs = height * 2.55
        c = color_mpl if color_mpl else ("#000000" if layer in ("06_FRAME", "07_TEXT") else "#005A9C")
        self.ax.text(pos[0], pos[1], txt, fontsize=fs, ha=ha, va=va, color=c, fontweight=weight)

    # -------------------- 国标尺寸标注 (DXF DIMENSION + MPL) --------------------
    def dim_linear(
        self,
        p1: tuple[float, float],
        p2: tuple[float, float],
        base: tuple[float, float],
        angle: float = 0.0,
        text: str | None = None,
        scale: float = 1.0,
        text_offset: tuple[float, float] = (0.0, 0.0),
    ) -> None:
        override = {"dimlfac": 1.0 / scale} if abs(scale - 1.0) > 1e-6 else {}
        kwargs: dict = {
            "base": base,
            "p1": p1,
            "p2": p2,
            "angle": angle,
            "dimstyle": "GB_DIM",
            "dxfattribs": {"layer": "05_DIM"},
        }
        if text is not None:
            kwargs["text"] = text
        if override:
            kwargs["override"] = override
        dim = self.msp.add_linear_dim(**kwargs)
        dim.render()

        # Matplotlib 同步绘制标准国标尺寸线、界线与箭头
        rad = math.radians(angle)
        dx, dy = math.cos(rad), math.sin(rad)
        nx, ny = -dy, dx

        # 将 p1, p2 投影到过 base 沿 (dx, dy) 方向的尺寸线上
        def proj(p: tuple[float, float]) -> tuple[float, float]:
            t = (p[0] - base[0]) * dx + (p[1] - base[1]) * dy
            return (base[0] + t * dx, base[1] + t * dy)

        q1 = proj(p1)
        q2 = proj(p2)
        dist = math.hypot(q2[0] - q1[0], q2[1] - q1[1])

        # 尺寸界线 (留 0.5 mm 间隙, 超出尺寸线 2.0 mm)
        for p, q in ((p1, q1), (p2, q2)):
            vx, vy = q[0] - p[0], q[1] - p[1]
            vlen = math.hypot(vx, vy)
            if vlen > 1e-3:
                ux, uy = vx / vlen, vy / vlen
                self.ax.plot(
                    [p[0] + 0.5 * ux, q[0] + 2.0 * ux],
                    [p[1] + 0.5 * uy, q[1] + 2.0 * uy],
                    color="#005A9C",
                    lw=0.5,
                )

        # 尺寸线及双向箭头
        if dist > 6.0:
            self.ax.annotate(
                "",
                xy=q2,
                xytext=q1,
                arrowprops=dict(arrowstyle="<->", color="#005A9C", lw=0.65, shrinkA=0, shrinkB=0, mutation_scale=7.5),
            )
        else:
            # 狭小尺寸外指箭头
            ux, uy = (q2[0] - q1[0]) / max(dist, 1e-6), (q2[1] - q1[1]) / max(dist, 1e-6)
            self.ax.plot([q1[0] - 5.0 * ux, q2[0] + 5.0 * ux], [q1[1] - 5.0 * uy, q2[1] + 5.0 * uy], color="#005A9C", lw=0.65)
            self.ax.annotate("", xy=q1, xytext=(q1[0] - 5.0 * ux, q1[1] - 5.0 * uy),
                             arrowprops=dict(arrowstyle="->", color="#005A9C", lw=0.65, shrinkA=0, shrinkB=0, mutation_scale=7.0))
            self.ax.annotate("", xy=q2, xytext=(q2[0] + 5.0 * ux, q2[1] + 5.0 * uy),
                             arrowprops=dict(arrowstyle="->", color="#005A9C", lw=0.65, shrinkA=0, shrinkB=0, mutation_scale=7.0))

        lbl = text if text is not None else f"{dist / scale:.2f}"
        lbl = lbl.replace("%%c", "Ø").replace("%%C", "Ø").replace("%%p", "±").replace("%%d", "°")
        mx = 0.5 * (q1[0] + q2[0]) + text_offset[0]
        my = 0.5 * (q1[1] + q2[1]) + text_offset[1]

        # 水平或竖直文字方向
        is_vert = abs(math.sin(rad)) > 0.7
        rot = 90.0 if is_vert else 0.0
        off_n = 1.1
        if is_vert:
            tx, ty = mx - off_n, my
        else:
            tx, ty = mx, my + off_n
        self.ax.text(
            tx,
            ty,
            lbl,
            fontsize=7.2,
            color="#005A9C",
            ha="center",
            va="center" if is_vert else "bottom",
            rotation=rot,
            bbox=dict(boxstyle="square,pad=0.1", facecolor="#FFFFFF", edgecolor="none", alpha=0.88),
        )

    def dim_diameter(
        self,
        center: tuple[float, float],
        r: float,
        angle: float = 45.0,
        text: str | None = None,
        scale: float = 1.0,
        ext_len: float = 12.0,
    ) -> None:
        override = {"dimlfac": 1.0 / scale} if abs(scale - 1.0) > 1e-6 else {}
        kwargs: dict = {
            "center": center,
            "radius": r,
            "angle": angle,
            "dimstyle": "GB_DIM",
            "dxfattribs": {"layer": "05_DIM"},
        }
        if text is not None:
            kwargs["text"] = text
        if override:
            kwargs["override"] = override
        dim = self.msp.add_diameter_dim(**kwargs)
        dim.render()

        rad = math.radians(angle)
        ux, uy = math.cos(rad), math.sin(rad)
        p_edge = (center[0] + r * ux, center[1] + r * uy)
        p_out = (center[0] + (r + ext_len) * ux, center[1] + (r + ext_len) * uy)
        sx = 1.0 if ux >= 0 else -1.0
        p_tail = (p_out[0] + sx * 10.0, p_out[1])

        self.ax.annotate("", xy=p_edge, xytext=p_out,
                         arrowprops=dict(arrowstyle="->", color="#005A9C", lw=0.65, shrinkA=0, shrinkB=0, mutation_scale=7.5))
        self.ax.plot([p_out[0], p_tail[0]], [p_out[1], p_tail[1]], color="#005A9C", lw=0.65)
        lbl = text if text is not None else f"Ø{(2.0 * r) / scale:.2f}"
        lbl = lbl.replace("%%c", "Ø").replace("%%C", "Ø").replace("%%p", "±").replace("%%d", "°")
        self.ax.text(
            0.5 * (p_out[0] + p_tail[0]),
            p_out[1] + 0.8,
            lbl,
            fontsize=7.2,
            color="#005A9C",
            ha="center",
            va="bottom",
            bbox=dict(boxstyle="square,pad=0.1", facecolor="#FFFFFF", edgecolor="none", alpha=0.88),
        )

    def dim_radius(
        self,
        center: tuple[float, float],
        r: float,
        angle: float = 135.0,
        text: str | None = None,
        scale: float = 1.0,
        ext_len: float = 10.0,
    ) -> None:
        override = {"dimlfac": 1.0 / scale} if abs(scale - 1.0) > 1e-6 else {}
        kwargs: dict = {
            "center": center,
            "radius": r,
            "angle": angle,
            "dimstyle": "GB_DIM",
            "dxfattribs": {"layer": "05_DIM"},
        }
        if text is not None:
            kwargs["text"] = text
        if override:
            kwargs["override"] = override
        dim = self.msp.add_radius_dim(**kwargs)
        dim.render()

        rad = math.radians(angle)
        ux, uy = math.cos(rad), math.sin(rad)
        p_edge = (center[0] + r * ux, center[1] + r * uy)
        p_out = (center[0] + (r + ext_len) * ux, center[1] + (r + ext_len) * uy)
        sx = 1.0 if ux >= 0 else -1.0
        p_tail = (p_out[0] + sx * 10.0, p_out[1])

        self.ax.annotate("", xy=p_edge, xytext=p_out,
                         arrowprops=dict(arrowstyle="->", color="#005A9C", lw=0.65, shrinkA=0, shrinkB=0, mutation_scale=7.5))
        self.ax.plot([p_out[0], p_tail[0]], [p_out[1], p_tail[1]], color="#005A9C", lw=0.65)
        lbl = text if text is not None else f"R{r / scale:.2f}"
        self.ax.text(
            0.5 * (p_out[0] + p_tail[0]),
            p_out[1] + 0.8,
            lbl,
            fontsize=7.2,
            color="#005A9C",
            ha="center",
            va="bottom",
            bbox=dict(boxstyle="square,pad=0.1", facecolor="#FFFFFF", edgecolor="none", alpha=0.88),
        )

    def callout(
        self,
        xy: tuple[float, float],
        xytext: tuple[float, float],
        label: str,
        ha: str = "left",
    ) -> None:
        """引线标注 (用于倒角、顶丝孔、槽宽等复合说明)。"""
        sx = 1.0 if ha == "left" else -1.0
        tail = (xytext[0] + sx * max(16.0, len(label) * 1.9), xytext[1])
        self.msp.add_leader([xy, xytext, tail], dxfattribs={"layer": "05_DIM", "dimstyle": "GB_DIM"})
        self.text(label, (xytext[0] + sx * 1.5, xytext[1] + 0.8), height=2.8, ha=ha, va="bottom", layer="05_DIM", color_mpl="#005A9C")
        self.ax.annotate("", xy=xy, xytext=xytext,
                         arrowprops=dict(arrowstyle="->", color="#005A9C", lw=0.65, shrinkA=0, shrinkB=0, mutation_scale=7.5))
        self.ax.plot([xytext[0], tail[0]], [xytext[1], tail[1]], color="#005A9C", lw=0.65)

    # -------------------- 图框、国标标题栏、技术要求栏 --------------------
    def _draw_frame_and_title_block(self) -> None:
        W, H = self.W, self.H
        # 外图框 (纸张边界)
        self.rect(0.0, 0.0, W, H, layer="04_HATCH")
        # 内图框 (GB/T 14689: 左侧装订边 25 mm, 其余三边 5 mm)
        self.rect(25.0, 5.0, W - 30.0, H - 10.0, layer="06_FRAME")

        # 右下角国标标题栏 (140 × 36 mm)
        tx0 = W - 5.0 - 140.0
        ty0 = 5.0
        tw, th = 140.0, 36.0
        self.rect(tx0, ty0, tw, th, layer="06_FRAME")
        # 水平分隔线 (4行 × 9mm)
        for ry in (ty0 + 9.0, ty0 + 18.0, ty0 + 27.0):
            self.line((tx0, ry), (tx0 + tw, ry), layer="06_FRAME")
        # 垂直分隔线
        self.line((tx0 + 22.0, ty0), (tx0 + 22.0, ty0 + 36.0), layer="06_FRAME")
        self.line((tx0 + 78.0, ty0), (tx0 + 78.0, ty0 + 36.0), layer="06_FRAME")
        self.line((tx0 + 100.0, ty0), (tx0 + 100.0, ty0 + 36.0), layer="06_FRAME")

        rows = [
            (ty0 + 31.5, "零件名称", self.meta.name, "图号", self.meta.code),
            (ty0 + 22.5, "材料", self.meta.material, "比例", self.meta.scale_str),
            (ty0 + 13.5, "数量", self.meta.qty, "单位", "mm (第一角法)"),
            (ty0 + 4.5, "项目", "手摇两级变速发电机", "日期", DESIGN_DATE),
        ]
        for yc, k1, v1, k2, v2 in rows:
            self.text(k1, (tx0 + 11.0, yc), height=2.6, ha="center", va="center", layer="07_TEXT", color_mpl="#000000")
            self.text(v1, (tx0 + 50.0, yc), height=2.8, ha="center", va="center", layer="07_TEXT", color_mpl="#000000", weight="bold" if k1 == "零件名称" else "normal")
            self.text(k2, (tx0 + 89.0, yc), height=2.6, ha="center", va="center", layer="07_TEXT", color_mpl="#000000")
            self.text(v2, (tx0 + 120.0, yc), height=2.6, ha="center", va="center", layer="07_TEXT", color_mpl="#000000")

        # 左下角技术要求栏 (严格避开视图区)
        nx0, ny0 = 29.0, 9.0
        self.text("技术要求：", (nx0, ny0 + len(self.meta.tech_notes) * 5.2 + 1.0), height=3.0, ha="left", va="bottom", layer="07_TEXT", color_mpl="#000000", weight="bold")
        for idx, note in enumerate(self.meta.tech_notes):
            yy = ny0 + (len(self.meta.tech_notes) - 1 - idx) * 5.2
            self.text(f"{idx + 1}. {note}", (nx0, yy), height=2.5, ha="left", va="bottom", layer="07_TEXT", color_mpl="#222222")

    @staticmethod
    def _mpl_style(layer: str) -> tuple[str, str, float]:
        if layer == "06_FRAME":
            return ("#000000", "-", 1.3)
        if layer == "01_OUTLINE":
            return ("#000000", "-", 1.05)
        if layer == "02_HIDDEN":
            return ("#333333", "--", 0.65)
        if layer == "03_CENTER":
            return ("#D62728", "-.", 0.55)
        if layer == "04_HATCH":
            return ("#666666", "-", 0.45)
        if layer == "05_DIM":
            return ("#005A9C", "-", 0.6)
        return ("#000000", "-", 0.7)

    def save(self) -> tuple[Path, Path, Path]:
        dxf_path = DXF_DIR / self.meta.dxf_name
        pdf_path = PDF_DIR / self.meta.pdf_name
        png_path = PNG_DIR / self.meta.png_name
        try:
            self.fig.savefig(str(pdf_path), format="pdf", facecolor="#FFFFFF")
        except PermissionError:
            fallback_pdf = pdf_path.with_suffix(".pending.pdf")
            self.fig.savefig(str(fallback_pdf), format="pdf", facecolor="#FFFFFF")
            print(f"[WARN] {pdf_path.name} 被外部程序占用，已写入 {fallback_pdf.name}")
            pdf_path = fallback_pdf
        self.fig.savefig(str(png_path), format="png", dpi=200, facecolor="#FFFFFF")
        plt.close(self.fig)
        try:
            self.doc.saveas(str(dxf_path))
        except PermissionError:
            fallback = dxf_path.with_suffix(".pending.dxf")
            self.doc.saveas(str(fallback))
            print(f"[WARN] {dxf_path.name} 被外部程序(如 AutoCAD)占用，已写入 {fallback.name}")
            dxf_path = fallback
        return dxf_path, pdf_path, png_path


# ==============================================================================
# 2. 五份零件工程图绘制函数 (全部尺寸直接源自 cad.params)
# ==============================================================================
def draw_M1_shaft() -> tuple[Path, Path, Path]:
    from cad.params import S_MID_REAR_SHOULDER_CHAMFER

    l_front = S_MID_ROUND_X[0] - BEARING_FRONT_X[0]   # 32.0
    l_round = S_MID_ROUND_X[1] - S_MID_ROUND_X[0]     # 34.0
    l_flat = S_MID_FLAT_X[1] - S_MID_FLAT_X[0]        # 61.5
    l_rear = BEARING_REAR_X[1] - S_MID_FLAT_X[1]      # 8.5
    l_total = l_front + l_round + l_flat + l_rear     # 136.0
    ch_std = 0.5
    ch_rear = S_MID_REAR_SHOULDER_CHAMFER             # 1.2
    sc_aa = 2.5

    meta = SheetMeta(
        code="HCG-M1-01",
        name="M1 中间滑移轴",
        material="45钢 (调质 HRC28~32)",
        qty="1 件",
        scale_str="1:1 / 2.5:1",
        paper="A4",
        dxf_name="M1_shaft.dxf",
        pdf_name="M1_中间滑移轴.pdf",
        png_name="M1_shaft.png",
        tech_notes=[
            f"其余外缘倒角 {ch_std:.1f}×45°，右台肩（距左端 {l_front + l_round + l_flat:.1f} mm）倒角 {ch_rear:.1f}×45°（缩至 Ø{S_MID_FLAT_DIA - 2 * ch_rear:.1f}）；总长 {l_total:.2f} mm。",
            f"前端 Ø{SHAFT_DIA_STD:.2f} g6 与后端 Ø{S_MID_REAR_DIA:.2f} g6 磨削同轴度 ≤0.02 mm，其余未注表面 Ra3.2。",
            f"仅中右 {l_flat:.2f} mm 单面铣平 2.00 mm 成单 D {S_MID_SINGLE_D_H:.2f} (0/-0.05)，平面度 ≤0.02；中左 {l_round:.2f} mm 纯圆 Ø{S_MID_FLAT_DIA:.2f} h8。",
            "前端取消切槽（配合 P19 通用前端隔套），后端 Ø10.00 g6 直进 6000-2RS 轴承。",
        ],
    )
    sh = DualSheet(meta)

    # 主视图 (X ∈ [42.0, 178.0], 中心线 Y = 135.0)
    x0, yc = 42.0, 135.0
    x1 = x0 + l_front
    x2 = x1 + l_round
    x3 = x2 + l_flat
    x4 = x3 + l_rear
    r10 = SHAFT_DIA_STD / 2.0
    r16 = S_MID_FLAT_DIA / 2.0
    r_rear = S_MID_REAR_DIA / 2.0
    hf = S_MID_SINGLE_D_H - r16

    # 1. 前端 Ø10 (无槽，左端 0.5×45° 倒角)
    front_pts = [
        (x0, yc - (r10 - ch_std)),
        (x0 + ch_std, yc - r10),
        (x1, yc - r10),
        (x1, yc + r10),
        (x0 + ch_std, yc + r10),
        (x0, yc + (r10 - ch_std)),
    ]
    sh.polyline(front_pts, closed=True)
    sh.line((x0 + ch_std, yc - r10), (x0 + ch_std, yc + r10))

    # 2. 中左纯圆 Ø16 段 (左端 0.5×45° 倒角)
    round_pts = [
        (x1, yc - (r16 - ch_std)),
        (x1 + ch_std, yc - r16),
        (x2, yc - r16),
        (x2, yc + r16),
        (x1 + ch_std, yc + r16),
        (x1, yc + (r16 - ch_std)),
    ]
    sh.polyline(round_pts, closed=True)
    sh.line((x1 + ch_std, yc - r16), (x1 + ch_std, yc + r16))

    # 3. 中右局部单 D Ø16/14 段 (右肩 1.2×45° 倒角)
    flat_pts = [
        (x2, yc - r16),
        (x3 - ch_rear, yc - r16),
        (x3, yc - (r16 - ch_rear)),
        (x3, yc + hf),
        (x2, yc + hf),
    ]
    sh.polyline(flat_pts, closed=True)
    sh.line((x3 - ch_rear, yc - r16), (x3 - ch_rear, yc + hf))

    # 4. 后端 Ø10 段 (右端 0.5×45° 倒角)
    rear_pts = [
        (x3, yc - r_rear),
        (x4 - ch_std, yc - r_rear),
        (x4, yc - (r_rear - ch_std)),
        (x4, yc + (r_rear - ch_std)),
        (x4 - ch_std, yc + r_rear),
        (x3, yc + r_rear),
    ]
    sh.polyline(rear_pts, closed=True)
    sh.line((x4 - ch_std, yc - r_rear), (x4 - ch_std, yc + r_rear))

    # 中心线
    sh.line((x0 - 5.0, yc), (x4 + 5.0, yc), layer="03_CENTER")
    sh.text("主视图 (1:1)", (0.5 * (x0 + x4), yc + 44.0), height=3.2, ha="center", va="bottom", weight="bold")

    # A-A 剖切符号 (位于中右单D段中心)
    xa = x2 + 0.5 * l_flat
    sh.line((xa, yc + 11.0), (xa, yc + 15.0), layer="01_OUTLINE")
    sh.line((xa, yc - 11.0), (xa, yc - 15.0), layer="01_OUTLINE")
    sh.text("A", (xa - 3.0, yc + 13.0), height=3.0, ha="right", va="center")
    sh.text("A", (xa - 3.0, yc - 13.0), height=3.0, ha="right", va="center")

    # 尺寸标注 (上侧 4 段长度与总长)
    sh.dim_linear((x0, yc + r10), (x1, yc + r10), (x0, yc + 20.0), text=f"{l_front:.2f}")
    sh.dim_linear((x1, yc + r16), (x2, yc + r16), (x1, yc + 20.0), text=f"{l_round:.2f}")
    sh.dim_linear((x2, yc + hf), (x3, yc + hf), (x2, yc + 20.0), text=f"{l_flat:.2f}")
    sh.dim_linear((x3, yc + r_rear), (x4, yc + r_rear), (x3, yc + 20.0), text=f"{l_rear:.2f}")
    sh.dim_linear((x0, yc + r10), (x4, yc + r_rear), (x0, yc + 31.0), text=f"{l_total:.2f}")

    # 下侧直径与倒角引线标注（全部满足 ha="left" 时 xytext[0]>=xy[0]、ha="right" 时 xytext[0]<=xy[0]，且在图框内、避开字母 A）
    sh.callout((x0 + 0.25, yc - r10 + 0.25), (x0 + 3.0, yc - 13.0), f"3×{ch_std:.1f}×45°", ha="left")
    sh.callout((x0 + 24.0, yc - r10), (x0 + 26.0, yc - 24.0), f"Ø{SHAFT_DIA_STD:.2f} g6", ha="left")
    sh.callout((x1 + 0.5 * l_round, yc - r16), (x1 + 20.0, yc - 24.0), f"Ø{S_MID_FLAT_DIA:.2f} h8 (纯圆)", ha="left")
    sh.callout((x2 + 34.0, yc - r16), (x2 + 36.0, yc - 24.0), f"Ø{S_MID_FLAT_DIA:.2f} h8 (单D {S_MID_SINGLE_D_H:.2f})", ha="left")
    sh.callout((x3 - 0.6, yc - r16 + 0.6), (x3 - 3.0, yc - 15.0), f"右肩 {ch_rear:.1f}×45°", ha="right")
    sh.callout((x3 + 0.5 * l_rear, yc - r_rear), (x3 + 7.5, yc - 14.0), f"Ø{S_MID_REAR_DIA:.2f} g6", ha="left")

    # A-A 移出断面图 (比例 2.5:1, 中心在 (240.0, 135.0))
    cx_aa, cy_aa = 240.0, 135.0
    r_aa = r16 * sc_aa
    hf_aa = hf * sc_aa
    ang = math.degrees(math.asin(hf / r16))
    dx_aa = math.sqrt(r_aa**2 - hf_aa**2)

    sh.arc((cx_aa, cy_aa), r_aa, 180.0 - ang, 360.0 + ang)
    sh.line((cx_aa - dx_aa, cy_aa + hf_aa), (cx_aa + dx_aa, cy_aa + hf_aa))
    sh.center_cross(cx_aa, cy_aa, r_aa)

    # 断面图 45° 剖面线（逆时针沿下方大圆弧采样并闭合顶部平边，填满整个实心单 D 区域）
    pts_aa: list[tuple[float, float]] = []
    for a in np.linspace(180.0 - ang, 360.0 + ang, 48):
        pts_aa.append((cx_aa + r_aa * math.cos(math.radians(a)), cy_aa + r_aa * math.sin(math.radians(a))))
    sh.hatch_polygon(pts_aa, spacing=2.4)

    sh.text(f"A-A 移出断面 ({sc_aa:.1f}:1)", (cx_aa, cy_aa + r_aa + 22.0), height=3.2, ha="center", va="bottom", weight="bold")
    sh.dim_diameter((cx_aa, cy_aa), r_aa, angle=45.0, text=f"Ø{S_MID_FLAT_DIA:.2f} h8", scale=sc_aa, ext_len=8.0)
    sh.dim_linear(
        (cx_aa, cy_aa - r_aa),
        (cx_aa, cy_aa + hf_aa),
        (cx_aa - r_aa - 10.0, cy_aa),
        angle=90.0,
        text=f"{S_MID_SINGLE_D_H:.2f} (0/-0.05)",
        scale=sc_aa,
    )
    return sh.save()


def draw_M2_flywheel() -> tuple[Path, Path, Path]:
    sc = 2.0
    dr_len = M2_DRUM_W   # 24.0
    ch = 0.5

    meta = SheetMeta(
        code="HCG-M2-03",
        name="M2 导磁背铁飞轮",
        material="45钢/Q235 (导磁碳钢)",
        qty="1 件",
        scale_str="2:1",
        paper="A4",
        dxf_name="M2_flywheel.dxf",
        pdf_name="M2_导磁背铁飞轮.pdf",
        png_name="M2_flywheel.png",
        tech_notes=[
            f"外形 Ø{M2_DRUM_OD:.2f}×{dr_len:.2f} mm，双端外缘倒角 {ch:.1f}×45°，去毛刺。",
            f"工艺路线：先车外圆及两端面，中心钻 Ø{M2_WIRE_START_HOLE_DIA:.1f}~6.0 穿丝孔，再电火花线切割中心单 D 孔。",
            f"单 D 孔：圆弧 Ø{M2_BORE_ID:.2f} (+0.03/0)，平边到对侧圆底总高 {M2_BORE_SINGLE_D_H:.2f} (+0.03/0)，与外圆同轴度 ≤0.02 mm。",
            "45钢/Q235导磁碳钢，禁止使用不导磁铝/304不锈钢；表面防锈处理。",
        ],
    )
    sh = DualSheet(meta)

    r_dr = (M2_DRUM_OD / 2.0) * sc
    r_bore = (M2_BORE_ID / 2.0) * sc
    y_flat = (M2_BORE_SINGLE_D_H - M2_BORE_ID / 2.0) * sc
    r_ch = ch * sc

    # 左视图 (中心 (96.0, 126.0))
    cx_l, cy_l = 96.0, 126.0
    sh.circle((cx_l, cy_l), r_dr)
    ang_b = math.degrees(math.asin(y_flat / r_bore))
    dx_b = math.sqrt(r_bore**2 - y_flat**2)
    sh.arc((cx_l, cy_l), r_bore, 180.0 - ang_b, 360.0 + ang_b)
    sh.line((cx_l - dx_b, cy_l + y_flat), (cx_l + dx_b, cy_l + y_flat))
    sh.center_cross(cx_l, cy_l, r_dr, ext=4.0)

    sh.text("左视图 (2:1)", (cx_l, cy_l + r_dr + 10.0), height=3.2, ha="center", va="bottom", weight="bold")
    sh.dim_diameter((cx_l, cy_l), r_dr, angle=45.0, text=f"Ø{M2_DRUM_OD:.2f}", scale=sc, ext_len=9.0)
    sh.dim_diameter((cx_l, cy_l), r_bore, angle=-45.0, text=f"Ø{M2_BORE_ID:.2f} (+0.03/0)", scale=sc, ext_len=36.0)
    sh.dim_linear(
        (cx_l, cy_l - r_bore),
        (cx_l, cy_l + y_flat),
        (cx_l - r_dr - 6.0, cy_l),
        angle=90.0,
        text=f"{M2_BORE_SINGLE_D_H:.2f} (+0.03/0)",
        scale=sc,
    )

    # 全剖主视图 (X ∈ [186.0, 234.0], 中心线 Y = 126.0，上孔壁 y_flat 较厚、下孔壁 r_bore 较薄)
    x0, yc = 186.0, 126.0
    x1 = x0 + dr_len * sc

    up_pts = [
        (x0 + r_ch, yc + r_dr), (x1 - r_ch, yc + r_dr),
        (x1, yc + r_dr - r_ch), (x1, yc + y_flat),
        (x0, yc + y_flat), (x0, yc + r_dr - r_ch),
    ]
    low_pts = [
        (x0 + r_ch, yc - r_dr), (x1 - r_ch, yc - r_dr),
        (x1, yc - r_dr + r_ch), (x1, yc - r_bore),
        (x0, yc - r_bore), (x0, yc - r_dr + r_ch),
    ]
    for poly in (up_pts, low_pts):
        sh.polyline(poly, closed=True)
        sh.hatch_polygon(poly, spacing=2.3)

    sh.line((x0, yc + y_flat), (x0, yc - r_bore))
    sh.line((x1, yc + y_flat), (x1, yc - r_bore))
    sh.line((x0 - 6.0, yc), (x1 + 6.0, yc), layer="03_CENTER")

    sh.text("全剖主视图 (2:1)", (0.5 * (x0 + x1), yc + r_dr + 10.0), height=3.2, ha="center", va="bottom", weight="bold")
    sh.dim_linear((x0, yc - r_dr), (x1, yc - r_dr), (x0, yc - r_dr - 12.0), text=f"{dr_len:.2f}", scale=sc)
    sh.callout((x1 - 0.5 * r_ch, yc + r_dr - 0.5 * r_ch), (x1 + 6.0, yc + r_dr + 4.0), f"{ch:.1f}×45° 倒角", ha="left")
    return sh.save()


def draw_M3_shift_fork() -> tuple[Path, Path, Path]:
    sc = 2.0
    r_in_mm = FORK_INNER_DIA / 2.0   # 19.0
    r_out_mm = 26.0                  # 52.0 宽
    arm_ext_mm = 4.0
    neck_w_mm = 16.0
    ear_w_mm = 26.0
    ear_h_mm = 7.0
    hole_span_mm = 16.0
    hole_dia_mm = 3.2
    hole_z_from_center = 135.5 - Z_SHAFT   # 53.5
    tot_h_mm = (139.0 - (Z_SHAFT - arm_ext_mm))  # 61.0

    meta = SheetMeta(
        code="HCG-M3-04",
        name="M3 换挡拨叉",
        material="45钢 (线切割, 调质)",
        qty="1 件",
        scale_str="2:1",
        paper="A4",
        dxf_name="M3_shift_fork.dxf",
        pdf_name="M3_换挡拨叉.pdf",
        png_name="M3_shift_fork.png",
        tech_notes=[
            f"板厚 {FORK_THICKNESS:.2f} mm，线切割一次成型，表面去毛刺。",
            f"叉口内径 Ø{FORK_INNER_DIA:.2f} (+0.10/0) 配合 P3 腰槽 Ø36。",
            f"顶耳 2×Ø{hole_dia_mm:.1f} 中心距 {hole_span_mm:.2f} mm，连接 P8 滑块。",
            "叉口内表面与侧面对称度 ≤0.05 mm。",
        ],
    )
    sh = DualSheet(meta)

    # 主视图 (叉口圆心在 (108.0, 66.0))
    cx, cy = 108.0, 66.0
    r_out = r_out_mm * sc
    r_in = r_in_mm * sc
    arm_ext = arm_ext_mm * sc
    hw_neck = (neck_w_mm / 2.0) * sc
    hw_ear = (ear_w_mm / 2.0) * sc
    y_neck_bot = cy + math.sqrt(r_out**2 - hw_neck**2)
    y_ear_bot = cy + (132.0 - Z_SHAFT) * sc
    y_ear_top = cy + (139.0 - Z_SHAFT) * sc
    y_hole = cy + hole_z_from_center * sc
    ang_neck = math.degrees(math.acos(hw_neck / r_out))

    # 外轮廓
    sh.arc((cx, cy), r_out, 0.0, ang_neck)
    sh.arc((cx, cy), r_out, 180.0 - ang_neck, 180.0)
    sh.arc((cx, cy), r_in, 0.0, 180.0)
    sh.polyline([(cx - r_out, cy), (cx - r_out, cy - arm_ext), (cx - r_in, cy - arm_ext), (cx - r_in, cy)])
    sh.polyline([(cx + r_in, cy), (cx + r_in, cy - arm_ext), (cx + r_out, cy - arm_ext), (cx + r_out, cy)])
    sh.polyline([
        (cx - hw_neck, y_neck_bot), (cx - hw_neck, y_ear_bot),
        (cx - hw_ear, y_ear_bot), (cx - hw_ear, y_ear_top),
        (cx + hw_ear, y_ear_top), (cx + hw_ear, y_ear_bot),
        (cx + hw_neck, y_ear_bot), (cx + hw_neck, y_neck_bot),
    ])
    for hx in (-hole_span_mm / 2.0 * sc, hole_span_mm / 2.0 * sc):
        sh.circle((cx + hx, y_hole), (hole_dia_mm / 2.0) * sc)
        sh.center_cross(cx + hx, y_hole, (hole_dia_mm / 2.0) * sc, ext=2.0)
    sh.line((cx - r_out - 4.0, cy), (cx + r_out + 4.0, cy), layer="03_CENTER")
    sh.line((cx, cy - arm_ext - 4.0), (cx, y_ear_top + 4.0), layer="03_CENTER")

    sh.text("主视图 (2:1)", (cx, y_ear_top + 20.0), height=3.2, ha="center", va="bottom", weight="bold")
    sh.dim_radius((cx, cy), r_out, angle=145.0, text=f"R{r_out_mm:.2f}", scale=sc, ext_len=10.0)
    sh.dim_diameter((cx, cy), r_in, angle=35.0, text=f"Ø{FORK_INNER_DIA:.2f} (+0.1/0)", scale=sc, ext_len=24.0)
    sh.dim_linear((cx - r_out, cy - arm_ext), (cx + r_out, cy - arm_ext), (cx, cy - arm_ext - 9.0), text=f"{2 * r_out_mm:.2f}", scale=sc)
    sh.dim_linear((cx - hw_neck, y_neck_bot), (cx + hw_neck, y_neck_bot), (cx, y_neck_bot + 8.0), text=f"{neck_w_mm:.2f}", scale=sc)
    sh.dim_linear((cx - hw_ear, y_ear_top), (cx + hw_ear, y_ear_top), (cx, y_ear_top + 6.0), text=f"{ear_w_mm:.2f}", scale=sc)
    sh.dim_linear((cx - hole_span_mm / 2.0 * sc, y_hole), (cx + hole_span_mm / 2.0 * sc, y_hole), (cx, y_ear_top + 13.5), text=f"2×Ø{hole_dia_mm:.1f} / 中心距 {hole_span_mm:.1f}", scale=sc)
    sh.dim_linear((cx + r_out, cy - arm_ext), (cx + hw_ear, y_ear_top), (cx + r_out + 18.0, cy), angle=90.0, text=f"{tot_h_mm:.2f}", scale=sc)
    sh.dim_linear((cx + hw_ear, y_ear_bot), (cx + hw_ear, y_ear_top), (cx + hw_ear + 10.0, y_ear_bot), angle=90.0, text=f"{ear_h_mm:.2f}", scale=sc)

    # 侧视图 (X ∈ [212.0, 220.0])
    sx0 = 212.0
    sw = FORK_THICKNESS * sc
    sh.rect(sx0, cy - arm_ext, sw, tot_h_mm * sc)
    sh.line((sx0, cy + r_in), (sx0 + sw, cy + r_in), layer="02_HIDDEN")
    sh.line((sx0, cy), (sx0 + sw, cy), layer="03_CENTER")
    sh.line((sx0, y_ear_bot), (sx0 + sw, y_ear_bot))
    sh.line((sx0, y_hole + (hole_dia_mm / 2.0) * sc), (sx0 + sw, y_hole + (hole_dia_mm / 2.0) * sc), layer="02_HIDDEN")
    sh.line((sx0, y_hole - (hole_dia_mm / 2.0) * sc), (sx0 + sw, y_hole - (hole_dia_mm / 2.0) * sc), layer="02_HIDDEN")
    sh.text("侧视图 (2:1)", (sx0 + sw / 2.0, y_ear_top + 20.0), height=3.2, ha="center", va="bottom", weight="bold")
    sh.dim_linear((sx0, cy - arm_ext), (sx0 + sw, cy - arm_ext), (sx0, cy - arm_ext - 10.0), text=f"{FORK_THICKNESS:.2f}", scale=sc)
    return sh.save()


def draw_M4_bearing_plates() -> tuple[Path, Path, Path]:
    pw = PLATE_Y_MAX - PLATE_Y_MIN     # 265.0
    ph = PLATE_Z_MAX - PLATE_Z_MIN     # 144.0
    pt = PLATE_FRONT_AL_X[1] - PLATE_FRONT_AL_X[0]  # 4.0
    y_shaft_rel = Z_SHAFT - PLATE_Z_MIN             # 74.0
    y_rod_rel = Z_ROD - PLATE_Z_MIN                 # 137.0
    rod_above_shaft = Z_ROD - Z_SHAFT               # 63.0
    p17_dx = P17_PIN_YZ[0] - Y_MID                  # 18.0
    rod_hole_dia = ROD_DIA + 0.05                   # 6.05

    meta = SheetMeta(
        code="HCG-M4-05",
        name="M4 轴承定位基准板 (前/后)",
        material="6061-T6 铝合金",
        qty="2 件 (完全相同)",
        scale_str="1:1",
        paper="A3",
        dxf_name="M4_bearing_plates.dxf",
        pdf_name="M4_轴承定位基准板.pdf",
        png_name="M4_bearing_plates.png",
        tech_notes=[
            f"外形 {pw:.1f}×{ph:.1f}×{pt:.1f} mm，两件配对 CNC 精密镗孔加工。",
            f"3×Ø{BEARING_BORE_AL:.2f} H7 (+0.021/0) 孔中心距 A1={A1:.2f} ±0.05, A2={A2:.2f} ±0.05 mm。",
            f"导杆孔 Ø{rod_hole_dia:.2f} 位于中间轴正上方 {rod_above_shaft:.2f} mm；P17 定位孔 Ø{P17_PIN_HOLE_DIA:.1f} 右偏 {p17_dx:.2f} mm。",
            "周边 8×Ø4.30 mm M4 安装过孔，所有孔口倒角 0.3×45°。",
        ],
    )
    sh = DualSheet(meta)

    # 主视图 (左下角 (58.0, 92.0))
    x0, y0 = 58.0, 92.0
    sh.rect(x0, y0, pw, ph)

    def to_sheet(y_glb: float, z_glb: float) -> tuple[float, float]:
        return (x0 + (y_glb - PLATE_Y_MIN), y0 + (z_glb - PLATE_Z_MIN))

    # 3 个 6000 轴承孔 Ø26.00 H7
    for y_ax in (Y_IN, Y_MID, Y_OUT):
        cx, cy = to_sheet(y_ax, Z_SHAFT)
        sh.circle((cx, cy), BEARING_BORE_AL / 2.0)
        sh.center_cross(cx, cy, BEARING_BORE_AL / 2.0, ext=4.0)

    # 导杆孔 Ø6.05 & P17 孔 Ø4.2
    rx, ry = to_sheet(Y_ROD, Z_ROD)
    sh.circle((rx, ry), rod_hole_dia / 2.0)
    sh.center_cross(rx, ry, rod_hole_dia / 2.0, ext=3.0)

    px, py = to_sheet(P17_PIN_YZ[0], P17_PIN_YZ[1])
    sh.circle((px, py), P17_PIN_HOLE_DIA / 2.0)
    sh.center_cross(px, py, P17_PIN_HOLE_DIA / 2.0, ext=3.0)

    # 8×Ø4.3 安装孔
    for hy, hz in PLATE_M4_HOLES_YZ:
        hx, hpy = to_sheet(hy, hz)
        sh.circle((hx, hpy), 4.3 / 2.0)
        sh.center_cross(hx, hpy, 4.3 / 2.0, ext=2.0)

    p_in = to_sheet(Y_IN, Z_SHAFT)
    p_mid = to_sheet(Y_MID, Z_SHAFT)
    p_out = to_sheet(Y_OUT, Z_SHAFT)
    sh.text("主视图 (1:1)", (x0 + pw / 2.0, y0 + ph + 38.0), height=3.8, ha="center", va="bottom", weight="bold")

    # 顶部水平尺寸：中心距 A1, A2, P17 偏距, 导杆/总长
    sh.dim_linear(p_in, p_mid, (x0, y0 + ph + 12.0), text=f"{A1:.2f} ±0.05")
    sh.dim_linear(p_mid, p_out, (x0, y0 + ph + 12.0), text=f"{A2:.2f} ±0.05")
    sh.dim_linear((rx, ry), (px, py), (rx, y0 + ph + 22.0), text=f"{p17_dx:.2f}")
    sh.dim_linear((x0, y0 + ph), (x0 + pw, y0 + ph), (x0, y0 + ph + 31.0), text=f"{pw:.2f}")

    # 底部 M4 孔位 X 坐标 (以左板缘为基准)
    m4_xs = sorted({hy - PLATE_Y_MIN for hy, _ in PLATE_M4_HOLES_YZ})
    sh.dim_linear((x0, y0), (x0 + m4_xs[0], y0), (x0, y0 - 11.0), text=f"{m4_xs[0]:.1f}")
    sh.dim_linear((x0, y0), (x0 + m4_xs[1], y0), (x0, y0 - 20.0), text=f"{m4_xs[1]:.1f}")
    sh.dim_linear((x0, y0), (x0 + m4_xs[2], y0), (x0, y0 - 29.0), text=f"{m4_xs[2]:.1f}")
    sh.dim_linear((x0, y0), (x0 + m4_xs[3], y0), (x0, y0 - 38.0), text=f"{m4_xs[3]:.1f}")

    # 左侧竖直尺寸
    sh.dim_linear((x0, y0), p_in, (x0 - 13.0, y0), angle=90.0, text=f"{y_shaft_rel:.2f}")
    sh.dim_linear((x0, y0), (x0, y0 + ph), (x0 - 24.0, y0), angle=90.0, text=f"{ph:.2f}")

    # 右侧竖直尺寸 (导杆孔距轴心 63.00, 顶/底安装孔边距 10.0)
    sh.dim_linear(p_out, (rx, ry), (x0 + pw + 12.0, y0), angle=90.0, text=f"{rod_above_shaft:.2f}")
    sh.dim_linear((x0 + pw, y0), (x0 + pw, y0 + 10.0), (x0 + pw + 24.0, y0), angle=90.0, text="10.0")
    sh.dim_linear((x0 + pw, y0 + ph - 10.0), (x0 + pw, y0 + ph), (x0 + pw + 24.0, y0), angle=90.0, text="10.0")

    # 孔径标注
    sh.dim_diameter(p_in, BEARING_BORE_AL / 2.0, angle=-135.0, text=f"3×Ø{BEARING_BORE_AL:.2f} H7", ext_len=14.0)
    sh.callout((rx, ry + rod_hole_dia / 2.0), (rx - 32.0, ry + 14.0), f"Ø{rod_hole_dia:.2f} 导杆孔", ha="right")
    sh.callout((px, py - P17_PIN_HOLE_DIA / 2.0), (px + 12.0, py - 14.0), f"Ø{P17_PIN_HOLE_DIA:.1f} P17定位孔", ha="left")
    hx0, hy0 = to_sheet(PLATE_M4_HOLES_YZ[0][0], PLATE_M4_HOLES_YZ[0][1])
    sh.callout((hx0 + 2.15, hy0 + 2.15), (hx0 + 14.0, hy0 + 14.0), "8×Ø4.30 M4过孔", ha="left")

    # 侧视图 (X ∈ [374.0, 378.0])
    sx0 = 374.0
    sh.rect(sx0, y0, pt, ph)
    for y_ax in (Y_IN, Y_MID, Y_OUT):
        _, cy = to_sheet(y_ax, Z_SHAFT)
        sh.line((sx0, cy + BEARING_BORE_AL / 2.0), (sx0 + pt, cy + BEARING_BORE_AL / 2.0), layer="02_HIDDEN")
        sh.line((sx0, cy - BEARING_BORE_AL / 2.0), (sx0 + pt, cy - BEARING_BORE_AL / 2.0), layer="02_HIDDEN")
    sh.line((sx0, ry + rod_hole_dia / 2.0), (sx0 + pt, ry + rod_hole_dia / 2.0), layer="02_HIDDEN")
    sh.line((sx0, ry - rod_hole_dia / 2.0), (sx0 + pt, ry - rod_hole_dia / 2.0), layer="02_HIDDEN")
    sh.text("侧视图 (1:1)", (sx0 + pt / 2.0, y0 + ph + 38.0), height=3.5, ha="center", va="bottom", weight="bold")
    sh.dim_linear((sx0, y0 + ph), (sx0 + pt, y0 + ph), (sx0, y0 + ph + 12.0), text=f"{pt:.2f}")
    return sh.save()


def draw_REF_acrylic_lid() -> tuple[Path, Path, Path]:
    L = ACRYLIC_TOP_L      # 279.0 (Y向)
    W = ACRYLIC_TOP_W      # 144.0 (X向)
    SL = ACRYLIC_SIDE_L    # 144.0 (X向)
    SH = ACRYLIC_SIDE_H    # 155.0 (Z向)
    T = ACRYLIC_THICK      # 3.0
    sc = 0.5               # A3 横向一页排布全部 3 块亚克力板 (1:2 比例，1:1 激光切割见 LASER_acrylic_3panels.dxf)

    u_origin = P5_PRINT_Y[0]   # -159.0
    v_origin = HOUSING_X[0]    # -12.0

    # 顶盖四角 Ø3.4 固定孔
    u_corners = [y - u_origin for y in ACRYLIC_TOP_CORNER_YS]  # [24.0, 255.0]
    v_corners = [x - v_origin for x in ACRYLIC_TOP_CORNER_XS]  # [4.0, 140.0]

    # 换挡长腰槽 (X ∈ [52.5, 98.5], Y = 0.0, 宽 8.0)
    slot_x0, slot_x1 = 52.5, 98.5
    slot_w = 8.0
    slot_r = slot_w / 2.0
    slot_len = slot_x1 - slot_x0                  # 46.0
    u_slot = Y_ROD - u_origin                       # 159.0
    v_slot0 = slot_x0 - v_origin                    # 64.5
    v_slot1 = slot_x1 - v_origin                    # 110.5

    # P7 过孔 (4×Ø3.4)
    u_p7 = [y - u_origin for y in P7_HOLE_YS]       # [146.0, 172.0]
    v_p7 = [x - v_origin for x in P7_HOLE_XS]       # [53.0, 119.0]

    meta = SheetMeta(
        code="HCG-REF-06",
        name="REF 三面透明亚克力全景板 (顶盖×1 + 侧板×2)",
        material="PMMA 透明亚克力板 (t=3.0)",
        qty="共 3 件 (1顶+2侧)",
        scale_str="1:2 (A3)",
        paper="A3",
        dxf_name="REF_acrylic_lid.dxf",
        pdf_name="REF_透明亚克力顶盖.pdf",
        png_name="REF_acrylic_lid.png",
        tech_notes=[
            f"顶盖 ×1：{L:.1f}×{W:.1f}×{T:.1f} mm；左/右侧板 ×2：{SL:.1f}×{SH:.1f}×{T:.1f} mm（左右对称通用）。",
            f"顶盖 4 角 4×Ø{ACRYLIC_HOLE_DIA:.1f} + P7 压条 4×Ø{P7_HOLE_DIA:.1f} + 换挡长腰槽 {slot_len:.1f}×{slot_w:.1f} (两端 R{slot_r:.1f})。",
            f"每块侧板 6×Ø{ACRYLIC_HOLE_DIA:.1f} M3 固定孔（含底边 X=42/102, Z=4 与前后边 X=4/140, Z=40/120）。",
            "1:1 纯轮廓激光切割排料 DXF 已同步导出至 output/dxf/LASER_acrylic_3panels.dxf。",
        ],
    )
    sh = DualSheet(meta)

    # 1. 顶盖 ×1 (左下角 (48.0, 175.0))
    x0, y0 = 48.0, 175.0
    Ls, Ws = L * sc, W * sc
    sh.rect(x0, y0, Ls, Ws)

    for cu in u_corners:
        for cv in v_corners:
            sh.circle((x0 + cu * sc, y0 + cv * sc), (ACRYLIC_HOLE_DIA / 2.0) * sc)
            sh.center_cross(x0 + cu * sc, y0 + cv * sc, (ACRYLIC_HOLE_DIA / 2.0) * sc, ext=1.5)

    sx = x0 + u_slot * sc
    vy_c1 = y0 + (v_slot0 + slot_r) * sc
    vy_c2 = y0 + (v_slot1 - slot_r) * sc
    sr_s = slot_r * sc
    sh.arc((sx, vy_c1), sr_s, 180.0, 360.0)
    sh.arc((sx, vy_c2), sr_s, 0.0, 180.0)
    sh.line((sx - sr_s, vy_c1), (sx - sr_s, vy_c2))
    sh.line((sx + sr_s, vy_c1), (sx + sr_s, vy_c2))
    sh.line((sx, y0 + (v_slot0 - 4.0) * sc), (sx, y0 + (v_slot1 + 4.0) * sc), layer="03_CENTER")

    for pu in u_p7:
        for pv in v_p7:
            sh.circle((x0 + pu * sc, y0 + pv * sc), (P7_HOLE_DIA / 2.0) * sc)
            sh.center_cross(x0 + pu * sc, y0 + pv * sc, (P7_HOLE_DIA / 2.0) * sc, ext=1.5)

    sh.text(f"顶盖 ×1 ({L:.0f}×{W:.0f}×{T:.0f} mm)", (x0 + Ls / 2.0, y0 + Ws + 16.0), height=3.4, ha="center", va="bottom", weight="bold")
    sh.dim_linear((x0, y0 + Ws), (x0 + Ls, y0 + Ws), (x0, y0 + Ws + 8.0), text=f"{L:.2f}", scale=sc)
    sh.dim_linear((x0, y0), (x0, y0 + Ws), (x0 - 10.0, y0), angle=90.0, text=f"{W:.2f}", scale=sc)
    sh.dim_linear((x0, y0), (x0 + u_corners[0] * sc, y0), (x0, y0 - 8.0), text=f"{u_corners[0]:.1f}", scale=sc)
    sh.dim_linear((x0, y0), (x0 + u_p7[0] * sc, y0), (x0, y0 - 16.0), text=f"{u_p7[0]:.1f}", scale=sc)
    sh.dim_linear((x0, y0), (sx, y0), (x0, y0 - 24.0), text=f"槽 {u_slot:.1f}", scale=sc)
    sh.dim_linear((x0, y0), (x0 + u_corners[1] * sc, y0), (x0, y0 - 32.0), text=f"{u_corners[1]:.1f}", scale=sc)
    sh.dim_linear((x0 + Ls, y0 + v_slot0 * sc), (x0 + Ls, y0 + v_slot1 * sc), (x0 + Ls + 10.0, y0), angle=90.0, text=f"槽长 {slot_len:.1f}", scale=sc)
    sh.callout((sx - sr_s, 0.5 * (vy_c1 + vy_c2)), (sx - 24.0, 0.5 * (vy_c1 + vy_c2)), f"腰槽 {slot_len:.0f}×{slot_w:.0f}", ha="right")
    sh.callout((x0 + u_corners[0] * sc, y0 + v_corners[1] * sc), (x0 + 18.0, y0 + Ws - 14.0), f"4×Ø{ACRYLIC_HOLE_DIA:.1f}", ha="left")
    sh.callout((x0 + u_p7[0] * sc, y0 + v_p7[1] * sc), (x0 + u_p7[0] * sc - 14.0, y0 + v_p7[1] * sc - 10.0), f"4×Ø{P7_HOLE_DIA:.1f} P7孔", ha="right")

    # 2. 左侧板 ×1 & 右侧板 ×1 (144 × 155 × 3 mm)
    SLs, SHs = SL * sc, SH * sc
    for idx_s, (xs0, title_s) in enumerate([(225.0, f"左侧板 ×1 ({SL:.0f}×{SH:.0f}×{T:.0f})"), (324.0, f"右侧板 ×1 ({SL:.0f}×{SH:.0f}×{T:.0f})")]):
        ys0 = 172.0
        sh.rect(xs0, ys0, SLs, SHs)
        for hx_glb, hz_glb in ACRYLIC_SIDE_HOLES_XZ:
            su = (hx_glb - v_origin) * sc
            sv = hz_glb * sc
            sh.circle((xs0 + su, ys0 + sv), (ACRYLIC_HOLE_DIA / 2.0) * sc)
            sh.center_cross(xs0 + su, ys0 + sv, (ACRYLIC_HOLE_DIA / 2.0) * sc, ext=1.5)

        sh.text(title_s, (xs0 + SLs / 2.0, ys0 + SHs + 16.0), height=3.4, ha="center", va="bottom", weight="bold")
        sh.dim_linear((xs0, ys0 + SHs), (xs0 + SLs, ys0 + SHs), (xs0, ys0 + SHs + 8.0), text=f"{SL:.2f}", scale=sc)
        if idx_s == 0:
            sh.dim_linear((xs0, ys0), (xs0, ys0 + SHs), (xs0 - 9.0, ys0), angle=90.0, text=f"{SH:.2f}", scale=sc)
            sh.dim_linear((xs0, ys0), (xs0 + 42.0 * sc, ys0), (xs0, ys0 - 8.0), text="42.0", scale=sc)
            sh.dim_linear((xs0, ys0), (xs0 + 102.0 * sc, ys0), (xs0, ys0 - 16.0), text="102.0", scale=sc)
            sh.dim_linear((xs0, ys0), (xs0 + 140.0 * sc, ys0), (xs0, ys0 - 24.0), text="140.0", scale=sc)
        else:
            sh.dim_linear((xs0 + SLs, ys0), (xs0 + SLs, ys0 + 40.0 * sc), (xs0 + SLs + 8.0, ys0), angle=90.0, text="40.0", scale=sc)
            sh.dim_linear((xs0 + SLs, ys0), (xs0 + SLs, ys0 + 120.0 * sc), (xs0 + SLs + 16.0, ys0), angle=90.0, text="120.0", scale=sc)
            sh.callout((xs0 + 42.0 * sc, ys0 + 4.0 * sc), (xs0 + 16.0, ys0 - 14.0), f"6×Ø{ACRYLIC_HOLE_DIA:.1f} 过孔", ha="left")

    return sh.save()


def export_laser_acrylic_3panels_dxf() -> Path:
    """导出 1:1 纯激光切割封闭轮廓 DXF (仅含 01_OUTLINE 层：顶盖×1 + 左右侧板×2，无图框无标注)。"""
    doc = ezdxf.new("R2010", setup=True)
    doc.units = units.MM
    if "01_OUTLINE" not in doc.layers:
        doc.layers.add("01_OUTLINE", dxfattribs={"color": 7, "lineweight": 50})
    msp = doc.modelspace()

    L = ACRYLIC_TOP_L      # 279.0
    W = ACRYLIC_TOP_W      # 144.0
    SL = ACRYLIC_SIDE_L    # 144.0
    SH = ACRYLIC_SIDE_H    # 155.0
    r_hole = ACRYLIC_HOLE_DIA / 2.0
    r_p7 = P7_HOLE_DIA / 2.0
    u_origin = P5_PRINT_Y[0]
    v_origin = HOUSING_X[0]

    # 1. 顶盖 ×1 (左下角 (0, 0), 279 × 144)
    msp.add_lwpolyline([(0.0, 0.0), (L, 0.0), (L, W), (0.0, W)], close=True, dxfattribs={"layer": "01_OUTLINE"})
    for cy in ACRYLIC_TOP_CORNER_YS:
        for cx in ACRYLIC_TOP_CORNER_XS:
            msp.add_circle((cy - u_origin, cx - v_origin), r_hole, dxfattribs={"layer": "01_OUTLINE"})
    for py in P7_HOLE_YS:
        for px in P7_HOLE_XS:
            msp.add_circle((py - u_origin, px - v_origin), r_p7, dxfattribs={"layer": "01_OUTLINE"})
    # 换挡长腰槽封闭轮廓 (46 × 8 mm，两端 R4.0 半圆弧 bulge=1.0)
    u_slot = Y_ROD - u_origin
    v_s0 = 52.5 - v_origin
    v_s1 = 98.5 - v_origin
    sr = 4.0
    slot_pts = [
        (u_slot - sr, v_s0 + sr, 0.0, 0.0, 1.0),
        (u_slot + sr, v_s0 + sr, 0.0, 0.0, 0.0),
        (u_slot + sr, v_s1 - sr, 0.0, 0.0, 1.0),
        (u_slot - sr, v_s1 - sr, 0.0, 0.0, 0.0),
    ]
    msp.add_lwpolyline(slot_pts, format="xyseb", close=True, dxfattribs={"layer": "01_OUTLINE"})

    # 2. 左右侧板 ×2 (各 144 × 155 mm)
    for ox, oy in ((0.0, W + 16.0), (SL + 16.0, W + 16.0)):
        msp.add_lwpolyline(
            [(ox, oy), (ox + SL, oy), (ox + SL, oy + SH), (ox, oy + SH)],
            close=True,
            dxfattribs={"layer": "01_OUTLINE"},
        )
        for hx_glb, hz_glb in ACRYLIC_SIDE_HOLES_XZ:
            msp.add_circle((ox + (hx_glb - v_origin), oy + hz_glb), r_hole, dxfattribs={"layer": "01_OUTLINE"})

    out_path = DXF_DIR / "LASER_acrylic_3panels.dxf"
    doc.saveas(str(out_path))
    return out_path


def draw_S_out_shaft() -> tuple[Path, Path, Path]:
    l_round = S_OUT_FLAT_X[0] - S_OUT_FRONT_X   # 156.0
    l_flat = S_OUT_FLAT_X[1] - S_OUT_FLAT_X[0]    # 42.0
    l_total = S_OUT_LEN                           # 198.0
    sc_bb = 3.0

    meta = SheetMeta(
        code="HCG-S-06",
        name="S_out 输出轴二次加工",
        material="Ø10×200 镀铬光轴 (截短)",
        qty="1 件",
        scale_str="1:1 / 3:1",
        paper="A4",
        dxf_name="S_out_shaft.dxf",
        pdf_name="S_out_输出轴二次加工.pdf",
        png_name="S_out_shaft.png",
        tech_notes=[
            f"选用 Ø10×200 mm 现货镀铬光轴，端面截短至总长 {l_total:.2f} mm 并倒角 0.5×45°。",
            f"右端 {l_flat:.2f} mm 上侧单面铣/磨削 1.50 mm 至单 D 总高 {S_OUT_SINGLE_D_H:.2f} (0/-0.05) mm，配合 M2 线切割单 D 孔。",
            f"左端 {l_round:.2f} mm 保持原 Ø{SHAFT_DIA_STD:.2f} g6 圆柱面（穿入前后轴承与 P4 齿轮）。",
            f"轴向定位：M2 飞轮左靠 {l_flat:.0f} mm 单 D 台阶，右端外露段装 Ø10 开口固定环锁紧。",
        ],
    )
    sh = DualSheet(meta)

    # 主视图 (1:1, X ∈ [32.0, 230.0], 中心线 Y = 135.0)
    x0, yc = 32.0, 135.0
    x1 = x0 + l_round
    x2 = x1 + l_flat
    r10 = SHAFT_DIA_STD / 2.0
    y_flat = S_OUT_SINGLE_D_H - r10

    # 左段纯圆 + 右段单 D 铣扁（上侧切平 1.50 mm 至 yc + y_flat，下侧保持 yc - r10）
    sh.rect(x0, yc - r10, l_round, SHAFT_DIA_STD)
    sh.rect(x1, yc - r10, l_flat, S_OUT_SINGLE_D_H)
    sh.line((x0 - 4.0, yc), (x2 + 4.0, yc), layer="03_CENTER")
    sh.text("主视图 (1:1)", (0.5 * (x0 + x2), yc + 36.0), height=3.2, ha="center", va="bottom", weight="bold")

    # B-B 剖切符号 (位于右段单 D 中心)
    xb = x1 + 0.5 * l_flat
    sh.line((xb, yc + 9.0), (xb, yc + 14.0), layer="01_OUTLINE")
    sh.line((xb, yc - 9.0), (xb, yc - 14.0), layer="01_OUTLINE")
    sh.text("B", (xb - 3.0, yc + 11.5), height=3.0, ha="right", va="center")
    sh.text("B", (xb - 3.0, yc - 11.5), height=3.0, ha="right", va="center")

    # 尺寸标注
    sh.dim_linear((x0, yc + r10), (x1, yc + r10), (x0, yc + 18.0), text=f"{l_round:.2f}")
    sh.dim_linear((x1, yc + y_flat), (x2, yc + y_flat), (x1, yc + 18.0), text=f"{l_flat:.2f}")
    sh.dim_linear((x0, yc + r10), (x2, yc + r10), (x0, yc + 28.0), text=f"{l_total:.2f}")

    sh.callout((x0 + 60.0, yc - r10), (x0 + 48.0, yc - 24.0), f"Ø{SHAFT_DIA_STD:.2f} g6 (原镀铬光轴)", ha="left")
    sh.callout((x1, yc + y_flat), (x1 - 14.0, yc - 14.0), "M2 左靠定位台阶", ha="right")
    sh.callout((xb, yc - r10), (x1 + 2.0, yc - 24.0), f"右端单D总高 {S_OUT_SINGLE_D_H:.2f} (0/-0.05)", ha="left")

    # B-B 移出断面图 (比例 3:1, 中心在 (264.0, 135.0))
    cx_bb, cy_bb = 264.0, 135.0
    r_bb = r10 * sc_bb
    yf_bb = y_flat * sc_bb
    ang = math.degrees(math.asin(y_flat / r10))
    dx_bb = math.sqrt(r_bb**2 - yf_bb**2)

    sh.arc((cx_bb, cy_bb), r_bb, 180.0 - ang, 360.0 + ang)
    sh.line((cx_bb - dx_bb, cy_bb + yf_bb), (cx_bb + dx_bb, cy_bb + yf_bb))
    sh.center_cross(cx_bb, cy_bb, r_bb)

    pts_bb: list[tuple[float, float]] = []
    for a in np.linspace(180.0 - ang, 360.0 + ang, 48):
        pts_bb.append((cx_bb + r_bb * math.cos(math.radians(a)), cy_bb + r_bb * math.sin(math.radians(a))))
    sh.hatch_polygon(pts_bb, spacing=2.4)

    sh.text(f"B-B 移出断面 ({sc_bb:.0f}:1)", (cx_bb, cy_bb + r_bb + 20.0), height=3.2, ha="center", va="bottom", weight="bold")
    sh.dim_diameter((cx_bb, cy_bb), r_bb, angle=45.0, text=f"Ø{SHAFT_DIA_STD:.2f} g6", scale=sc_bb, ext_len=6.0)
    sh.dim_linear(
        (cx_bb, cy_bb - r_bb),
        (cx_bb, cy_bb + yf_bb),
        (cx_bb - r_bb - 6.0, cy_bb),
        angle=90.0,
        text=f"{S_OUT_SINGLE_D_H:.2f} (0/-0.05)",
        scale=sc_bb,
    )
    return sh.save()


def export_all_drawings() -> list[tuple[Path, Path, Path]]:
    """导出全部 6 份国标工程图 (DXF + PDF + 200 DPI PNG) 及 1:1 亚克力激光切割 DXF。"""
    builders = [
        draw_M1_shaft,
        draw_M2_flywheel,
        draw_M3_shift_fork,
        draw_M4_bearing_plates,
        draw_REF_acrylic_lid,
        draw_S_out_shaft,
    ]
    results = []
    for fn in builders:
        results.append(fn())
    export_laser_acrylic_3panels_dxf()
    return results


def audit_all_dxf(dxf_paths: list[Path] | None = None) -> list[dict]:
    """使用 ezdxf.audit() 校验所有导出的 DXF 文件，并执行断面圆弧朝向自动化断言。"""
    targets = dxf_paths if dxf_paths is not None else sorted(DXF_DIR.glob("*.dxf"))
    reports = []
    for dxf_path in targets:
        doc = ezdxf.readfile(str(dxf_path))
        aud = doc.audit()
        msp = doc.modelspace()
        dims = list(msp.query("DIMENSION"))
        std_font = doc.styles.get("Standard").dxf.font
        zh_font = doc.styles.get("GB_ZH").dxf.font if "GB_ZH" in doc.styles else "MISSING"

        # 自动化 DXF 圆弧朝向断言
        arcs = list(msp.query("ARC[layer=='01_OUTLINE']"))
        arc_note = "N/A"
        if dxf_path.name in ("M1_shaft.dxf", "M2_flywheel.dxf", "S_out_shaft.dxf"):
            assert len(arcs) == 1, f"{dxf_path.name} 应有 1 个单 D ARC，实际 {len(arcs)}"
            a = arcs[0]
            s_ang = float(a.dxf.start_angle) % 360.0
            e_ang = float(a.dxf.end_angle) % 360.0
            span = (e_ang - s_ang) % 360.0
            mid = (s_ang + span / 2.0) % 360.0
            assert span > 250.0, f"{dxf_path.name} 单 D 圆弧跨度应 > 250°，实际 {span:.2f}°"
            assert abs(mid - 270.0) < 15.0, f"{dxf_path.name} 单 D 圆弧应经过 270° 底部，实际中点 {mid:.2f}°"
            arc_note = f"ARC_OK: mid={mid:.1f}°(span={span:.1f}°)"

        reports.append({
            "file": dxf_path.name,
            "errors": len(aud.errors),
            "fixes": len(aud.fixes),
            "dims": len(dims),
            "std_font": std_font,
            "zh_font": zh_font,
            "arc_note": arc_note,
        })
    return reports


if __name__ == "__main__":
    outputs = export_all_drawings()
    print(f"[drawings] Exported {len(outputs)} engineering drawing sets:")
    for dxf_p, pdf_p, png_p in outputs:
        print(f"  - {dxf_p.name} ({dxf_p.stat().st_size} B) | {pdf_p.name} ({pdf_p.stat().st_size} B) | {png_p.name} ({png_p.stat().st_size} B)")

    print("[drawings] Running ezdxf.audit() & arc-orientation assertions...")
    dxf_list = [o[0] for o in outputs] + [DXF_DIR / "LASER_acrylic_3panels.dxf"]
    for r in audit_all_dxf(dxf_list):
        print(f"  - {r['file']}: errors={r['errors']}, fixes={r['fixes']}, dims={r['dims']}, std_font={r['std_font']}, zh_font={r['zh_font']}, {r['arc_note']}")
    sys.stdout.flush()
    os._exit(0)
