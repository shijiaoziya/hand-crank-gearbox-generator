"""
M1 中间滑移轴 1:1 真实加工尺寸 CAD 加工图 + SOLIDWORKS 2026 原生三维产物交付脚本
================================================================================
全部尺寸动态读取自 cad.params（单一真源），绝不修改总装坐标系或现有交付物。
输出目录：output/machining_M1/
  1. M1_中间滑移轴_加工图.dxf / .pdf / .png / .dwg (1:1 三视图 + 1:1 A-A 移出断面)
  2. M1_中间滑移轴.SLDPRT (SOLIDWORKS 2026 原生参数化零件)
  3. M1_中间滑移轴_加工版.step (零件局部坐标系原点归零 X∈[0, 136] mm)
  4. M1_中间滑移轴_SW预览.png (SOLIDWORKS 等轴测截图)
"""

from __future__ import annotations

import math
import os
import shutil
import subprocess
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
from PIL import Image

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from cad.params import (
    BEARING_FRONT_X,
    BEARING_REAR_X,
    S_MID_FLAT_DIA,
    S_MID_FLAT_X,
    S_MID_REAR_DIA,
    S_MID_REAR_SHOULDER_CHAMFER,
    S_MID_ROUND_X,
    S_MID_SINGLE_D_H,
    SHAFT_DIA_STD,
)

OUT_DIR = ROOT / "output" / "machining_M1"
OUT_DIR.mkdir(parents=True, exist_ok=True)

ACCORECONSOLE = Path(r"E:\CAD2026\AutoCAD 2026\accoreconsole.exe")
SW_MAT_DB = r"E:\Program Files\SOLIDWORKS Corp\SOLIDWORKS\lang\chinese-simplified\sldmaterials\solidworks materials.sldmat"
SW_MAT_NAME = "AISI 1045 钢，冷拔"
DESIGN_DATE = "2026-12-19"

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False


@dataclass(frozen=True)
class M1Dims:
    l_front: float
    l_round: float
    l_flat: float
    l_rear: float
    l_total: float
    d_front: float
    d_mid: float
    d_rear: float
    single_d_h: float
    chamfer: float = 0.5
    rear_shoulder_chamfer: float = S_MID_REAR_SHOULDER_CHAMFER

    @property
    def r_front(self) -> float:
        return self.d_front / 2.0

    @property
    def r_mid(self) -> float:
        return self.d_mid / 2.0

    @property
    def r_rear(self) -> float:
        return self.d_rear / 2.0

    @property
    def hf(self) -> float:
        return self.single_d_h - self.r_mid

    @property
    def flat_chord_w(self) -> float:
        return 2.0 * math.sqrt(self.r_mid**2 - self.hf**2)


def load_m1_dims() -> M1Dims:
    l_front = S_MID_ROUND_X[0] - BEARING_FRONT_X[0]
    l_round = S_MID_ROUND_X[1] - S_MID_ROUND_X[0]
    l_flat = S_MID_FLAT_X[1] - S_MID_FLAT_X[0]
    l_rear = BEARING_REAR_X[1] - S_MID_FLAT_X[1]
    l_total = l_front + l_round + l_flat + l_rear
    return M1Dims(
        l_front=l_front,
        l_round=l_round,
        l_flat=l_flat,
        l_rear=l_rear,
        l_total=l_total,
        d_front=SHAFT_DIA_STD,
        d_mid=S_MID_FLAT_DIA,
        d_rear=S_MID_REAR_DIA,
        single_d_h=S_MID_SINGLE_D_H,
        rear_shoulder_chamfer=S_MID_REAR_SHOULDER_CHAMFER,
    )


# ==============================================================================
# 任务 1：2D CAD 1:1 真实尺寸加工图 (DXF + PDF + PNG + DWG)
# ==============================================================================
class MachiningSheet:
    """A4 横向 (297×210 mm) 国标 1:1 加工图双端绘图引擎 (DXF + Matplotlib)。"""

    def __init__(self, tech_notes: list[str]) -> None:
        self.W, self.H = 297.0, 210.0
        self.tech_notes = tech_notes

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
                    "dimtxt": 3.2,
                    "dimasz": 2.4,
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

        self.fig = plt.figure(figsize=(self.W / 25.4, self.H / 25.4), dpi=200)
        self.ax = self.fig.add_axes([0.0, 0.0, 1.0, 1.0])
        self.ax.set_xlim(0.0, self.W)
        self.ax.set_ylim(0.0, self.H)
        self.ax.set_aspect("equal")
        self.ax.axis("off")
        self.fig.patch.set_facecolor("#FFFFFF")
        self.ax.set_facecolor("#FFFFFF")

        self._draw_frame_and_title_block()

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

    def line(self, p1: tuple[float, float], p2: tuple[float, float], layer: str = "01_OUTLINE") -> None:
        self.msp.add_line(p1, p2, dxfattribs={"layer": layer})
        color, ls, lw = self._mpl_style(layer)
        self.ax.plot([p1[0], p2[0]], [p1[1], p2[1]], color=color, ls=ls, lw=lw, solid_capstyle="round")

    def polyline(self, pts: list[tuple[float, float]], closed: bool = False, layer: str = "01_OUTLINE") -> None:
        p_list = list(pts)
        if closed and p_list[0] != p_list[-1]:
            p_list.append(p_list[0])
        self.msp.add_lwpolyline(p_list, dxfattribs={"layer": layer})
        xs = [p[0] for p in p_list]
        ys = [p[1] for p in p_list]
        color, ls, lw = self._mpl_style(layer)
        self.ax.plot(xs, ys, color=color, ls=ls, lw=lw, solid_joinstyle="miter")

    def rect(self, x: float, y: float, w: float, h: float, layer: str = "01_OUTLINE") -> None:
        self.polyline([(x, y), (x + w, y), (x + w, y + h), (x, y + h)], closed=True, layer=layer)

    def arc(self, center: tuple[float, float], r: float, ang1: float, ang2: float, layer: str = "01_OUTLINE") -> None:
        if ang2 <= ang1:
            ang2 += 360.0
        self.msp.add_arc(center, r, ang1 % 360.0, ang2 % 360.0, dxfattribs={"layer": layer})
        color, ls, lw = self._mpl_style(layer)
        patch = patches.Arc(center, 2 * r, 2 * r, angle=0.0, theta1=ang1, theta2=ang2, edgecolor=color, ls=ls, lw=lw)
        self.ax.add_patch(patch)

    def center_cross(self, cx: float, cy: float, r: float, ext: float = 3.0) -> None:
        self.line((cx - r - ext, cy), (cx + r + ext, cy), layer="03_CENTER")
        self.line((cx, cy - r - ext), (cx, cy + r + ext), layer="03_CENTER")

    def hatch_polygon(self, pts: list[tuple[float, float]], spacing: float = 1.6) -> None:
        hatch = self.msp.add_hatch(dxfattribs={"layer": "04_HATCH"})
        hatch.set_pattern_fill("ANSI31", scale=max(0.35, spacing / 3.0), angle=0.0)
        hatch.paths.add_polyline_path(pts, is_closed=True)

        poly = patches.Polygon(pts, closed=True, fill=False, edgecolor="none")
        self.ax.add_patch(poly)
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        xmin, xmax = min(xs), max(xs)
        ymin, ymax = min(ys), max(ys)
        u_min = (ymin - xmax) - spacing
        u_max = (ymax - xmin) + spacing
        for u in np.arange(u_min, u_max, spacing):
            x0, x1 = xmin - 2.0, xmax + 2.0
            ln, = self.ax.plot([x0, x1], [x0 + u, x1 + u], color="#444444", lw=0.45)
            ln.set_clip_path(poly)

    def text(
        self,
        txt: str,
        pos: tuple[float, float],
        height: float = 3.0,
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
        ent = self.msp.add_text(txt, height=height, dxfattribs={"layer": layer, "style": "GB_ZH"})
        ent.set_placement(pos, align=align_map.get((ha, va), ezdxf.enums.TextEntityAlignment.BOTTOM_LEFT))
        fs = height * 2.55
        c = color_mpl if color_mpl else ("#000000" if layer in ("06_FRAME", "07_TEXT") else "#005A9C")
        self.ax.text(pos[0], pos[1], txt, fontsize=fs, ha=ha, va=va, color=c, fontweight=weight)

    def dim_linear(
        self,
        p1: tuple[float, float],
        p2: tuple[float, float],
        base: tuple[float, float],
        angle: float = 0.0,
        text: str | None = None,
        text_offset: tuple[float, float] = (0.0, 0.0),
    ) -> None:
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
        dim = self.msp.add_linear_dim(**kwargs)
        dim.render()

        rad = math.radians(angle)
        dx, dy = math.cos(rad), math.sin(rad)

        def proj(p: tuple[float, float]) -> tuple[float, float]:
            t = (p[0] - base[0]) * dx + (p[1] - base[1]) * dy
            return (base[0] + t * dx, base[1] + t * dy)

        q1 = proj(p1)
        q2 = proj(p2)
        dist = math.hypot(q2[0] - q1[0], q2[1] - q1[1])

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

        if dist > 6.0:
            self.ax.annotate(
                "",
                xy=q2,
                xytext=q1,
                arrowprops=dict(arrowstyle="<->", color="#005A9C", lw=0.65, shrinkA=0, shrinkB=0, mutation_scale=7.5),
            )
        else:
            ux, uy = (q2[0] - q1[0]) / max(dist, 1e-6), (q2[1] - q1[1]) / max(dist, 1e-6)
            self.ax.plot([q1[0] - 5.0 * ux, q2[0] + 5.0 * ux], [q1[1] - 5.0 * uy, q2[1] + 5.0 * uy], color="#005A9C", lw=0.65)
            self.ax.annotate("", xy=q1, xytext=(q1[0] - 5.0 * ux, q1[1] - 5.0 * uy),
                             arrowprops=dict(arrowstyle="->", color="#005A9C", lw=0.65, shrinkA=0, shrinkB=0, mutation_scale=7.0))
            self.ax.annotate("", xy=q2, xytext=(q2[0] + 5.0 * ux, q2[1] + 5.0 * uy),
                             arrowprops=dict(arrowstyle="->", color="#005A9C", lw=0.65, shrinkA=0, shrinkB=0, mutation_scale=7.0))

        lbl = text if text is not None else f"{dist:.2f}"
        lbl = lbl.replace("%%c", "Ø").replace("%%C", "Ø").replace("%%p", "±").replace("%%d", "°")
        mx = 0.5 * (q1[0] + q2[0]) + text_offset[0]
        my = 0.5 * (q1[1] + q2[1]) + text_offset[1]
        is_vert = abs(math.sin(rad)) > 0.7
        rot = 90.0 if is_vert else 0.0
        off_n = 1.1
        tx, ty = (mx - off_n, my) if is_vert else (mx, my + off_n)
        self.ax.text(
            tx, ty, lbl, fontsize=6.8, color="#005A9C",
            ha="center", va="center" if is_vert else "bottom", rotation=rot,
            bbox=dict(boxstyle="square,pad=0.08", facecolor="#FFFFFF", edgecolor="none", alpha=0.88),
        )

    def dim_diameter(
        self,
        center: tuple[float, float],
        r: float,
        angle: float = 45.0,
        text: str | None = None,
        ext_len: float = 10.0,
    ) -> None:
        kwargs: dict = {
            "center": center,
            "radius": r,
            "angle": angle,
            "dimstyle": "GB_DIM",
            "dxfattribs": {"layer": "05_DIM"},
        }
        if text is not None:
            kwargs["text"] = text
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
        lbl = text if text is not None else f"Ø{2.0 * r:.2f}"
        self.ax.text(
            0.5 * (p_out[0] + p_tail[0]), p_out[1] + 0.8, lbl,
            fontsize=6.8, color="#005A9C", ha="center", va="bottom",
            bbox=dict(boxstyle="square,pad=0.08", facecolor="#FFFFFF", edgecolor="none", alpha=0.88),
        )

    def callout(self, xy: tuple[float, float], xytext: tuple[float, float], label: str, ha: str = "left") -> None:
        sx = 1.0 if ha == "left" else -1.0
        tail = (xytext[0] + sx * max(16.0, len(label) * 1.75), xytext[1])
        self.msp.add_leader([xy, xytext, tail], dxfattribs={"layer": "05_DIM", "dimstyle": "GB_DIM"})
        self.text(label, (xytext[0] + sx * 1.2, xytext[1] + 0.6), height=2.5, ha=ha, va="bottom", layer="05_DIM", color_mpl="#005A9C")
        self.ax.annotate("", xy=xy, xytext=xytext,
                         arrowprops=dict(arrowstyle="->", color="#005A9C", lw=0.65, shrinkA=0, shrinkB=0, mutation_scale=7.5))
        self.ax.plot([xytext[0], tail[0]], [xytext[1], tail[1]], color="#005A9C", lw=0.65)

    def roughness(self, tip: tuple[float, float], ra_text: str, direction: int = 1) -> None:
        """绘制国标粗糙度符号 (tip 指向被加工表面, direction=+1 向上, -1 向下)。"""
        x, y = tip
        h = 2.6 * direction
        dx_l = 1.5
        dx_r = 3.0
        p_l = (x - dx_l, y + h)
        p_r = (x + dx_r, y + 2.0 * h)
        p_tail = (p_r[0] + 6.5, p_r[1])
        self.polyline([p_l, tip, p_r, p_tail], closed=False, layer="05_DIM")
        self.line(p_l, (x + dx_l, y + h), layer="05_DIM")
        va = "bottom" if direction > 0 else "top"
        y_txt = p_r[1] + (0.4 if direction > 0 else -0.4)
        self.text(ra_text, (p_r[0] + 0.4, y_txt), height=2.2, ha="left", va=va, layer="05_DIM", color_mpl="#005A9C")

    def _draw_frame_and_title_block(self) -> None:
        W, H = self.W, self.H
        self.rect(0.0, 0.0, W, H, layer="04_HATCH")
        self.rect(25.0, 5.0, W - 30.0, H - 10.0, layer="06_FRAME")

        tx0 = W - 5.0 - 140.0
        ty0 = 5.0
        tw, th = 140.0, 36.0
        self.rect(tx0, ty0, tw, th, layer="06_FRAME")
        for ry in (ty0 + 9.0, ty0 + 18.0, ty0 + 27.0):
            self.line((tx0, ry), (tx0 + tw, ry), layer="06_FRAME")
        self.line((tx0 + 22.0, ty0), (tx0 + 22.0, ty0 + 36.0), layer="06_FRAME")
        self.line((tx0 + 78.0, ty0), (tx0 + 78.0, ty0 + 36.0), layer="06_FRAME")
        self.line((tx0 + 100.0, ty0), (tx0 + 100.0, ty0 + 36.0), layer="06_FRAME")

        rows = [
            (ty0 + 31.5, "零件名称", "M1 中间滑移轴", "图号", "HCG-M1-01"),
            (ty0 + 22.5, "材料", "45钢 (调质 HRC28~32)", "比例", "1:1"),
            (ty0 + 13.5, "数量", "1 件", "单位", "mm (第一角法)"),
            (ty0 + 4.5, "项目", "手摇两级变速发电机", "日期", DESIGN_DATE),
        ]
        for yc, k1, v1, k2, v2 in rows:
            self.text(k1, (tx0 + 11.0, yc), height=2.6, ha="center", va="center", layer="07_TEXT", color_mpl="#000000")
            self.text(v1, (tx0 + 50.0, yc), height=2.7, ha="center", va="center", layer="07_TEXT", color_mpl="#000000", weight="bold" if k1 == "零件名称" else "normal")
            self.text(k2, (tx0 + 89.0, yc), height=2.6, ha="center", va="center", layer="07_TEXT", color_mpl="#000000")
            self.text(v2, (tx0 + 120.0, yc), height=2.6, ha="center", va="center", layer="07_TEXT", color_mpl="#000000")

        nx0, ny0 = 29.0, 9.0
        self.text("技术要求：", (nx0, ny0 + len(self.tech_notes) * 5.0 + 1.0), height=2.8, ha="left", va="bottom", layer="07_TEXT", color_mpl="#000000", weight="bold")
        for idx, note in enumerate(self.tech_notes):
            yy = ny0 + (len(self.tech_notes) - 1 - idx) * 5.0
            self.text(f"{idx + 1}. {note}", (nx0, yy), height=2.3, ha="left", va="bottom", layer="07_TEXT", color_mpl="#222222")

    def save(self, stem: str) -> tuple[Path, Path, Path]:
        dxf_path = OUT_DIR / f"{stem}.dxf"
        pdf_path = OUT_DIR / f"{stem}.pdf"
        png_path = OUT_DIR / f"{stem}.png"
        self.fig.savefig(str(pdf_path), format="pdf", facecolor="#FFFFFF")
        self.fig.savefig(str(png_path), format="png", dpi=200, facecolor="#FFFFFF")
        plt.close(self.fig)
        self.doc.saveas(str(dxf_path))
        return dxf_path, pdf_path, png_path


def generate_2d_machining_drawing(d: M1Dims) -> tuple[Path, Path, Path, Path]:
    c = d.chamfer
    cr = d.rear_shoulder_chamfer
    x_shoulder = d.l_front + d.l_round + d.l_flat
    tech_notes = [
        f"3处外缘倒角 {c:.1f}×45°（X=0/{d.l_front:.0f}/{d.l_total:.0f} mm），右台肩（X={x_shoulder:.1f} mm）倒角 {cr:.1f}×45°（端面缩至 Ø{d.d_mid - 2 * cr:.1f}）；总长 {d.l_total:.2f} mm。",
        f"前端 Ø{d.d_front:.2f} g6 与后端 Ø{d.d_rear:.2f} g6 磨削同轴度 ≤0.02 mm，其余未注表面 Ra3.2。",
        f"仅中右 {d.l_flat:.2f} mm 单面铣平 2.00 mm 成单D {d.single_d_h:.2f} (0/-0.05)，平面度 ≤0.02；中左 {d.l_round:.2f} mm 纯圆 Ø{d.d_mid:.2f} h8。",
        "前端取消切槽（配合 P19 通用前端隔套），后端 Ø10.00 g6 直进 6000-2RS 轴承。",
    ]
    sh = MachiningSheet(tech_notes)

    # ------------------------------------------------------------------
    # 1. 主视图 (1:1): x0 = 42.0, yc = 152.0
    # ------------------------------------------------------------------
    x0, yc = 42.0, 152.0
    x1 = x0 + d.l_front
    x2 = x1 + d.l_round
    x3 = x2 + d.l_flat
    x4 = x3 + d.l_rear

    # 1a. 前端 Ø10 (无槽，X=0 处 0.5×45° 倒角)
    front_pts = [
        (x0, yc - (d.r_front - c)),
        (x0 + c, yc - d.r_front),
        (x1, yc - d.r_front),
        (x1, yc + d.r_front),
        (x0 + c, yc + d.r_front),
        (x0, yc + (d.r_front - c)),
    ]
    sh.polyline(front_pts, closed=True)
    sh.line((x0 + c, yc - d.r_front), (x0 + c, yc + d.r_front))

    # 1b. 中左纯圆 Ø16 (X=32 处 0.5×45° 倒角)
    round_pts = [
        (x1, yc - (d.r_mid - c)),
        (x1 + c, yc - d.r_mid),
        (x2, yc - d.r_mid),
        (x2, yc + d.r_mid),
        (x1 + c, yc + d.r_mid),
        (x1, yc + (d.r_mid - c)),
    ]
    sh.polyline(round_pts, closed=True)
    sh.line((x1 + c, yc - d.r_mid), (x1 + c, yc + d.r_mid))

    # 1c. 中右单 D 段 [x2, x3]: 上侧切平至 yc + hf (yc + 6.0), 下侧右肩 X=127.5 有 1.2×45° 倒角 (yc - 6.8)
    flat_pts = [
        (x2, yc - d.r_mid),
        (x3 - cr, yc - d.r_mid),
        (x3, yc - (d.r_mid - cr)),
        (x3, yc + d.hf),
        (x2, yc + d.hf),
    ]
    sh.polyline(flat_pts, closed=True)
    sh.line((x3 - cr, yc - d.r_mid), (x3 - cr, yc + d.hf))

    # 1d. 后端 Ø10 段 [x3, x4] (含 X=136 右端 0.5×45° 倒角)
    rear_pts = [
        (x3, yc - d.r_rear),
        (x4 - c, yc - d.r_rear),
        (x4, yc - (d.r_rear - c)),
        (x4, yc + (d.r_rear - c)),
        (x4 - c, yc + d.r_rear),
        (x3, yc + d.r_rear),
    ]
    sh.polyline(rear_pts, closed=True)
    sh.line((x4 - c, yc - d.r_rear), (x4 - c, yc + d.r_rear))

    # 中心线与标题
    sh.line((x0 - 5.0, yc), (x4 + 5.0, yc), layer="03_CENTER")
    sh.text("主视图 (1:1)", (0.5 * (x0 + x4), yc + 41.0), height=3.2, ha="center", va="bottom", weight="bold")

    # A-A 剖切符号 (位于中右单D段中点)
    xa = x2 + 0.5 * d.l_flat
    sh.line((xa, yc + 9.5), (xa, yc + 13.5), layer="01_OUTLINE")
    sh.line((xa, yc - 9.5), (xa, yc - 13.5), layer="01_OUTLINE")
    sh.text("A", (xa - 2.5, yc + 11.5), height=2.8, ha="right", va="center")
    sh.text("A", (xa - 2.5, yc - 11.5), height=2.8, ha="right", va="center")

    # 主视图上侧长度标注
    sh.dim_linear((x0, yc + d.r_front), (x1, yc + d.r_front), (x0, yc + 18.0), text=f"{d.l_front:.2f}")
    sh.dim_linear((x1, yc + d.r_mid), (x2, yc + d.r_mid), (x1, yc + 18.0), text=f"{d.l_round:.2f}")
    sh.dim_linear((x2, yc + d.hf), (x3, yc + d.hf), (x2, yc + 18.0), text=f"{d.l_flat:.2f}")
    sh.dim_linear((x3, yc + d.r_rear), (x4, yc + d.r_rear), (x3, yc + 18.0), text=f"{d.l_rear:.2f}")
    sh.dim_linear((x0, yc + d.r_front), (x4, yc + d.r_rear), (x0, yc + 28.0), text=f"{d.l_total:.2f}")

    # 主视图下侧直径与倒角引线标注（全部满足 ha="left" 时 xytext[0]>=xy[0]、ha="right" 时 xytext[0]<=xy[0]，且在图框 x>=28 内、避开字母 A）
    sh.callout((x0 + 0.25, yc - d.r_front + 0.25), (x0 + 3.0, yc - 13.0), f"3×{c:.1f}×45°", ha="left")
    sh.callout((x0 + 24.0, yc - d.r_front), (x0 + 26.0, yc - 24.0), f"Ø{d.d_front:.2f} g6", ha="left")
    sh.callout((x1 + 0.5 * d.l_round, yc - d.r_mid), (x1 + 20.0, yc - 24.0), f"Ø{d.d_mid:.2f} h8 (纯圆)", ha="left")
    sh.callout((x2 + 34.0, yc - d.r_mid), (x2 + 36.0, yc - 24.0), f"Ø{d.d_mid:.2f} h8 (单D {d.single_d_h:.2f})", ha="left")
    sh.callout((x3 - 0.6, yc - d.r_mid + 0.6), (x3 - 3.0, yc - 15.0), f"右肩 {cr:.1f}×45°", ha="right")
    sh.callout((x3 + 0.5 * d.l_rear, yc - d.r_rear), (x3 + 7.5, yc - 14.0), f"Ø{d.d_rear:.2f} g6", ha="left")

    # 粗糙度标记 (Ra1.6: 前后轴颈 + 单D平面; Ra3.2: 纯圆台肩)
    sh.roughness((x0 + 10.0, yc + d.r_front), "Ra1.6", direction=1)
    sh.roughness((x2 + 12.0, yc + d.hf), "Ra1.6", direction=1)
    sh.roughness((x1 + 12.0, yc + d.r_mid), "Ra3.2", direction=1)

    # ------------------------------------------------------------------
    # 2. 俯视图 (1:1): 与主视图严格长对正 x0 = 42.0, yc_top = 86.0
    # ------------------------------------------------------------------
    yc_top = 86.0
    top_front_pts = [
        (x0, yc_top - (d.r_front - c)),
        (x0 + c, yc_top - d.r_front),
        (x1, yc_top - d.r_front),
        (x1, yc_top + d.r_front),
        (x0 + c, yc_top + d.r_front),
        (x0, yc_top + (d.r_front - c)),
    ]
    sh.polyline(top_front_pts, closed=True)
    sh.line((x0 + c, yc_top - d.r_front), (x0 + c, yc_top + d.r_front))

    # 中间 Ø16 段外轮廓 [x1, x3] (X=32 处 0.5×45° 倒角, X=127.5 处 1.2×45° 倒角)
    top_mid_pts = [
        (x1, yc_top - (d.r_mid - c)),
        (x1 + c, yc_top - d.r_mid),
        (x3 - cr, yc_top - d.r_mid),
        (x3, yc_top - (d.r_mid - cr)),
        (x3, yc_top + (d.r_mid - cr)),
        (x3 - cr, yc_top + d.r_mid),
        (x1 + c, yc_top + d.r_mid),
        (x1, yc_top + (d.r_mid - c)),
    ]
    sh.polyline(top_mid_pts, closed=True)
    sh.line((x1 + c, yc_top - d.r_mid), (x1 + c, yc_top + d.r_mid))
    sh.line((x3 - cr, yc_top - d.r_mid), (x3 - cr, yc_top + d.r_mid))

    # 中右 61.50 mm 单 D 铣扁矩形面 (宽度严格 2*sqrt(8^2 - 6^2) = 10.583 mm)
    half_w = 0.5 * d.flat_chord_w
    sh.rect(x2, yc_top - half_w, d.l_flat, d.flat_chord_w)

    # 后端 Ø10 段 [x3, x4]
    top_rear_pts = [
        (x3, yc_top - d.r_rear),
        (x4 - c, yc_top - d.r_rear),
        (x4, yc_top - (d.r_rear - c)),
        (x4, yc_top + (d.r_rear - c)),
        (x4 - c, yc_top + d.r_rear),
        (x3, yc_top + d.r_rear),
    ]
    sh.polyline(top_rear_pts, closed=True)
    sh.line((x4 - c, yc_top - d.r_rear), (x4 - c, yc_top + d.r_rear))

    sh.line((x0 - 5.0, yc_top), (x4 + 5.0, yc_top), layer="03_CENTER")
    sh.roughness((x3 + 6.0, yc_top + d.r_rear), "Ra1.6", direction=1)
    sh.text("俯视图 (1:1)", (0.5 * (x0 + x4), yc_top + d.r_mid + 3.5), height=3.2, ha="center", va="bottom", weight="bold")
    sh.callout((x2 + 0.5 * d.l_flat, yc_top - half_w), (x2 + 34.0, yc_top - 18.0),
               f"({d.flat_chord_w:.2f}) 单D铣扁面", ha="left")

    # ------------------------------------------------------------------
    # 3. A-A 移出断面 (1:1): cx = 236.0, cy = 152.0, 真实半径 r = 8.00 mm
    # ------------------------------------------------------------------
    cx, cy = 236.0, 152.0
    r = d.r_mid
    hf = d.hf
    ang = math.degrees(math.asin(hf / r))  # 48.590378°
    ang1 = 180.0 - ang                     # 131.409622°
    ang2 = 360.0 + ang                     # 408.590378°
    dx = math.sqrt(r**2 - hf**2)

    sh.arc((cx, cy), r, ang1, ang2)
    sh.line((cx - dx, cy + hf), (cx + dx, cy + hf))
    # 顶部被切去的原圆弧参考虚线，方便右侧标注切深 2.00
    sh.arc((cx, cy), r, ang, 180.0 - ang, layer="02_HIDDEN")
    sh.center_cross(cx, cy, r)

    pts_aa = [
        (cx + r * math.cos(math.radians(a)), cy + r * math.sin(math.radians(a)))
        for a in np.linspace(ang1, ang2, 64)
    ]
    sh.hatch_polygon(pts_aa, spacing=1.6)

    sh.text("A-A 移出断面 (1:1)", (cx, cy + r + 15.0), height=3.2, ha="center", va="bottom", weight="bold")
    sh.dim_diameter((cx, cy), r, angle=315.0, text=f"Ø{d.d_mid:.2f} h8", ext_len=9.0)
    sh.dim_linear((cx, cy - r), (cx, cy + hf), (cx - r - 12.0, cy), angle=90.0, text=f"{d.single_d_h:.2f} (0/-0.05)")
    sh.callout((cx + dx, cy + hf), (cx + r + 10.0, cy + r + 4.0), f"切深 {r - hf:.2f}", ha="left")

    dxf_path, pdf_path, png_path = sh.save("M1_中间滑移轴_加工图")
    dwg_path = convert_dxf_to_dwg(dxf_path)
    return dxf_path, pdf_path, png_path, dwg_path


def convert_dxf_to_dwg(dxf_path: Path) -> Path:
    """在 ASCII 临时目录调用 AutoCAD 2026 accoreconsole 转换并回读 AUDIT 校验。"""
    tmp_dir = Path(r"C:\Temp\m1_dwg_conv")
    tmp_dir.mkdir(parents=True, exist_ok=True)
    tmp_dxf = tmp_dir / "M1_machining.dxf"
    tmp_dwg = tmp_dir / "M1_machining.dwg"
    scr_conv = tmp_dir / "conv.scr"
    scr_audit = tmp_dir / "audit.scr"

    shutil.copy2(dxf_path, tmp_dxf)
    if tmp_dwg.exists():
        tmp_dwg.unlink()

    scr_conv.write_text(
        "_.AUDIT\n_Y\n_.ZOOM\n_E\n_.SAVEAS\n2018\n" + str(tmp_dwg) + "\n_.QUIT\n_Y\n",
        encoding="ascii",
    )
    res1 = subprocess.run(
        [str(ACCORECONSOLE), "/i", str(tmp_dxf), "/s", str(scr_conv)],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=90,
    )
    if not tmp_dwg.exists():
        raise RuntimeError(f"accoreconsole 转换 DWG 失败:\n{res1.stdout}\n{res1.stderr}")

    dwg_out = OUT_DIR / "M1_中间滑移轴_加工图.dwg"
    try:
        shutil.copy2(tmp_dwg, dwg_out)
    except PermissionError:
        dwg_out = OUT_DIR / "M1_中间滑移轴_加工图.pending.dwg"
        shutil.copy2(tmp_dwg, dwg_out)
        print(f"[WARN] M1_中间滑移轴_加工图.dwg 被外部程序占用，已写入 {dwg_out.name}")

    scr_audit.write_text("_.AUDIT\n_Y\n_.QUIT\n", encoding="ascii")
    res2 = subprocess.run(
        [str(ACCORECONSOLE), "/i", str(tmp_dwg), "/s", str(scr_audit)],
        capture_output=True,
        timeout=90,
    )
    raw_out = res2.stdout
    try:
        txt_out = raw_out.decode("utf-16-le") if b"\x00" in raw_out[:200] else raw_out.decode("utf-8", errors="replace")
    except Exception:
        txt_out = raw_out.decode("gbk", errors="replace")
    audit_lines = [
        ln.strip() for ln in txt_out.splitlines()
        if any(k in ln.lower() for k in ("error", "fixed", "audit", "错误", "修复", "总计", "已发现"))
    ]
    print("[DWG AUDIT]", " | ".join(audit_lines[-8:]) if audit_lines else "completed")
    return dwg_out


# ==============================================================================
# 任务 2：SOLIDWORKS 2026 原生参数化 .SLDPRT 与原点归零 .step
# ==============================================================================
def build_solidworks_m1(d: M1Dims) -> tuple[Path, Path, Path, list[str], tuple[float, ...]]:
    import win32com.client

    sw = win32com.client.Dispatch("SldWorks.Application")
    tpl = sw.GetUserPreferenceStringValue(8)
    if not tpl or not Path(tpl).exists():
        for cand in [
            r"C:\ProgramData\SolidWorks\SOLIDWORKS 2026\templates\gb_part.prtdot",
            r"E:\Program Files\SOLIDWORKS Corp\SOLIDWORKS\lang\chinese-simplified\Tutorial\part.prtdot",
        ]:
            if Path(cand).exists():
                tpl = cand
                break

    doc = sw.NewDocument(tpl, 0, 0, 0)
    if doc is None:
        raise RuntimeError("SOLIDWORKS NewDocument 返回 None，无法创建零件文档。")
    doc_title = doc.GetTitle

    try:
        # 单位设为 MMGS (API 坐标单位仍为米 m)
        doc.SetUserPreferenceIntegerValue(247, 1)
        sw.SetUserPreferenceToggle(10, False)  # 关闭创建草图时自动弹出尺寸输入框

        sk_mgr = doc.SketchManager
        feat_mgr = doc.FeatureManager
        ext = doc.Extension

        mm = 1e-3
        x0 = 0.0
        x1 = d.l_front * mm
        x2 = (d.l_front + d.l_round) * mm
        x3 = (d.l_front + d.l_round + d.l_flat) * mm
        x4 = d.l_total * mm
        r10 = d.r_front * mm
        r16 = d.r_mid * mm
        r_rear = d.r_rear * mm
        c = d.chamfer * mm
        cr = d.rear_shoulder_chamfer * mm

        def select_plane(names: tuple[str, ...]) -> None:
            feat = doc.FirstFeature
            while feat is not None:
                if feat.Name in names and feat.GetTypeName2 == "RefPlane":
                    if feat.Select2(False, 0):
                        return
                feat = feat.GetNextFeature
            raise RuntimeError(f"无法选中基准面: {names}")

        # 特征 1：前视基准面绘制上半闭合轮廓 + X 轴中心线，旋转 360°
        select_plane(("前视基准面", "Front Plane"))

        sk_mgr.InsertSketch(True)
        sk_mgr.AddToDB = True

        # 中心线 (绕 X 轴 Y=0 旋转)
        sk_mgr.CreateCenterLine(0.0, 0.0, 0.0, x4, 0.0, 0.0)

        # 上半闭合轮廓 (包含 4 段阶梯无槽、3 处 0.5×45° 倒角与右台肩 1.2×45° 倒角)
        pts = [
            (x0, 0.0),
            (x0, r10 - c),
            (x0 + c, r10),
            (x1, r10),
            (x1, r16 - c),
            (x1 + c, r16),
            (x3 - cr, r16),
            (x3, r16 - cr),
            (x3, r_rear),
            (x4 - c, r_rear),
            (x4, r_rear - c),
            (x4, 0.0),
            (x0, 0.0),
        ]
        for p, q in zip(pts[:-1], pts[1:]):
            sk_mgr.CreateLine(p[0], p[1], 0.0, q[0], q[1], 0.0)

        sk_mgr.AddToDB = False
        sk_mgr.InsertSketch(True)

        rev_feat = feat_mgr.FeatureRevolve2(
            True, True, False, False, False, False,
            0, 0, 2.0 * math.pi, 0.0,
            False, False, 0.0, 0.0,
            0, 0.0, 0.0,
            True, True, True,
        )
        if rev_feat is None:
            raise RuntimeError("FeatureRevolve2 创建旋转凸台失败")

        # 特征 2：前视基准面绘制矩形 X∈[0.066, 0.122], Y∈[0.006, 0.012]，双侧完全贯穿切除
        select_plane(("前视基准面", "Front Plane"))
        sk_mgr.InsertSketch(True)
        sk_mgr.AddToDB = True
        sk_mgr.CreateCornerRectangle(x2, d.hf * mm, 0.0, x3, 0.012, 0.0)
        sk_mgr.AddToDB = False
        sk_mgr.InsertSketch(True)

        cut_feat = feat_mgr.FeatureCut4(
            False, False, False,
            1, 1, 0.0, 0.0,
            False, False, False, False, 0.0, 0.0,
            False, False, False, False, False,
            True, True, False, False, False,
            0, 0.0, False, False,
        )
        if cut_feat is None:
            raise RuntimeError("FeatureCut4 创建拉伸切除失败")

        # 材料设定
        doc.SetMaterialPropertyName2("", SW_MAT_DB, SW_MAT_NAME)
        doc.ForceRebuild3(False)

        # 获取特征树与包围盒
        feat_names: list[str] = []
        feat = doc.FirstFeature
        while feat is not None:
            fname = feat.Name
            ftype = feat.GetTypeName2
            if ftype in ("Revolution", "ICE", "Extrusion", "Cut", "ProfileFeature", "RefPlane", "MaterialFolder"):
                feat_names.append(f"{fname} ({ftype})")
            feat = feat.GetNextFeature

        box_m = doc.GetPartBox(True)
        box_mm = tuple(round(v * 1000.0, 4) for v in box_m)

        # 导出文件
        sldprt_path = OUT_DIR / "M1_中间滑移轴.SLDPRT"
        step_path = OUT_DIR / "M1_中间滑移轴_加工版.step"
        bmp_path = OUT_DIR / "_tmp_sw_preview.bmp"
        png_path = OUT_DIR / "M1_中间滑移轴_SW预览.png"

        doc.SaveAs3(str(sldprt_path), 0, 2)
        doc.SaveAs3(str(step_path), 0, 2)

        doc.ShowNamedView2("*等轴测", 7)
        doc.ViewZoomtofit2()
        doc.SaveBMP(str(bmp_path), 1920, 1080)
        if bmp_path.exists():
            with Image.open(bmp_path) as im:
                im.save(png_path)
            bmp_path.unlink()

        return sldprt_path, step_path, png_path, feat_names, box_mm
    finally:
        sw.CloseDoc(doc_title)


# ==============================================================================
# 任务 3：数值与几何切片验算
# ==============================================================================
def verify_outputs(d: M1Dims, dxf_path: Path, step_path: Path) -> None:
    # 1. DXF 审计与几何检验
    doc = ezdxf.readfile(str(dxf_path))
    auditor = doc.audit()
    assert len(auditor.errors) == 0 and len(auditor.fixes) == 0, (
        f"DXF audit failed: errors={auditor.errors}, fixes={auditor.fixes}"
    )

    msp = doc.modelspace()
    aa_arcs = [
        e for e in msp.query("ARC")
        if e.dxf.layer == "01_OUTLINE" and abs(e.dxf.center.x - 236.0) < 0.1 and abs(e.dxf.center.y - 152.0) < 0.1
    ]
    assert len(aa_arcs) == 1, f"Expected 1 A-A ARC, got {len(aa_arcs)}"
    aa_arc = aa_arcs[0]
    assert abs(aa_arc.dxf.radius - 8.0) < 1e-6, f"A-A radius {aa_arc.dxf.radius} != 8.000"
    assert 130.0 < aa_arc.dxf.start_angle < 133.0 and 47.0 < aa_arc.dxf.end_angle < 50.0, (
        f"A-A arc angles invalid: {aa_arc.dxf.start_angle} -> {aa_arc.dxf.end_angle}"
    )

    # 俯视图单 D 矩形宽度
    flat_rects = []
    for pl in msp.query("LWPOLYLINE"):
        if pl.dxf.layer != "01_OUTLINE":
            continue
        pts = list(pl.get_points("xy"))
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        if abs((max(xs) - min(xs)) - d.l_flat) < 0.05 and abs(0.5 * (min(ys) + max(ys)) - 86.0) < 0.05:
            flat_rects.append(max(ys) - min(ys))
    assert len(flat_rects) == 1 and abs(flat_rects[0] - d.flat_chord_w) < 0.01, (
        f"Top view flat rect width invalid: {flat_rects}"
    )

    # 主视图总长 (01_OUTLINE 实体在 Y∈[140, 164] 内的 X 跨度)
    front_xs = []
    for ent in msp:
        if ent.dxf.layer != "01_OUTLINE":
            continue
        if ent.dxftype() == "LWPOLYLINE":
            for x, y in ent.get_points("xy"):
                if 140.0 <= y <= 164.0:
                    front_xs.append(x)
    front_len = max(front_xs) - min(front_xs)
    assert abs(front_len - d.l_total) < 1e-4, f"Front view length {front_len} != {d.l_total}"

    print(
        f"[DXF VERIFY OK] audit errors=0 fixes=0 | A-A R={aa_arc.dxf.radius:.3f} mm "
        f"({aa_arc.dxf.start_angle:.2f}°->{aa_arc.dxf.end_angle:.2f}°) | "
        f"top_flat_w={flat_rects[0]:.3f} mm | front_len={front_len:.3f} mm"
    )

    # 2. CadQuery STEP 切片与包围盒验算
    import cadquery as cq

    shape = cq.importers.importStep(str(step_path))
    bb = shape.val().BoundingBox()
    assert abs(bb.xmin - 0.0) < 0.005 and abs(bb.xmax - 136.0) < 0.005
    assert abs(bb.ymin + 8.0) < 0.005 and abs(bb.ymax - 8.0) < 0.005
    assert abs(bb.zmin + 8.0) < 0.005 and abs(bb.zmax - 8.0) < 0.005

    def slice_yz_bounds(x_pos: float) -> tuple[float, float, float, float]:
        from OCP.BRepAlgoAPI import BRepAlgoAPI_Section
        from OCP.gp import gp_Pln, gp_Pnt, gp_Dir
        pln = gp_Pln(gp_Pnt(x_pos, 0.0, 0.0), gp_Dir(1.0, 0.0, 0.0))
        sec = BRepAlgoAPI_Section(shape.val().wrapped, pln)
        sec.Build()
        sbb = cq.Shape.cast(sec.Shape()).BoundingBox()
        return (sbb.ymin, sbb.ymax, sbb.zmin, sbb.zmax)

    s94 = slice_yz_bounds(94.0)
    s15 = slice_yz_bounds(15.0)
    s49 = slice_yz_bounds(49.0)
    s127_5 = slice_yz_bounds(127.49)
    s132 = slice_yz_bounds(132.0)
    s0_25 = slice_yz_bounds(0.25)

    assert abs((s94[1] - s94[0]) - 14.0) < 0.01 and abs(s94[1] - 6.0) < 0.01
    assert abs((s15[1] - s15[0]) - 10.0) < 0.01
    assert abs((s49[1] - s49[0]) - 16.0) < 0.01
    assert abs(s127_5[0] + 6.81) < 0.05
    assert abs((s132[1] - s132[0]) - 10.0) < 0.01
    assert abs(s0_25[1] - 4.75) < 0.02

    print(
        f"[STEP VERIFY OK] BBox X=[{bb.xmin:.3f}, {bb.xmax:.3f}], Y=[{bb.ymin:.3f}, {bb.ymax:.3f}], Z=[{bb.zmin:.3f}, {bb.zmax:.3f}]"
    )
    print(
        f"  X=15.0: Ø={s15[1]-s15[0]:.3f} | X=49.0: Ø={s49[1]-s49[0]:.3f} | "
        f"X=94.0: Y=[{s94[0]:.3f}, {s94[1]:.3f}] (H={s94[1]-s94[0]:.3f}) | "
        f"X=127.49: Y_min={s127_5[0]:.3f} | X=132.0: Ø={s132[1]-s132[0]:.3f} | X=0.25: Y_max={s0_25[1]:.3f}"
    )


def main() -> None:
    d = load_m1_dims()
    print(f"M1 动态参数: l_front={d.l_front}, l_round={d.l_round}, l_flat={d.l_flat}, l_rear={d.l_rear}, total={d.l_total}")

    dxf_path, pdf_path, png_path, dwg_path = generate_2d_machining_drawing(d)
    sldprt_path, step_path, sw_png_path, feat_names, box_mm = build_solidworks_m1(d)

    print("[SW FEATURES]", " -> ".join(feat_names))
    print("[SW GetPartBox (mm)]", box_mm)

    verify_outputs(d, dxf_path, step_path)

    print("\n=== DELIVERABLES ===")
    for p in (dxf_path, pdf_path, png_path, dwg_path, sldprt_path, step_path, sw_png_path):
        print(f"{p} | {p.stat().st_size} bytes")


if __name__ == "__main__":
    main()
