"""
精确数学渐开线直齿轮生成器 (CadQuery 2.8.0 / OpenCASCADE B-Rep)
所有基础齿轮参数默认从 cad.params 导入（单一真源）。
"""

from __future__ import annotations

import math
from typing import Iterable, Optional

import cadquery as cq

from cad.params import (
    ALPHA_DEG,
    BACKLASH_PER_TOOTH,
    C_STAR,
    HA_STAR,
    MODULE,
    P3_BORE_ACROSS,
    S_MID_FLAT_DIA,
)


def involute_point(rb: float, t: float) -> tuple[float, float]:
    """给定基圆半径 rb 和展角参数 t (rad)，返回标准渐开线直角坐标 (x, y)。"""
    x = rb * (math.cos(t) + t * math.sin(t))
    y = rb * (math.sin(t) - t * math.cos(t))
    return x, y


def involute_angle_at_radius(rb: float, r: float) -> float:
    """给定基圆半径 rb 和目标半径 r (>= rb)，返回对应的展角参数 t。"""
    if r <= rb:
        return 0.0
    return math.sqrt((r / rb) ** 2 - 1.0)


def inv_func(alpha_rad: float) -> float:
    """渐开线函数 inv(alpha) = tan(alpha) - alpha。"""
    return math.tan(alpha_rad) - alpha_rad


def gear_pitch_diameter(z: int, m: float = MODULE) -> float:
    return m * z


def gear_tip_diameter(z: int, m: float = MODULE, ha_star: float = HA_STAR) -> float:
    return m * (z + 2.0 * ha_star)


def gear_root_diameter(
    z: int, m: float = MODULE, ha_star: float = HA_STAR, c_star: float = C_STAR
) -> float:
    return m * (z - 2.0 * (ha_star + c_star))


def build_gear_profile_points(
    z: int,
    m: float = MODULE,
    alpha_deg: float = ALPHA_DEG,
    ha_star: float = HA_STAR,
    c_star: float = C_STAR,
    backlash: float = BACKLASH_PER_TOOTH,
    n_inv_pts: int = 8,
    phase_deg: float = 0.0,
) -> list[tuple[float, float]]:
    """
    生成单个完整外啮合直齿轮的 2D 封闭轮廓点集（位于 XY 平面，中心在原点）。
    - backlash: 单边齿侧隙减薄量 (mm)，即分度圆处半齿厚减小 backlash。
    - phase_deg: 初始旋转相位角 (deg)。当 phase_deg=0 时，第 0 号齿的齿中心线沿 +X 轴。
    """
    alpha = math.radians(alpha_deg)
    rp = 0.5 * m * z
    rb = rp * math.cos(alpha)
    ra = rp + ha_star * m
    rf = rp - (ha_star + c_star) * m

    # 分度圆上的半齿厚角（扣除单边打印侧隙）
    half_tooth_arc = (math.pi * m) / 4.0 - backlash
    half_tooth_angle_p = half_tooth_arc / rp
    # 基圆上的半齿厚角
    half_tooth_angle_b = half_tooth_angle_p + inv_func(alpha)

    t_start = involute_angle_at_radius(rb, max(rb, rf))
    t_end = involute_angle_at_radius(rb, ra)

    # 在分度圆处齿顶半角与渐开线极角的关系
    # 对于标准渐开线从 +X 轴起算，极角 theta(t) = t - atan(t)
    # 若令齿中心线在角度 center_angle 上，则下侧齿廓（-theta）与上侧齿廓（+theta）对称
    pts: list[tuple[float, float]] = []
    pitch_step = 2.0 * math.pi / z
    phase_rad = math.radians(phase_deg)

    # 齿根圆角过渡起始半径（略大于 rf，若 rf < rb 则包含径向段）
    r_fillet_base = rf
    fillet_angular_margin = 0.25 * (math.pi / z - half_tooth_angle_p) * 0.35

    for i in range(z):
        center_ang = i * pitch_step + phase_rad

        # 下侧齿廓（从齿根到齿顶）：极角 = center_ang - (half_tooth_angle_b - inv(theta))
        # 先加一个齿根过渡点（位于下侧齿廓之前）
        if rf < rb:
            # 渐开线起点（rb处）的极角
            ang_rb_low = center_ang - half_tooth_angle_b
            # 齿根处稍微张开一点模拟圆角过渡
            ang_rf_low = ang_rb_low - fillet_angular_margin
            pts.append((r_fillet_base * math.cos(ang_rf_low), r_fillet_base * math.sin(ang_rf_low)))
        else:
            t0 = t_start
            polar_0 = t0 - math.atan(t0)
            ang_rf_low = center_ang - (half_tooth_angle_b - polar_0) - fillet_angular_margin
            pts.append((r_fillet_base * math.cos(ang_rf_low), r_fillet_base * math.sin(ang_rf_low)))

        # 下侧渐开线（从根到顶）
        for k in range(n_inv_pts):
            t = t_start + (t_end - t_start) * (k / (n_inv_pts - 1))
            r_k = rb * math.sqrt(1.0 + t * t)
            polar_k = t - math.atan(t)
            ang = center_ang - (half_tooth_angle_b - polar_k)
            pts.append((r_k * math.cos(ang), r_k * math.sin(ang)))

        # 齿顶圆弧中点（提升齿顶圆精度）
        pts.append((ra * math.cos(center_ang), ra * math.sin(center_ang)))

        # 上侧渐开线（从顶到根）
        for k in range(n_inv_pts - 1, -1, -1):
            t = t_start + (t_end - t_start) * (k / (n_inv_pts - 1))
            r_k = rb * math.sqrt(1.0 + t * t)
            polar_k = t - math.atan(t)
            ang = center_ang + (half_tooth_angle_b - polar_k)
            pts.append((r_k * math.cos(ang), r_k * math.sin(ang)))

        # 上侧齿根过渡点
        if rf < rb:
            ang_rb_high = center_ang + half_tooth_angle_b
            ang_rf_high = ang_rb_high + fillet_angular_margin
            pts.append((r_fillet_base * math.cos(ang_rf_high), r_fillet_base * math.sin(ang_rf_high)))
        else:
            t0 = t_start
            polar_0 = t0 - math.atan(t0)
            ang_rf_high = center_ang + (half_tooth_angle_b - polar_0) + fillet_angular_margin
            pts.append((r_fillet_base * math.cos(ang_rf_high), r_fillet_base * math.sin(ang_rf_high)))

        # 相邻两齿之间的齿槽底部中点（确保齿根圆弧不割齿）
        valley_ang = center_ang + 0.5 * pitch_step
        pts.append((rf * math.cos(valley_ang), rf * math.sin(valley_ang)))

    return pts


def make_double_flat_wire(
    wp: cq.Workplane, outer_dia: float, flat_across: float
) -> cq.Workplane:
    """
    在当前 Workplane 上绘制对称双扁方孔（外圆 outer_dia 被两条平行弦 y = ±flat_across/2 截平）。
    要求 flat_across < outer_dia。
    """
    r = outer_dia / 2.0
    h = flat_across / 2.0
    if h >= r:
        return wp.circle(r)
    x_int = math.sqrt(r * r - h * h)
    # 逆时针描绘：右上圆弧 -> 左上 -> 左下圆弧 -> 右下 -> 闭合
    return (
        wp.moveTo(x_int, h)
        .lineTo(-x_int, h)
        .threePointArc((-r, 0.0), (-x_int, -h))
        .lineTo(x_int, -h)
        .threePointArc((r, 0.0), (x_int, h))
        .close()
    )


def make_single_d_wire(
    wp: cq.Workplane, outer_dia: float, flat_height: float
) -> cq.Workplane:
    """
    在局部 XY 平面绘制标准单 D 封闭线框：
    - 半径 r = outer_dia / 2.0
    - 单平面在 y = +y_flat（y_flat = flat_height - r），底部圆弧完整保留至 y = -r
    - dx = math.sqrt(r**2 - y_flat**2)
    """
    r = outer_dia / 2.0
    y_flat = flat_height - r
    if y_flat >= r:
        return wp.circle(r)
    dx = math.sqrt(r**2 - y_flat**2)
    return (
        wp.moveTo(dx, y_flat)
        .lineTo(-dx, y_flat)
        .threePointArc((0.0, -r), (dx, y_flat))
        .close()
    )


def make_spur_gear(
    z: int,
    width: float,
    m: float = MODULE,
    alpha_deg: float = ALPHA_DEG,
    backlash: float = BACKLASH_PER_TOOTH,
    n_inv_pts: int = 8,
    phase_deg: float = 0.0,
    bore_dia: Optional[float] = None,
    flat_across: Optional[float] = None,
    flat_outer_dia: float = S_MID_FLAT_DIA,
    hub_dia: Optional[float] = None,
    hub_length: float = 0.0,
    lighten_holes: int = 0,
    lighten_hole_dia: float = 0.0,
    lighten_pcd: float = 0.0,
    chamfer_teeth_edges: float = 0.0,
) -> cq.Workplane:
    """
    构建局部坐标系下（轴线沿 +Z，端面位于 Z ∈ [0, width]）的渐开线直齿轮实体。
    - 若同时给出 bore_dia 与 flat_across，则采用双扁方孔（外圆 flat_outer_dia，跨距 flat_across）。
    - 若仅给出 bore_dia，则采用圆孔。
    - 支持可选轮毂（向 Z < 0 或 Z > width 方向延伸，此处默认在 Z ∈ [-hub_length, 0] 增加轮毂，或居中？
      为便于定位，此处设定轮毂从 Z=width 向 +Z 延伸 hub_length，且孔贯穿总长）。
    """
    pts = build_gear_profile_points(
        z=z,
        m=m,
        alpha_deg=alpha_deg,
        backlash=backlash,
        n_inv_pts=n_inv_pts,
        phase_deg=phase_deg,
    )

    gear = cq.Workplane("XY").polyline(pts).close().extrude(width)

    # 可选轮毂（位于 Z ∈ [width, width + hub_length]）
    total_z_min = 0.0
    total_z_max = width
    if hub_dia is not None and hub_length > 0.0:
        hub = (
            cq.Workplane("XY")
            .workplane(offset=width)
            .circle(hub_dia / 2.0)
            .extrude(hub_length)
        )
        gear = gear.union(hub)
        total_z_max = width + hub_length

    total_h = total_z_max - total_z_min + 2.0

    # 切出轴孔
    if flat_across is not None:
        od = bore_dia if bore_dia is not None else flat_outer_dia
        bore_wp = cq.Workplane("XY").workplane(offset=total_z_min - 1.0)
        bore_solid = make_double_flat_wire(bore_wp, od, flat_across).extrude(total_h)
        gear = gear.cut(bore_solid)
    elif bore_dia is not None and bore_dia > 0.0:
        bore_solid = (
            cq.Workplane("XY")
            .workplane(offset=total_z_min - 1.0)
            .circle(bore_dia / 2.0)
            .extrude(total_h)
        )
        gear = gear.cut(bore_solid)

    # 端面减重孔
    if lighten_holes > 0 and lighten_hole_dia > 0.0 and lighten_pcd > 0.0:
        r_pcd = lighten_pcd / 2.0
        holes_wp = cq.Workplane("XY").workplane(offset=-1.0)
        for idx in range(lighten_holes):
            ang = 2.0 * math.pi * idx / lighten_holes
            hx = r_pcd * math.cos(ang)
            hy = r_pcd * math.sin(ang)
            holes_wp = holes_wp.moveTo(hx, hy).circle(lighten_hole_dia / 2.0)
        gear = gear.cut(holes_wp.extrude(width + 2.0))

    # 可选端面微倒角（仅对圆形外缘或简单边缘，齿轮齿廓倒角可能较慢，谨慎使用）
    if chamfer_teeth_edges > 0.0:
        try:
            gear = gear.faces(">Z or <Z").edges().chamfer(chamfer_teeth_edges)
        except Exception:
            pass

    return gear


def orient_gear_to_global_x(
    local_gear: cq.Workplane,
    x_center: float,
    y_center: float,
    z_center: float,
    width: float,
) -> cq.Workplane:
    """
    将局部坐标（轴线沿 +Z，范围 [0, width]）的齿轮旋转并平移至全局坐标系：
    - 齿轮轴线平行于全局 +X 轴
    - 齿轮中心位于 (x_center, y_center, z_center)
    - 旋转方式：绕 Y 轴旋转 +90°（局部 +Z -> 全局 +X，局部 +X -> 全局 -Z，局部 +Y -> 全局 +Y）
    """
    x_start = x_center - width / 2.0
    return (
        local_gear.rotate((0, 0, 0), (0, 1, 0), 90.0)
        .translate((x_start, y_center, z_center))
    )


def meshing_phase_deg(z_driven: int, driver_phase_deg: float = 0.0, z_driver: int = 1) -> float:
    """
    计算两外啮合直齿轮在水平 (+Y) 方向对齿时的从动轮相位角 (deg)。
    原理：
    - 局部坐标绕 Y 轴转 +90° 后，局部 +X 变为全局 -Z，局部 +Y 仍为全局 +Y。
    - 主动轮在 (Y_driver, Z_shaft)，从动轮在 (Y_driven, Z_shaft)，连心线沿全局 +Y 轴（即局部 +Y 轴，90° 方向）。
    - 当主动轮第 0 齿对准局部 +Y（需要旋转角 90°），则从动轮在局部 -Y（270°）处必须是一个齿槽中心。
    - 返回可直接传给 make_spur_gear(..., phase_deg=...) 的精确对齐相位角，使两齿轮在理论中心距处不发生齿顶-齿廓干涉。
    """
    # 若主动轮在 90° 处为齿中心（即 driver_phase_deg = 90°），则从动轮在 270° 处须为齿槽中心
    # 从动轮齿槽中心在 (k + 0.5) * 360 / z_driven，令其等于 270°
    slot_offset = 180.0 / z_driven
    return 270.0 + slot_offset - (driver_phase_deg - 90.0) * (z_driver / z_driven)


if __name__ == "__main__":
    # 快速自测：生成 64T 与 17T 齿轮并验证实体有效性与啮合干涉体积
    from cad.params import A1, B1, X1_CENTER, Y_IN, Y_MID, Z_SHAFT

    g1_local = make_spur_gear(z=64, width=B1, bore_dia=10.0, phase_deg=90.0)
    g2_local = make_spur_gear(
        z=17, width=B1, bore_dia=10.0, phase_deg=meshing_phase_deg(17, 90.0, 64)
    )
    g1 = orient_gear_to_global_x(g1_local, X1_CENTER, Y_IN, Z_SHAFT, B1)
    g2 = orient_gear_to_global_x(g2_local, X1_CENTER, Y_MID, Z_SHAFT, B1)
    inter_vol = g1.intersect(g2).val().Volume()
    print(f"G1 valid={g1.val().isValid()}, G2 valid={g2.val().isValid()}, intersect_vol={inter_vol:.6f} mm^3")
