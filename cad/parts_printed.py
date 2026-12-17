"""
拓竹 H2D Pro 3D 打印件全参数化三维建模 (CadQuery 2.8.0)
包含 P1 ~ P16 全部打印件，及面向免支撑 3D 打印的自动摆盘函数 orient_for_print()。
所有尺寸、公差、热熔螺母孔径与坐标均直接从 cad.params 导入。
"""

from __future__ import annotations

import math

import cadquery as cq

from cad.gears import make_spur_gear, meshing_phase_deg, orient_gear_to_global_x
from cad.params import (
    ACRYLIC_WINDOW_L,
    ACRYLIC_WINDOW_T,
    ACRYLIC_WINDOW_W,
    B1,
    B2,
    BASE_THICKNESS,
    BEARING_BORE_3DP,
    BEARING_FRONT_X,
    BEARING_OD_PRINT,
    BEARING_REAR_X,
    BOBBIN_BARREL_OD,
    BOBBIN_BORE_ID,
    BOBBIN_FLANGE_OD,
    BOBBIN_FLANGE_T,
    BOBBIN_LEN,
    BOBBIN_R_SPAN,
    FORK_INNER_DIA_PRINT,
    FORK_M3_HOLE_PRINT,
    FORK_THICKNESS,
    FRONT_FLANGE_OD,
    GEN_NUM_POLES,
    HEAT_INSERT_M3_DIA,
    HEAT_INSERT_M4_DIA,
    HOUSING_SIDE_WALL_T,
    HOUSING_X,
    HOUSING_Y,
    HOUSING_Z,
    L_INNER,
    M1B_X,
    M4_THROUGH_HOLE_PRINT,
    P2_HUB_DIA,
    P2_HUB_LEN,
    P3_BORE_DIA,
    P3_BORE_SINGLE_D_H,
    P3_CENTERS_S0,
    P3_FLAT_BORE_LEN,
    P3_GROOVE_CENTER_S0,
    P3_GROOVE_DIA,
    P3_GROOVE_X_S0,
    P3_TEETH,
    P4_CENTERS,
    P4_TEETH,
    P5_JOINT_CBORE_DEPTH,
    P5_JOINT_CBORE_DIA,
    P5_JOINT_HOLES_YZ,
    P5_JOINT_THROUGH_DIA,
    P5A_X,
    P6A_FLANGE_HOLES_YZ,
    P6A_X,
    P6A_Y,
    P6A_Z,
    P6B_MOUNT_HOLES_YZ,
    P6B_X,
    P6B_Y,
    P6B_Z,
    P6_CORE_SOCKET_DIA,
    P6_CORE_SOCKET_R,
    P6_STATOR_R_IN,
    P6_STATOR_R_OUT,
    P6_STATOR_X,
    P7_HEIGHT,
    P7_HOLE_DIA,
    P7_HOLE_XS,
    P7_HOLE_YS,
    P7_WIDTH,
    P7_X,
    P9_HANDLE_LEN,
    P14_BORE_ID,
    P14_OD,
    P14_SLOT_SIZE,
    P14_X,
    P14B_HOLE_ANGLES,
    P14B_HOLE_R,
    P14B_ID,
    P14B_X,
    P16_CHUCK_DIA,
    P16_MANDREL_DIA,
    P17_DETENT_DEPTH,
    P17_DETENT_DIA,
    P17_DETENT_XS,
    P17_PIN_DIA,
    P17_PIN_HOLE_DIA,
    P17_PIN_LEN,
    P17_PIN_YZ,
    P17_X,
    P17_Y,
    P17_Z,
    P18_ID,
    P18_OD,
    PLATE_FRONT_AL_X,
    PLATE_REAR_AL_X,
    ROD_DIA,
    ROD_HOLE_PRINT,
    S_IN_FRONT_X,
    S_MID_FLAT_DIA,
    SHAFT_DIA_STD,
    SHIFT_POSITIONS,
    WALL_FRONT_3DP_X,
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
from cad.parts_metal import PLATE_M4_HOLES_YZ, PLATE_Y_MAX, PLATE_Y_MIN, PLATE_Z_MAX, PLATE_Z_MIN


def _extrude_x_cyl(x0: float, x1: float, y: float, z: float, dia: float) -> cq.Workplane:
    return (
        cq.Workplane("YZ")
        .workplane(offset=x0)
        .center(y, z)
        .circle(dia / 2.0)
        .extrude(x1 - x0)
    )


def build_P1_gear_Z64_input() -> cq.Workplane:
    """P1: 输入轴一级 64T 大齿轮（带减重孔、Ø28×8.0 mm 轮毂与 2×M4 热熔顶丝孔）。"""
    local = make_spur_gear(
        z=Z1,
        width=B1,
        bore_dia=SHAFT_DIA_STD + 0.15,
        phase_deg=90.0,
        hub_dia=28.0,
        hub_length=8.0,
        lighten_holes=6,
        lighten_hole_dia=22.0,
        lighten_pcd=76.0,
    )
    # 旋转至全局 +X，轮毂位于 +X 侧 [16.0, 24.0]（完全避开 X=0 前铝板与 X>=25 的 P3）
    g = orient_gear_to_global_x(local, X1_CENTER, Y_IN, Z_SHAFT, B1)
    # 2×M4 热熔顶丝孔（Ø5.6 mm，90° 布置于轮毂中心 X=20.0）
    x_set = X1_CENTER + B1 / 2.0 + 4.0  # 20.0
    set_hole_z = (
        cq.Workplane("XY")
        .workplane(offset=Z_SHAFT)
        .center(x_set, Y_IN)
        .circle(HEAT_INSERT_M4_DIA / 2.0)
        .extrude(16.0)
    )
    set_hole_y = (
        cq.Workplane("XZ")
        .workplane(offset=-Y_IN)
        .center(x_set, Z_SHAFT)
        .circle(HEAT_INSERT_M4_DIA / 2.0)
        .extrude(-16.0)
    )
    return g.cut(set_hole_z).cut(set_hole_y)


def build_P2_gear_Z17_stage1() -> cq.Workplane:
    """P2: 中间轴一级 17T 从动小齿轮（精确对齿相位，Ø22×3.0 mm 轮毂 + Ø2.8 mm M3 顶丝孔，兼容 v1.0.0 已打印件）。"""
    phase = meshing_phase_deg(Z2, driver_phase_deg=90.0, z_driver=Z1)
    local = make_spur_gear(
        z=Z2,
        width=B1,
        bore_dia=SHAFT_DIA_STD + 0.15,
        phase_deg=phase,
        hub_dia=P2_HUB_DIA,
        hub_length=P2_HUB_LEN,
    )
    g = orient_gear_to_global_x(local, X1_CENTER, Y_MID, Z_SHAFT, B1)
    # 1×M3 顶丝底孔 Ø2.8 mm（位于轮毂中心 X=17.5，兼容 v1.0.0）
    set_hole = (
        cq.Workplane("XY")
        .workplane(offset=Z_SHAFT)
        .center(X1_CENTER + B1 / 2.0 + P2_HUB_LEN / 2.0, Y_MID)
        .circle(2.8 / 2.0)
        .extrude(14.0)
    )
    return g.cut(set_hole)


def build_P3_triple_sliding_cluster(shift_s: float = 0.0) -> cq.Workplane:
    """P3: 35T/46T/53T 一体三联滑移齿轮（前端37mm为Ø16.3纯圆孔，后端12mm为Ø16.3/14.3单D孔，含Ø36×16mm拨叉腰槽）。"""
    x_min = P3_CENTERS_S0[0] - B2 / 2.0 + shift_s   # 25.0 + s
    x_max = P3_CENTERS_S0[-1] + B2 / 2.0 + shift_s  # 74.0 + s
    flat_x0 = x_max - P3_FLAT_BORE_LEN              # 62.0 + s

    # 主连接套筒（外径 Ø36 mm，贯穿整个三联包络，形成 35T-46T 隔套与 46T-53T 拨叉腰槽）
    sleeve = _extrude_x_cyl(x_min, x_max, Y_MID, Z_SHAFT, P3_GROOVE_DIA)

    # 内孔分两段：前端 [x_min - 1.0, x_max - P3_FLAT_BORE_LEN] 切 Ø16.3 纯圆孔；
    # 后端 [x_max - P3_FLAT_BORE_LEN, x_max + 1.0] 切 Ø16.3 / 14.3 单 D 孔
    from cad.gears import make_single_d_wire

    bore_round = _extrude_x_cyl(x_min - 1.0, flat_x0, Y_MID, Z_SHAFT, P3_BORE_DIA)
    flat_len = P3_FLAT_BORE_LEN + 1.0
    bore_flat_local = make_single_d_wire(
        cq.Workplane("XY"), P3_BORE_DIA, P3_BORE_SINGLE_D_H
    ).extrude(flat_len)
    bore_flat = bore_flat_local.rotate((0, 0, 0), (0, 1, 0), 90.0).translate(
        (flat_x0, Y_MID, Z_SHAFT)
    )
    bore_combined = bore_round.union(bore_flat)

    cluster = sleeve
    for z_teeth, x_c0 in zip(P3_TEETH, P3_CENTERS_S0):
        g_local = make_spur_gear(
            z=z_teeth,
            width=B2,
            bore_dia=None,
            phase_deg=90.0,
        )
        g_global = orient_gear_to_global_x(g_local, x_c0 + shift_s, Y_MID, Z_SHAFT, B2)
        cluster = cluster.union(g_global)

    return cluster.cut(bore_combined)


def build_P4_output_gear_cluster() -> cq.Workplane:
    """P4: 35T/24T/17T 输出轴固定三联齿轮（对应 X=[30, 56, 95]，含一体隔套）。"""
    x_min = P4_CENTERS[0] - B2 / 2.0   # 25.0
    x_max = P4_CENTERS[-1] + B2 / 2.0  # 100.0

    # 中心连接套筒 Ø26 mm（小于 17T 齿根圆 Ø29 mm，不割齿）
    sleeve = _extrude_x_cyl(x_min, x_max, Y_OUT, Z_SHAFT, 26.0)
    cluster = sleeve

    for z_p4, z_p3, x_c in zip(P4_TEETH, P3_TEETH, P4_CENTERS):
        phase = meshing_phase_deg(z_p4, driver_phase_deg=90.0, z_driver=z_p3)
        g_local = make_spur_gear(
            z=z_p4,
            width=B2,
            bore_dia=None,
            phase_deg=phase,
        )
        g_global = orient_gear_to_global_x(g_local, x_c, Y_OUT, Z_SHAFT, B2)
        cluster = cluster.union(g_global)

    bore = _extrude_x_cyl(x_min - 1.0, x_max + 1.0, Y_OUT, Z_SHAFT, SHAFT_DIA_STD + 0.15)
    cluster = cluster.cut(bore)
    # 在 Ø26 mm 套筒的 X=43.0 与 X=75.5 处各开 1×Ø5.6 mm M4 热熔顶丝孔
    for sx in (43.0, 75.5):
        set_hole = (
            cq.Workplane("XY")
            .workplane(offset=Z_SHAFT)
            .center(sx, Y_OUT)
            .circle(HEAT_INSERT_M4_DIA / 2.0)
            .extrude(15.0)
        )
        cluster = cluster.cut(set_hole)
    return cluster


def build_P5A_housing_u_body() -> cq.Workplane:
    """
    P5A: 卧式主变速箱 U 形主体 (X ∈ [-4.0, 124.0], Y ∈ [-162.0, 123.0], Z ∈ [0.0, 158.0])。
    - 底板 (8 mm) + 左右加厚侧壁 (10 mm)
    - 顶部前后亚克力支撑横梁与 Z ∈ [155, 158] 亚克力让位台阶
    - 左右侧壁内侧基准板挡筋 (固定 M4A/M4B)
    - 底部 4 角 Ø5.5 mm 安装孔
    - 前后端面各 6 × M4 热熔孔 (Ø5.6 × 8.0 mm)
    """
    ax0, ax1 = P5A_X          # (-4.0, 124.0)
    hy0, hy1 = HOUSING_Y      # (-162.0, 123.0)
    hz0, hz1 = HOUSING_Z      # (0.0, 158.0)
    xc_a = 0.5 * (ax0 + ax1)
    yc = 0.5 * (hy0 + hy1)
    lx_a = ax1 - ax0          # 128.0
    ly = hy1 - hy0            # 285.0

    # 1. 底板 Z ∈ [0, 8]
    base = (
        cq.Workplane("XY")
        .workplane(offset=hz0)
        .center(xc_a, yc)
        .rect(lx_a, ly)
        .extrude(BASE_THICKNESS)
    )

    # 2. 左右 10 mm 侧壁 Z ∈ [0, 158]
    left_wall = (
        cq.Workplane("XY")
        .workplane(offset=hz0)
        .center(xc_a, hy0 + HOUSING_SIDE_WALL_T / 2.0)
        .rect(lx_a, HOUSING_SIDE_WALL_T)
        .extrude(hz1 - hz0)
    )
    right_wall = (
        cq.Workplane("XY")
        .workplane(offset=hz0)
        .center(xc_a, hy1 - HOUSING_SIDE_WALL_T / 2.0)
        .rect(lx_a, HOUSING_SIDE_WALL_T)
        .extrude(hz1 - hz0)
    )
    u_body = base.union(left_wall).union(right_wall)

    # 3. 顶部前后亚克力外缘压边 (Z ∈ [152.2, 158.0], X ∈ [-4.0, 0.2] 与 [119.8, 124.0])
    #    及仅四角独立亚克力支撑耳 (Z ∈ [149.5, 155.0], X ∈ [0.2, 12.0] 与 [108.0, 119.8],
    #    Y ∈ [-152.0, -90.0] 与 [+50.0, +113.0]，中间 Y ∈ [-90.0, +50.0] 完全留空避让旧 P7 螺母)
    outer_beam_w = 4.2
    outer_z0 = 152.2
    front_beam = (
        cq.Workplane("XY")
        .workplane(offset=outer_z0)
        .center(ax0 + outer_beam_w / 2.0, 0.5 * (PLATE_Y_MIN + PLATE_Y_MAX))
        .rect(outer_beam_w, PLATE_Y_MAX - PLATE_Y_MIN)
        .extrude(hz1 - outer_z0)
    )
    rear_beam = (
        cq.Workplane("XY")
        .workplane(offset=outer_z0)
        .center(ax1 - outer_beam_w / 2.0, 0.5 * (PLATE_Y_MIN + PLATE_Y_MAX))
        .rect(outer_beam_w, PLATE_Y_MAX - PLATE_Y_MIN)
        .extrude(hz1 - outer_z0)
    )
    u_body = u_body.union(front_beam).union(rear_beam)

    ledge_z0 = 149.5
    ledge_h = 5.5  # Z ∈ [149.5, 155.0]
    for lx0, lx1 in ((0.2, 12.0), (108.0, 119.8)):
        for ly0, ly1 in ((-152.0, -90.0), (50.0, 113.0)):
            corner_ear = (
                cq.Workplane("XY")
                .workplane(offset=ledge_z0)
                .center(0.5 * (lx0 + lx1), 0.5 * (ly0 + ly1))
                .rect(lx1 - lx0, ly1 - ly0)
                .extrude(ledge_h)
            )
            u_body = u_body.union(corner_ear)

    # 切出顶部亚克力观察窗让位台阶 (Z ∈ [155, 158], 240 × 124 mm + 0.4 mm 间隙)
    hx_center = 0.5 * (HOUSING_X[0] + HOUSING_X[1])
    win_cut = (
        cq.Workplane("XY")
        .workplane(offset=hz1 - ACRYLIC_WINDOW_T)
        .center(hx_center, yc)
        .rect(ACRYLIC_WINDOW_W + 0.4, ACRYLIC_WINDOW_L + 0.4)
        .extrude(ACRYLIC_WINDOW_T + 1.0)
    )
    u_body = u_body.cut(win_cut)

    # 亚克力四角 4×Ø4.2 mm (深 5.2 mm) M3 热熔螺母孔 (X ∈ {6.0, 114.0}, Y ∈ {-131.5, +92.5})
    for ax_hole in (6.0, 114.0):
        for ay_hole in (-131.5, 92.5):
            u_body = u_body.cut(
                cq.Workplane("XY")
                .workplane(offset=155.0 - 5.2)
                .center(ax_hole, ay_hole)
                .circle(HEAT_INSERT_M3_DIA / 2.0)
                .extrude(5.7)
            )

    # 4. 左右侧壁内侧基准板挡筋（X ∈ [0, 3] 与 [117, 120]，伸入内腔 3 mm）
    rib_t = 3.0
    rib_w = 3.0
    for rx_c in (PLATE_FRONT_AL_X[1] + rib_w / 2.0, PLATE_REAR_AL_X[0] - rib_w / 2.0):
        for ry_c in (PLATE_Y_MIN + rib_t / 2.0, PLATE_Y_MAX - rib_t / 2.0):
            rib = (
                cq.Workplane("XY")
                .workplane(offset=BASE_THICKNESS)
                .center(rx_c, ry_c)
                .rect(rib_w, rib_t)
                .extrude(PLATE_Z_MAX - BASE_THICKNESS)
            )
            u_body = u_body.union(rib)

    # 5. 底座 4 角 Ø5.5 mm 固定安装孔（位于内腔底板露空区）
    for fx in (8.0, L_INNER - 8.0):
        for fy in (PLATE_Y_MIN + 8.0, PLATE_Y_MAX - 8.0):
            f_hole = (
                cq.Workplane("XY")
                .workplane(offset=-0.5)
                .center(fx, fy)
                .circle(5.5 / 2.0)
                .extrude(BASE_THICKNESS + 1.0)
            )
            u_body = u_body.cut(f_hole)

    # 6. 前后端面各 6 × M4 热熔孔 (Ø5.6 mm, 深 14.0 mm)
    for hy, hz in P5_JOINT_HOLES_YZ:
        u_body = u_body.cut(
            _extrude_x_cyl(ax0 - 0.5, ax0 + 14.0, hy, hz, HEAT_INSERT_M4_DIA)
        )
        u_body = u_body.cut(
            _extrude_x_cyl(ax1 - 14.0, ax1 + 0.5, hy, hz, HEAT_INSERT_M4_DIA)
        )

    return u_body


def build_P5B_housing_front_wall() -> cq.Workplane:
    """
    P5B: 主箱体前壁板 (X ∈ [-12.0, -4.0], Y ∈ [-162.0, 123.0], Z ∈ [0.0, 158.0])。
    - 3 × Ø26.15 mm 前轴承半窝 (X ∈ [-8, -4])
    - 输入轴穿出孔 + Ø22 mm 前端防尘挡边
    - 8 × M4 基准板热熔孔 (Ø5.6 mm)
    - 6 × Ø4.4 mm 联接过孔 + 外侧 Ø8.0 × 3.0 mm 沉头让位孔
    """
    x0, x1 = WALL_FRONT_3DP_X  # (-12.0, -4.0)
    hy0, hy1 = HOUSING_Y
    hz0, hz1 = HOUSING_Z
    yc = 0.5 * (hy0 + hy1)
    zc = 0.5 * (hz0 + hz1)

    wall = (
        cq.Workplane("YZ")
        .workplane(offset=x0)
        .center(yc, zc)
        .rect(hy1 - hy0, hz1 - hz0)
        .extrude(x1 - x0)
    )

    # 3 × 前轴承半窝 [-8, -4]
    for y_ax in (Y_IN, Y_MID, Y_OUT):
        wall = wall.cut(
            _extrude_x_cyl(BEARING_FRONT_X[0], x1 + 0.5, y_ax, Z_SHAFT, BEARING_BORE_3DP)
        )

    # 前端 Ø22 防尘挡边凸台 + 输入轴穿出孔
    wall = wall.union(_extrude_x_cyl(x0 - 3.0, x0, Y_IN, Z_SHAFT, FRONT_FLANGE_OD))
    wall = wall.cut(_extrude_x_cyl(x0 - 3.5, x1 + 0.5, Y_IN, Z_SHAFT, SHAFT_DIA_STD + 2.0))

    # 8 × M4 基准板热熔孔
    for hy, hz in PLATE_M4_HOLES_YZ:
        wall = wall.cut(_extrude_x_cyl(x0 - 0.5, x1 + 0.5, hy, hz, HEAT_INSERT_M4_DIA))

    # 6 × Ø4.4 mm 过孔 + 外侧 Ø8.0 × 3.0 mm 沉头让位孔
    for hy, hz in P5_JOINT_HOLES_YZ:
        wall = wall.cut(_extrude_x_cyl(x0 - 0.5, x1 + 0.5, hy, hz, P5_JOINT_THROUGH_DIA))
        wall = wall.cut(_extrude_x_cyl(x0 - 0.5, x0 + P5_JOINT_CBORE_DEPTH, hy, hz, P5_JOINT_CBORE_DIA))

    return wall


def build_P5C_housing_rear_wall() -> cq.Workplane:
    """
    P5C: 主箱体后壁板 (X ∈ [124.0, 132.0], Y ∈ [-162.0, 123.0], Z ∈ [0.0, 158.0])。
    - 3 × Ø26.15 mm 后轴承半窝 (X ∈ [124, 128])
    - 输出轴穿出孔 (Ø12.0 mm)
    - 8 × M4 基准板/P6A定子法兰热熔孔 (Ø5.6 mm)
    - 6 × Ø4.4 mm 联接过孔 + 外侧 Ø8.0 × 3.0 mm 沉头让位孔
    - 面向 +X 的 4 × M4 电控盒 (P6B) 热熔孔 (Ø5.6 × 8.0 mm)
    """
    x0, x1 = WALL_REAR_3DP_X  # (124.0, 132.0)
    hy0, hy1 = HOUSING_Y
    hz0, hz1 = HOUSING_Z
    yc = 0.5 * (hy0 + hy1)
    zc = 0.5 * (hz0 + hz1)

    wall = (
        cq.Workplane("YZ")
        .workplane(offset=x0)
        .center(yc, zc)
        .rect(hy1 - hy0, hz1 - hz0)
        .extrude(x1 - x0)
    )

    # 3 × 后轴承半窝 [124, 128]
    for y_ax in (Y_IN, Y_MID, Y_OUT):
        wall = wall.cut(
            _extrude_x_cyl(x0 - 0.5, BEARING_REAR_X[1], y_ax, Z_SHAFT, BEARING_BORE_3DP)
        )

    # 输出轴穿出孔 [127.5, 132.5]
    wall = wall.cut(_extrude_x_cyl(BEARING_REAR_X[1] - 0.5, x1 + 0.5, Y_OUT, Z_SHAFT, SHAFT_DIA_STD + 2.0))

    # 8 × M4 基准板/P6A 法兰热熔孔
    for hy, hz in PLATE_M4_HOLES_YZ:
        wall = wall.cut(_extrude_x_cyl(x0 - 0.5, x1 + 0.5, hy, hz, HEAT_INSERT_M4_DIA))

    # 6 × Ø4.4 mm 过孔 + 外侧 Ø8.0 × 3.0 mm 沉头让位孔
    for hy, hz in P5_JOINT_HOLES_YZ:
        wall = wall.cut(_extrude_x_cyl(x0 - 0.5, x1 + 0.5, hy, hz, P5_JOINT_THROUGH_DIA))
        wall = wall.cut(_extrude_x_cyl(x1 - P5_JOINT_CBORE_DEPTH, x1 + 0.5, hy, hz, P5_JOINT_CBORE_DIA))

    # 面向 +X 的 4 × M4 电控盒热熔孔 (Ø5.6 mm, 深 7.6 mm，避免与 X=124 背面共面)
    for hy, hz in P6B_MOUNT_HOLES_YZ:
        wall = wall.cut(_extrude_x_cyl(x1 - 7.6, x1 + 0.5, hy, hz, HEAT_INSERT_M4_DIA))

    return wall


def build_P6A_stator_ring() -> cq.Workplane:
    """
    P6A: 独立 12 极 9 槽三相永磁发电机定子外环 + 底部支撑脚 + 前连接法兰。
    - 前连接法兰 X ∈ [132, 138], Y ∈ [-4, 113], Z ∈ [0, 152]，开 4 × Ø4.5 mm 过孔对齐 P5C/M4B
    - 定子外环中心 (Y_OUT, Z_SHAFT)，X ∈ [138, 178]，R_in=57.5, R_out=70.0
    - 9 个径向 Ø10.2 mm 铁芯插槽 + Ø24.0 线轴挡盘让位沉槽 + 9 × M3 锁紧孔
    """
    x_flange0 = P6A_X[0]        # 132.0
    st_x0, st_x1 = P6_STATOR_X  # (138.0, 178.0)
    fl_y0, fl_y1 = P6A_Y        # (-4.0, 113.0)
    fl_z0, fl_z1 = P6A_Z        # (0.0, 152.0)

    # 1. 前连接法兰（X ∈ [132, 138]）
    flange = (
        cq.Workplane("YZ")
        .workplane(offset=x_flange0)
        .center(0.5 * (fl_y0 + fl_y1), 0.5 * (fl_z0 + fl_z1))
        .rect(fl_y1 - fl_y0, fl_z1 - fl_z0)
        .extrude(st_x0 - x_flange0)
    )
    for hy, hz in P6A_FLANGE_HOLES_YZ:
        flange = flange.cut(_extrude_x_cyl(x_flange0 - 0.5, st_x0 + 0.5, hy, hz, 4.5))

    # 2. 定子外环（X ∈ [138, 178]，R_out=70.0）
    stator_ring = _extrude_x_cyl(st_x0, st_x1, Y_OUT, Z_SHAFT, P6_STATOR_R_OUT * 2.0)

    # 3. 定子底部平底支撑脚（Z ∈ [0, 35]，X ∈ [138, 178]，Y ∈ [30, 110]）
    stator_foot = (
        cq.Workplane("XY")
        .workplane(offset=0.0)
        .center(0.5 * (st_x0 + st_x1), Y_OUT)
        .rect(st_x1 - st_x0, 80.0)
        .extrude(35.0)
    )

    p6a = flange.union(stator_ring).union(stator_foot)

    # 4. 统一挖出定子内孔 Ø115.0 mm (R = 57.5)，贯穿 X ∈ [131.5, 178.5]
    p6a = p6a.cut(_extrude_x_cyl(x_flange0 - 0.5, st_x1 + 0.5, Y_OUT, Z_SHAFT, P6_STATOR_R_IN * 2.0))

    # 5. 周向 9 个径向 Ø10.2 mm 铁芯插槽、Ø24.0 让位沉槽及外端 M3 锁紧孔
    r_sock_in = P6_CORE_SOCKET_R[0] - 2.5
    r_sock_out = P6_CORE_SOCKET_R[1]
    for i in range(9):
        ang_deg = i * 40.0
        bobbin_relief = (
            cq.Workplane("XZ")
            .workplane(offset=-r_sock_in)
            .center(0.0, 0.0)
            .circle((BOBBIN_FLANGE_OD + 1.0) / 2.0)
            .extrude(-(58.5 - r_sock_in))
            .rotate((0, 0, 0), (1, 0, 0), ang_deg)
            .translate((X_GEN, Y_OUT, Z_SHAFT))
        )
        socket = (
            cq.Workplane("XZ")
            .workplane(offset=-r_sock_in)
            .center(0.0, 0.0)
            .circle(P6_CORE_SOCKET_DIA / 2.0)
            .extrude(-(r_sock_out - r_sock_in))
            .rotate((0, 0, 0), (1, 0, 0), ang_deg)
            .translate((X_GEN, Y_OUT, Z_SHAFT))
        )
        m3_lock = (
            cq.Workplane("XZ")
            .workplane(offset=-r_sock_out)
            .center(0.0, 0.0)
            .circle(HEAT_INSERT_M3_DIA / 2.0)
            .extrude(-(P6_STATOR_R_OUT - r_sock_out + 1.0))
            .rotate((0, 0, 0), (1, 0, 0), ang_deg)
            .translate((X_GEN, Y_OUT, Z_SHAFT))
        )
        p6a = p6a.cut(bobbin_relief).cut(socket).cut(m3_lock)

    return p6a


def build_P6B_electronics_console() -> cq.Workplane:
    """
    P6B: 独立左侧电控数显盒 (X ∈ [132.0, 184.0], Y ∈ [-70.0, -6.0], Z ∈ [0.0, 72.0])。
    - 距 P6A (-4.0) 留 2.0 mm 净空
    - 前壁 (X ∈ [132, 138]) 开 4 × Ø4.4 mm M4 过孔对齐 P5C 后壁
    - -Y 侧壁开 45.5 × 26.5 mm 表头槽 + 内壁 DC-DC 卡槽 + 底板 4 × M3 洞洞板热熔孔
    - +Y 进线孔 (Ø10 mm) + +X 出线孔 (Ø8 mm)
    """
    con_x0, con_x1 = P6B_X      # (132.0, 184.0)
    con_y0, con_y1 = P6B_Y      # (-70.0, -6.0)
    con_z0, con_z1 = P6B_Z      # (0.0, 72.0)
    con_h = con_z1 - con_z0

    # 1. 外壳方盒
    console = (
        cq.Workplane("XY")
        .workplane(offset=con_z0)
        .center(0.5 * (con_x0 + con_x1), 0.5 * (con_y0 + con_y1))
        .rect(con_x1 - con_x0, con_y1 - con_y0)
        .extrude(con_h)
    )

    # 2. 挖空内腔（前壁厚 6 mm: X∈[132,138]，其余侧壁厚 4 mm，底板厚 6 mm）
    cav_x0 = con_x0 + 6.0
    cav_x1 = con_x1 - 4.0
    cav_y0 = con_y0 + 4.0
    cav_y1 = con_y1 - 4.0
    cav = (
        cq.Workplane("XY")
        .workplane(offset=6.0)
        .center(0.5 * (cav_x0 + cav_x1), 0.5 * (cav_y0 + cav_y1))
        .rect(cav_x1 - cav_x0, cav_y1 - cav_y0)
        .extrude(con_h)
    )
    console = console.cut(cav)

    # 3. 前壁 4 × Ø4.4 mm M4 过孔
    for hy, hz in P6B_MOUNT_HOLES_YZ:
        console = console.cut(_extrude_x_cyl(con_x0 - 0.5, cav_x0 + 0.5, hy, hz, P5_JOINT_THROUGH_DIA))

    # 4. DC-DC 模块两侧卡槽（内壁凹槽，宽 2.5 mm，X ∈ [142, 174]）
    for sy in (con_y0 + 3.0, con_y1 - 3.0):
        slot = (
            cq.Workplane("XY")
            .workplane(offset=16.0)
            .center(0.5 * (con_x0 + con_x1), sy)
            .rect(32.0, 2.5)
            .extrude(con_h - 14.0)
        )
        console = console.cut(slot)

    # 5. 0.28 寸双显电压电流表槽（45.5 × 26.5 mm，位于 -Y 外壁）
    meter_cut = (
        cq.Workplane("XZ")
        .workplane(offset=con_y0 - 1.0)
        .center(0.5 * (con_x0 + con_x1), 44.0)
        .rect(45.5, 26.5)
        .extrude(8.0)
    )
    console = console.cut(meter_cut)

    # 6. 洞洞板底板 4 × M3 热熔螺母孔
    for mx in (144.0, 172.0):
        for my in (-54.0, -22.0):
            console = console.cut(
                cq.Workplane("XY")
                .workplane(offset=2.0)
                .center(mx, my)
                .circle(HEAT_INSERT_M3_DIA / 2.0)
                .extrude(5.0)
            )

    # 7. +Y 进线孔 (Ø10 mm) 与 +X 出线孔 (Ø8 mm)
    wire_in = (
        cq.Workplane("XZ")
        .workplane(offset=con_y1 + 1.0)
        .center(X_GEN, 22.0)
        .circle(5.0)
        .extrude(-8.0)
    )
    wire_out = _extrude_x_cyl(con_x1 - 5.0, con_x1 + 1.0, 0.5 * (con_y0 + con_y1), 22.0, 8.0)
    console = console.cut(wire_in).cut(wire_out)

    return console


def build_P7_shift_gate_top_rail() -> cq.Workplane:
    """P7: 顶部浮雕 1-2-3-N 换挡导槽压条（v1.0.0 原版：Z ∈ [158, 165]，X ∈ [36, 112]，宽 36 mm，4×Ø3.4 过孔）。"""
    x0, x1 = P7_X
    z_bot = HOUSING_Z[1]  # 158.0
    rail_h = P7_HEIGHT

    rail = (
        cq.Workplane("XY")
        .workplane(offset=z_bot)
        .center(0.5 * (x0 + x1), Y_ROD)
        .rect(x1 - x0, P7_WIDTH)
        .extrude(rail_h)
    )

    # 换挡杆主滑槽（贯穿 Z，沿 X 从 52 到 99，宽 7.0 mm）
    slot_x_min = 56.0 + SHIFT_POSITIONS["1"] - 3.5
    slot_x_max = 56.0 + SHIFT_POSITIONS["N"] + 3.5
    main_slot = (
        cq.Workplane("XY")
        .workplane(offset=z_bot - 0.5)
        .center(0.5 * (slot_x_min + slot_x_max), Y_ROD)
        .rect(slot_x_max - slot_x_min, 7.0)
        .extrude(rail_h + 1.0)
    )
    rail = rail.cut(main_slot)

    # 4 个挡位侧向定位卡槽（1, 2, 3, N）
    for s_val in SHIFT_POSITIONS.values():
        gx = 56.0 + s_val
        notch = (
            cq.Workplane("XY")
            .workplane(offset=z_bot - 0.5)
            .center(gx, Y_ROD + 4.5)
            .rect(7.0, 6.0)
            .extrude(rail_h + 1.0)
        )
        rail = rail.cut(notch)

    # 4 角 M3 固定过孔 Ø3.4 mm (X ∈ {41.0, 107.0}, Y ∈ {-13.0, +13.0})
    for hx in P7_HOLE_XS:
        for hy in P7_HOLE_YS:
            rail = rail.cut(
                cq.Workplane("XY")
                .workplane(offset=z_bot - 0.5)
                .center(hx, hy)
                .circle(P7_HOLE_DIA / 2.0)
                .extrude(rail_h + 1.0)
            )

    return rail


def build_P8_shift_slider_and_lever(shift_s: float = 0.0) -> cq.Workplane:
    """P8: Ø6 导杆滑块 (X∈[xc-10.0, xc+7.5]) + 下垂耳片(2×M3水平同轴) + Ø5 钢珠盲孔(Y∈[4,13]) + 球头拨杆。"""
    xc = 56.0 + shift_s
    # 滑块主体（X ∈ [xc-10.0, xc+7.5]，即宽 17.5 mm，中心 xc-1.25；N 挡最大 X=102.5 < 104.0，避让旧 P7 后侧 M3 螺母）
    slider = (
        cq.Workplane("XY")
        .workplane(offset=139.0)
        .center(xc - 1.25, Y_ROD)
        .rect(17.5, 26.0)
        .extrude(15.0)
    )

    # -X 侧下垂耳片（X ∈ [xc-9.8, xc-2.2], Y ∈ [-13.0, +13.0], Z ∈ [132.0, 139.0]）
    droop_lug = (
        cq.Workplane("XY")
        .workplane(offset=132.0)
        .center(xc - 6.0, Y_ROD)
        .rect(7.6, 26.0)
        .extrude(7.0)
    )
    slider = slider.union(droop_lug)

    # Ø6.2 mm 导杆滑移孔
    slider = slider.cut(_extrude_x_cyl(xc - 11.0, xc + 8.5, Y_ROD, Z_ROD, ROD_DIA + 0.2))

    # 沿 X 方向开 2×Ø4.2 mm（深 6.5 mm）水平 M3 热熔孔于 (Y = ±8.0, Z = 135.5)，与 P11/M3 100% 同轴
    for hy in (-8.0, 8.0):
        slider = slider.cut(
            _extrude_x_cyl(xc - 8.7, xc - 1.7, hy, 135.5, HEAT_INSERT_M3_DIA)
        )

    # Ø5 钢珠弹簧盲孔：从 +Y 外壁 (Y=+13.0) 向 -Y 挖 9.0 mm 至 Y=+4.0（距 Ø6.2 导杆孔留 0.9 mm 实壁）
    ball_pocket = (
        cq.Workplane("XZ")
        .workplane(offset=-(Y_ROD + 13.0))
        .center(xc, Z_ROD)
        .circle(5.4 / 2.0)
        .extrude(9.0)
    )
    slider = slider.cut(ball_pocket)

    # 拨杆颈部（Ø6 mm 从 Z=154 伸至 Z=182）+ 球头手柄（用带上下平顶的旋转体避免球极点退化导致 STL 非水密）
    lever = (
        cq.Workplane("XY")
        .workplane(offset=153.0)
        .center(xc, Y_ROD)
        .circle(3.0)
        .extrude(26.0)
    )
    knob = (
        cq.Workplane("XY")
        .workplane(offset=177.0)
        .center(xc, Y_ROD)
        .circle(10.0)
        .extrude(18.0)
        .edges()
        .fillet(4.0)
    )
    return slider.union(lever).union(knob)


def build_P9_crank_arm() -> cq.Workplane:
    """P9A: 加长人体工学手摇曲柄臂（有效回转半径 110 mm，主轴端 Ø32 开口抱紧夹头 + M4 顶丝）。"""
    x0 = S_IN_FRONT_X          # -38.0
    thickness = 12.0
    arm_len = 110.0

    # 沿 +Z 方向伸展 110 mm，大头 Ø32 mm 在 (Y_IN, Z_SHAFT)，小头在 (Y_IN, Z_SHAFT + 110)
    hub1 = _extrude_x_cyl(x0, x0 + thickness, Y_IN, Z_SHAFT, 32.0)
    hub2 = _extrude_x_cyl(x0, x0 + thickness, Y_IN, Z_SHAFT + arm_len, 22.0)
    bar = (
        cq.Workplane("YZ")
        .workplane(offset=x0)
        .center(Y_IN, Z_SHAFT + arm_len / 2.0)
        .rect(18.0, arm_len)
        .extrude(thickness)
    )
    # 横向抱紧凸耳 (Y ∈ [-95, -67], Z ∈ [61, 71])
    clamp_lug = (
        cq.Workplane("YZ")
        .workplane(offset=x0)
        .center(Y_IN, 66.0)
        .rect(28.0, 10.0)
        .extrude(thickness)
    )
    arm = hub1.union(bar).union(hub2).union(clamp_lug)
    # 轴孔 Ø10.1 mm 与手柄螺栓孔 Ø8.4 mm
    arm = arm.cut(_extrude_x_cyl(x0 - 1.0, x0 + thickness + 1.0, Y_IN, Z_SHAFT, SHAFT_DIA_STD + 0.1))
    arm = arm.cut(_extrude_x_cyl(x0 - 1.0, x0 + thickness + 1.0, Y_IN, Z_SHAFT + arm_len, 8.4))
    # 向 -Z 切 2.0 mm 开口抱紧缝 (Y ∈ [Y_IN-1, Y_IN+1], Z ∈ [60.0, Z_SHAFT])
    slit = (
        cq.Workplane("YZ")
        .workplane(offset=x0 - 1.0)
        .center(Y_IN, 0.5 * (60.0 + Z_SHAFT))
        .rect(2.0, Z_SHAFT - 60.0)
        .extrude(thickness + 2.0)
    )
    arm = arm.cut(slit)
    # 抱紧凸耳横向紧固孔 (X = -32.0, Z = 66.0)：-Y 侧 Ø4.4 mm 过孔，+Y 侧 Ø5.6 mm M4 热熔孔
    x_mid = x0 + thickness / 2.0
    clamp_through = (
        cq.Workplane("XZ")
        .workplane(offset=-(Y_IN - 15.0))
        .center(x_mid, 66.0)
        .circle(P5_JOINT_THROUGH_DIA / 2.0)
        .extrude(-15.0)
    )
    clamp_insert = (
        cq.Workplane("XZ")
        .workplane(offset=-Y_IN)
        .center(x_mid, 66.0)
        .circle(HEAT_INSERT_M4_DIA / 2.0)
        .extrude(-15.0)
    )
    # 径向 Ø5.6 mm M4 顶丝热熔孔 (沿 +Y，X = -32.0, Z = Z_SHAFT)
    radial_set = (
        cq.Workplane("XZ")
        .workplane(offset=-Y_IN)
        .center(x_mid, Z_SHAFT)
        .circle(HEAT_INSERT_M4_DIA / 2.0)
        .extrude(-17.0)
    )
    return arm.cut(clamp_through).cut(clamp_insert).cut(radial_set)


def build_P9_crank_handle() -> cq.Workplane:
    """P9B: 分体式人体工学自由旋转手柄（Ø24 × 90 mm，X ∈ [-128.0, -38.0]）。"""
    x_end = S_IN_FRONT_X       # -38.0
    h_len = P9_HANDLE_LEN      # 90.0
    z_handle = Z_SHAFT + 110.0
    handle = _extrude_x_cyl(x_end - h_len, x_end, Y_IN, z_handle, 24.0)
    handle = handle.faces("<X or >X").edges().chamfer(2.0)
    # 中心 M8 螺栓通孔 Ø8.6 mm
    handle = handle.cut(_extrude_x_cyl(x_end - h_len - 1.0, x_end + 1.0, Y_IN, z_handle, 8.6))
    return handle


def build_P10_tolerance_test_jig() -> cq.Workplane:
    """P10: 10 分钟快速打印公差校准卡（6000 轴承孔测试 + 8mm 双扁方测试 + 20mm 齿轮咬合小样）。"""
    card = (
        cq.Workplane("XY")
        .workplane(offset=0.0)
        .center(0.0, 0.0)
        .rect(125.0, 56.0)
        .extrude(8.0)
    )
    # 4× 6000 轴承测试孔 Ø25.9 / 26.0 / 26.1 / 26.2
    for idx, dia in enumerate([25.9, 26.0, 26.1, 26.2]):
        cx = -45.0 + idx * 30.0
        hole = (
            cq.Workplane("XY")
            .workplane(offset=-0.5)
            .center(cx, 12.0)
            .circle(dia / 2.0)
            .extrude(9.0)
        )
        card = card.cut(hole)

    # 3× M1/P3 单 D 滑移孔测试 14.2 / 14.3 / 14.4 (Ø16.3)
    from cad.gears import make_single_d_wire

    for idx, flat_h in enumerate([P3_BORE_SINGLE_D_H - 0.1, P3_BORE_SINGLE_D_H, P3_BORE_SINGLE_D_H + 0.1]):
        cx = -42.0 + idx * 22.0
        slot = make_single_d_wire(
            cq.Workplane("XY").workplane(offset=-0.5).center(cx, -14.0),
            P3_BORE_DIA,
            flat_h,
        ).extrude(9.0)
        card = card.cut(slot)

    # 2× 中心距 20 mm 10T 齿轮咬合测试小样（凸台轴销）
    for cx in (25.0, 45.0):
        pin = (
            cq.Workplane("XY")
            .workplane(offset=8.0)
            .center(cx, -14.0)
            .circle(4.9)
            .extrude(8.0)
        )
        card = card.union(pin)

    return card


def build_P11_shift_fork_printed(shift_s: float = 0.0) -> cq.Workplane:
    """
    P11: 3D 打印专用 U 形拨叉（与 M3 同外形，含打印公差补偿）。
    - 叉口内径 Ø38.4 mm（对 Ø36 腰槽单边留 1.2 mm 间隙防刮）。
    - 顶部 2×M3 安装过孔 Ø3.4 mm。
    """
    x_center = P3_GROOVE_CENTER_S0 + shift_s
    x0 = x_center - FORK_THICKNESS / 2.0
    r_in = FORK_INNER_DIA_PRINT / 2.0   # 19.2
    r_out = 26.0

    ring_outer = (
        cq.Workplane("YZ")
        .workplane(offset=x0)
        .center(Y_MID, Z_SHAFT)
        .circle(r_out)
        .extrude(FORK_THICKNESS)
    )
    bottom_cut = (
        cq.Workplane("YZ")
        .workplane(offset=x0 - 0.5)
        .center(Y_MID, Z_SHAFT - r_out / 2.0 - 2.0)
        .rect(2.0 * r_out + 4.0, r_out + 4.0)
        .extrude(FORK_THICKNESS + 1.0)
    )
    arms = (
        cq.Workplane("YZ")
        .workplane(offset=x0)
        .center(Y_MID, Z_SHAFT - 2.0)
        .rect(2.0 * r_out, 4.0)
        .extrude(FORK_THICKNESS)
    )
    u_base = ring_outer.cut(bottom_cut).union(arms)

    inner_bore = (
        cq.Workplane("YZ")
        .workplane(offset=x0 - 0.5)
        .center(Y_MID, Z_SHAFT)
        .circle(r_in)
        .extrude(FORK_THICKNESS + 1.0)
    )
    slot_cut = (
        cq.Workplane("YZ")
        .workplane(offset=x0 - 0.5)
        .center(Y_MID, Z_SHAFT - 10.0)
        .rect(2.0 * r_in, 20.0)
        .extrude(FORK_THICKNESS + 1.0)
    )
    u_fork = u_base.cut(inner_bore).cut(slot_cut)

    neck = (
        cq.Workplane("YZ")
        .workplane(offset=x0)
        .center(Y_MID, 117.0)
        .rect(16.0, 34.0)
        .extrude(FORK_THICKNESS)
    )
    top_flange = (
        cq.Workplane("YZ")
        .workplane(offset=x0)
        .center(Y_MID, 135.5)
        .rect(26.0, 7.0)
        .extrude(FORK_THICKNESS)
    )
    fork = u_fork.union(neck).union(top_flange)

    for hy in (-8.0, 8.0):
        hole = (
            cq.Workplane("YZ")
            .workplane(offset=x0 - 0.5)
            .center(hy, 135.5)
            .circle(FORK_M3_HOLE_PRINT / 2.0)
            .extrude(FORK_THICKNESS + 1.0)
        )
        fork = fork.cut(hole)

    return fork


def _build_bearing_plate_printed(x_span: tuple[float, float]) -> cq.Workplane:
    """构建 4 mm 厚 3D 打印专用前/后轴承端板（P12 / P13 共用参数化模板）。"""
    x0, x1 = x_span
    thickness = x1 - x0
    yc = 0.5 * (PLATE_Y_MIN + PLATE_Y_MAX)
    zc = 0.5 * (PLATE_Z_MIN + PLATE_Z_MAX)
    wy = PLATE_Y_MAX - PLATE_Y_MIN
    wz = PLATE_Z_MAX - PLATE_Z_MIN

    plate = (
        cq.Workplane("YZ")
        .workplane(offset=x0)
        .center(yc, zc)
        .rect(wy, wz)
        .extrude(thickness)
    )

    # 三个 6000-2RS 轴承孔（3D 打印补偿孔径 BEARING_OD_PRINT = Ø26.15 mm）
    for y_ax in (Y_IN, Y_MID, Y_OUT):
        bore = _extrude_x_cyl(x0 - 0.5, x1 + 0.5, y_ax, Z_SHAFT, BEARING_OD_PRINT)
        plate = plate.cut(bore)

    # Ø6 换挡导杆孔（Ø6.20 mm）
    rod_hole = _extrude_x_cyl(x0 - 0.5, x1 + 0.5, Y_ROD, Z_ROD, ROD_HOLE_PRINT)
    plate = plate.cut(rod_hole)

    # P17 定位条 Ø4.2 mm 定位销孔 (Y = 18.0, Z = 145.0)
    p17_hole = _extrude_x_cyl(x0 - 0.5, x1 + 0.5, P17_PIN_YZ[0], P17_PIN_YZ[1], P17_PIN_HOLE_DIA)
    plate = plate.cut(p17_hole)

    # M4 紧固过孔（Ø4.3 mm）
    for hy, hz in PLATE_M4_HOLES_YZ:
        mh = _extrude_x_cyl(x0 - 0.5, x1 + 0.5, hy, hz, M4_THROUGH_HOLE_PRINT)
        plate = plate.cut(mh)

    return plate


def build_P12_bearing_plate_front_printed() -> cq.Workplane:
    """P12: 3D 打印前轴承端板（与 M4A 同外形，含打印公差补偿）。"""
    return _build_bearing_plate_printed(PLATE_FRONT_AL_X)


def build_P13_bearing_plate_rear_printed() -> cq.Workplane:
    """P13: 3D 打印后轴承端板（与 M4B 同外形，含打印公差补偿）。"""
    return _build_bearing_plate_printed(PLATE_REAR_AL_X)


def build_P14_rotor_magnet_cage() -> cq.Workplane:
    """
    P14: 3D 打印 12 极转子磁铁保持架。
    - 内孔 Ø56.3 mm 套在 M2 外圆，轴向 X ∈ [146, 170]，外径 Ø67.6 mm (R = 33.8)
    - 12 个后端轴向贯通开口滑槽 (X ∈ [147.8, 170.5])
    - 后端面 X=170.0 的 3 条实体筋 (15°, 135°, 255°, R=30.8 mm) 开 3×Ø2.8 mm (深 8.0 mm) M3 螺钉底孔
    """
    x0, x1 = P14_X
    cage = _extrude_x_cyl(x0, x1, Y_OUT, Z_SHAFT, P14_OD).cut(
        _extrude_x_cyl(x0 - 0.5, x1 + 0.5, Y_OUT, Z_SHAFT, P14_BORE_ID)
    )

    slot_len, slot_w, slot_thick = P14_SLOT_SIZE
    sx0 = X_GEN - slot_len / 2.0  # 147.8
    sx_open_len = 170.5 - sx0     # 22.7 mm，向后端面贯通开口
    r_slot_in = 27.5
    r_slot_out = 28.0 + slot_thick  # 33.2 mm，保留 0.6 mm 外挡边

    for i in range(GEN_NUM_POLES):
        ang_deg = i * (360.0 / GEN_NUM_POLES)
        slot = (
            cq.Workplane("YZ")
            .workplane(offset=sx0)
            .center(0.5 * (r_slot_in + r_slot_out), 0.0)
            .rect(r_slot_out - r_slot_in, slot_w)
            .extrude(sx_open_len)
            .rotate((0, 0, 0), (1, 0, 0), ang_deg)
            .translate((0.0, Y_OUT, Z_SHAFT))
        )
        cage = cage.cut(slot)

    # 后端面 3×Ø2.8 mm (深 8.0 mm) M3 螺钉底孔
    for ang_deg in P14B_HOLE_ANGLES:
        pilot = (
            cq.Workplane("YZ")
            .workplane(offset=x1 - 8.0)
            .center(P14B_HOLE_R, 0.0)
            .circle(2.8 / 2.0)
            .extrude(8.5)
            .rotate((0, 0, 0), (1, 0, 0), ang_deg)
            .translate((0.0, Y_OUT, Z_SHAFT))
        )
        cage = cage.cut(pilot)

    return cage


def build_P14B_magnet_retainer_cap() -> cq.Workplane:
    """
    P14B: 3D 打印转子磁铁后端压盖圆环（X ∈ [170.2, 172.7]，厚 2.5 mm，外径 Ø67.6，内孔 Ø12.0）。
    - 对应 15°, 135°, 255° (R=30.8 mm) 开 3×Ø3.4 mm 过孔
    """
    x0, x1 = P14B_X
    cap = _extrude_x_cyl(x0, x1, Y_OUT, Z_SHAFT, P14_OD).cut(
        _extrude_x_cyl(x0 - 0.5, x1 + 0.5, Y_OUT, Z_SHAFT, P14B_ID)
    )
    for ang_deg in P14B_HOLE_ANGLES:
        hole = (
            cq.Workplane("YZ")
            .workplane(offset=x0 - 0.5)
            .center(P14B_HOLE_R, 0.0)
            .circle(3.4 / 2.0)
            .extrude((x1 - x0) + 1.0)
            .rotate((0, 0, 0), (1, 0, 0), ang_deg)
            .translate((0.0, Y_OUT, Z_SHAFT))
        )
        cap = cap.cut(hole)
    return cap


def build_P15_coil_bobbin(angle_deg: float | None = None) -> cq.Workplane:
    """
    P15: 3D 打印工字绕线骨架（需打印 9 个）。
    - 中心孔 Ø10.3 mm，径向长 20.0 mm (R ∈ [37.0, 57.0])
    - 筒体外径 Ø12.8 mm，两端挡盘外径 Ø23.0 mm、厚 1.5 mm
    - angle_deg=None 时返回局部直立骨架（底面贴 Z=0，供 STL 导出）；
      传入角度时旋转/定位到对应定子槽位（供总装与干涉校验）。
    """
    flange_bot = cq.Workplane("XY").workplane(offset=0.0).circle(BOBBIN_FLANGE_OD / 2.0).extrude(BOBBIN_FLANGE_T)
    barrel = (
        cq.Workplane("XY")
        .workplane(offset=BOBBIN_FLANGE_T)
        .circle(BOBBIN_BARREL_OD / 2.0)
        .extrude(BOBBIN_LEN - 2.0 * BOBBIN_FLANGE_T)
    )
    flange_top = (
        cq.Workplane("XY")
        .workplane(offset=BOBBIN_LEN - BOBBIN_FLANGE_T)
        .circle(BOBBIN_FLANGE_OD / 2.0)
        .extrude(BOBBIN_FLANGE_T)
    )
    bore = cq.Workplane("XY").workplane(offset=-0.5).circle(BOBBIN_BORE_ID / 2.0).extrude(BOBBIN_LEN + 1.0)
    bobbin = flange_bot.union(barrel).union(flange_top).cut(bore)

    if angle_deg is None:
        return bobbin

    # 旋转至径向 +Y (从 R=BOBBIN_R_SPAN[0] 至 R=BOBBIN_R_SPAN[1])，再绕 X 轴转 angle_deg 并平移到定子中心
    return (
        bobbin.rotate((0, 0, 0), (1, 0, 0), -90.0)
        .translate((0.0, BOBBIN_R_SPAN[0], 0.0))
        .rotate((0, 0, 0), (1, 0, 0), angle_deg)
        .translate((X_GEN, Y_OUT, Z_SHAFT))
    )


def build_P16_winding_jig() -> cq.Workplane:
    """P16: 手电钻绕线工装（Ø8 mm 夹柄 + Ø20×4 mm 限位挡盘 + Ø10.0 mm 芯轴 + 快拆插销孔）。"""
    shank = cq.Workplane("XY").workplane(offset=0.0).circle(P16_CHUCK_DIA / 2.0).extrude(30.0)
    flange = cq.Workplane("XY").workplane(offset=30.0).circle(20.0 / 2.0).extrude(4.0)
    mandrel = cq.Workplane("XY").workplane(offset=34.0).circle(P16_MANDREL_DIA / 2.0).extrude(26.0)
    jig = shank.union(flange).union(mandrel)

    # 芯轴末端 Ø3.2 mm 快拆挡片插销孔（Z = 56.5）
    pin_hole = (
        cq.Workplane("XZ")
        .workplane(offset=-10.0)
        .center(0.0, 56.5)
        .circle(3.2 / 2.0)
        .extrude(20.0)
    )
    return jig.cut(pin_hole)


def build_P17_detent_bar() -> cq.Workplane:
    """
    P17: 4 挡钢珠定位条（X ∈ [0.2, 119.8], Y ∈ [14.0, 22.0], Z ∈ [141.0, 149.0]）。
    - 两端伸出 Ø4.0×3.5 mm 定位销插入 P12/P13 (及 M4A/M4B) 对应的 Ø4.2 mm 定位孔 (Y=18.0, Z=145.0)
    - -Y 面 (Y=14.0) 于 X ∈ {56.0, 69.0, 82.0, 95.0}, Z=145.0 处切出 4 个 Ø4.6 mm 深 2.0 mm 定位凹坑
    """
    x0, x1 = P17_X
    y0, y1 = P17_Y
    z0, z1 = P17_Z
    bar = (
        cq.Workplane("XY")
        .workplane(offset=z0)
        .center(0.5 * (x0 + x1), 0.5 * (y0 + y1))
        .rect(x1 - x0, y1 - y0)
        .extrude(z1 - z0)
    )
    pin_y, pin_z = P17_PIN_YZ
    left_pin = _extrude_x_cyl(x0 - P17_PIN_LEN, x0 + 0.5, pin_y, pin_z, P17_PIN_DIA)
    right_pin = _extrude_x_cyl(x1 - 0.5, x1 + P17_PIN_LEN, pin_y, pin_z, P17_PIN_DIA)
    bar = bar.union(left_pin).union(right_pin)

    for dx in P17_DETENT_XS:
        dimple = (
            cq.Workplane("XZ")
            .workplane(offset=-(y0 - 0.5))
            .center(dx, pin_z)
            .circle(P17_DETENT_DIA / 2.0)
            .extrude(-(P17_DETENT_DEPTH + 0.5))
        )
        bar = bar.cut(dimple)

    return bar


def build_P18_M1_rear_bushing() -> cq.Workplane:
    """P18: M1 后端 3D 打印备用过渡衬套（Ø8.15 内孔 / Ø10.05 外圆 / 长 12.0 mm，X ∈ [116.0, 128.0]）。"""
    x0, x1 = M1B_X
    outer = _extrude_x_cyl(x0, x1, Y_MID, Z_SHAFT, P18_OD)
    bore = _extrude_x_cyl(x0 - 0.5, x1 + 0.5, Y_MID, Z_SHAFT, P18_ID)
    return outer.cut(bore)


def orient_for_print(name: str, shape: cq.Workplane) -> cq.Workplane:
    """
    将装配坐标系中的打印件旋转至拓竹 H2D Pro 最佳免支撑打印朝向，并使底面贴齐 Z=0。
    """
    s = shape
    if name in (
        "P1_gear_Z64_input",
        "P2_gear_Z17_stage1",
        "P3_triple_sliding_cluster",
        "P4_output_gear_cluster",
        "P14_rotor_magnet_cage",
        "P14B_magnet_retainer_cap",
    ):
        # 齿轮类与转子保持架/压盖：轴线从全局 +X 转为竖直 +Z（平放打印，精度最高、免支撑）
        s = s.rotate((0, 0, 0), (0, 1, 0), -90.0)
    elif name in (
        "P5A_housing_u_body",
        "P6A_stator_ring",
        "P6B_electronics_console",
        "P7_shift_gate_top_rail",
        "P8_shift_slider_and_lever",
        "P10_tolerance_test_jig",
        "P15_coil_bobbin",
        "P16_winding_jig",
        "P17_detent_bar",
    ):
        # 箱体/定子座/电控盒/滑块/校准卡/线轴/绕线工装：本身底面即朝 -Z，无需翻转
        pass
    elif name in (
        "P5B_housing_front_wall",
        "P5C_housing_rear_wall",
        "P9_crank_arm",
        "P9_crank_handle",
        "P11_shift_fork_printed",
        "P12_bearing_plate_front_printed",
        "P13_bearing_plate_rear_printed",
    ):
        # 端壁、摇臂、手柄及 P11/P12/P13 平板类零件：绕 Y 轴转 90° 平放（厚度方向沿 Z 轴，免支撑）
        s = s.rotate((0, 0, 0), (0, 1, 0), 90.0)

    bb = s.val().BoundingBox()
    return s.translate((-bb.xmin, -bb.ymin, -bb.zmin))


if __name__ == "__main__":
    all_p = {
        "P1_gear_Z64_input": build_P1_gear_Z64_input(),
        "P2_gear_Z17_stage1": build_P2_gear_Z17_stage1(),
        "P3_triple_sliding_cluster": build_P3_triple_sliding_cluster(0.0),
        "P4_output_gear_cluster": build_P4_output_gear_cluster(),
        "P5A_housing_u_body": build_P5A_housing_u_body(),
        "P5B_housing_front_wall": build_P5B_housing_front_wall(),
        "P5C_housing_rear_wall": build_P5C_housing_rear_wall(),
        "P6A_stator_ring": build_P6A_stator_ring(),
        "P6B_electronics_console": build_P6B_electronics_console(),
        "P7_shift_gate_top_rail": build_P7_shift_gate_top_rail(),
        "P8_shift_slider_and_lever": build_P8_shift_slider_and_lever(0.0),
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
    }
    for k, v in all_p.items():
        bb = orient_for_print(k, v).val().BoundingBox()
        print(f"{k}: valid={v.val().isValid()}, print_bbox=({bb.xlen:.1f}, {bb.ylen:.1f}, {bb.zlen:.1f}) mm")
