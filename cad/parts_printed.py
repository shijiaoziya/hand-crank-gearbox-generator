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
    ACRYLIC_SIDE_HOLES_XZ,
    ACRYLIC_TOP_CORNER_XS,
    ACRYLIC_TOP_CORNER_YS,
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
    P1_HUB_DIA,
    P1_HUB_LEN,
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
    P5_BASE_JOINT_YS,
    P5_JOINT_CBORE_DEPTH,
    P5_JOINT_CBORE_DIA,
    P5_JOINT_HOLES_YZ,
    P5_JOINT_THROUGH_DIA,
    P5_PRINT_Y,
    P5_PRINT_Z_MAX,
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
    P19_ID,
    P19_OD,
    P19_THICK,
    PLATE_FRONT_AL_X,
    PLATE_REAR_AL_X,
    ROD_DIA,
    ROD_HOLE_PRINT,
    S_IN_FRONT_X,
    S_MID_FLAT_DIA,
    S_MID_GROOVE_W,
    S_MID_GROOVE_X0S,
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
    """P1: 输入轴一级 64T 大齿轮（带减重孔、Ø32×14.0 mm 轮毂与 120° 均布 3×Ø5.6 mm M4 热熔铜螺母孔）。"""
    local = make_spur_gear(
        z=Z1,
        width=B1,
        bore_dia=SHAFT_DIA_STD + 0.15,
        phase_deg=90.0,
        hub_dia=P1_HUB_DIA,
        hub_length=P1_HUB_LEN,
        lighten_holes=6,
        lighten_hole_dia=22.0,
        lighten_pcd=76.0,
    )
    # 旋转至全局 +X，轮毂位于 +X 侧 [16.0, 30.0]（完全避开 X=0 前铝板与 Y_MID 的 P3）
    g = orient_gear_to_global_x(local, X1_CENTER, Y_IN, Z_SHAFT, B1)
    # 3×M4 热熔铜螺母孔（Ø5.6 mm，0°/120°/240° 均布于轮毂中心 X=23.0）
    x_set = X1_CENTER + B1 / 2.0 + P1_HUB_LEN / 2.0  # 23.0
    hole_len = P1_HUB_DIA / 2.0 + 2.0
    for deg in (0.0, 120.0, 240.0):
        rad = math.radians(deg)
        hole_cyl = cq.Solid.makeCylinder(
            HEAT_INSERT_M4_DIA / 2.0,
            hole_len,
            cq.Vector(x_set, Y_IN, Z_SHAFT),
            cq.Vector(0.0, math.cos(rad), math.sin(rad)),
        )
        g = g.cut(cq.Workplane("XY").newObject([hole_cyl]))
    return g


def build_P2_gear_Z17_stage1() -> cq.Workplane:
    """P2: 中间轴一级 17T 从动小齿轮（精确对齿相位，Ø24×7.8 mm 轮毂 + 120° 均布 3×Ø4.2 mm M3 热熔铜螺母孔）。"""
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
    # 3×M3 热熔铜螺母孔（Ø4.2 mm，0°/120°/240° 均布于轮毂中心 X=19.9）
    x_set = X1_CENTER + B1 / 2.0 + P2_HUB_LEN / 2.0  # 19.9
    hole_len = P2_HUB_DIA / 2.0 + 2.0
    for deg in (0.0, 120.0, 240.0):
        rad = math.radians(deg)
        hole_cyl = cq.Solid.makeCylinder(
            HEAT_INSERT_M3_DIA / 2.0,
            hole_len,
            cq.Vector(x_set, Y_MID, Z_SHAFT),
            cq.Vector(0.0, math.cos(rad), math.sin(rad)),
        )
        g = g.cut(cq.Workplane("XY").newObject([hole_cyl]))
    return g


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


def build_P5A_housing_base() -> cq.Workplane:
    """
    P5A: 卧式主变速箱 8 mm 平底板 (X ∈ [-4.0, 124.0], Y ∈ [-159.0, 120.0], Z ∈ [0.0, 8.0])。
    - 2 个圆角减重镂空窗（避开周边 20 mm 边框、中间加强梁与 4 角 Ø5.5 桌面安装孔）
    - 前后端面各 3 × Ø5.6 × 10 mm M4 热熔孔 (Z=4, Y ∈ {-110, -20, 75})
    - 左右侧边各 2 × Ø4.2 × 6 mm M3 热熔孔 (Z=4, X ∈ {30, 90} 锁左右亚克力侧板)
    """
    ax0, ax1 = P5A_X          # (-4.0, 124.0)
    py0, py1 = P5_PRINT_Y     # (-159.0, 120.0)
    xc_a = 0.5 * (ax0 + ax1)  # 60.0
    yc = 0.5 * (py0 + py1)    # -19.5
    lx_a = ax1 - ax0          # 128.0
    ly = py1 - py0            # 279.0

    # 1. 8 mm 平底板 Z ∈ [0, 8]
    base = (
        cq.Workplane("XY")
        .workplane(offset=0.0)
        .center(xc_a, yc)
        .rect(lx_a, ly)
        .extrude(BASE_THICKNESS)
    )

    # 2. 2 个圆角减重镂空窗 (X ∈ [20, 100], Y ∈ [-134, -32] 与 [-7, 95]，留中间加强梁 Y ∈ [-32, -7])
    for wy0, wy1 in ((-134.0, -32.0), (-7.0, 95.0)):
        win = (
            cq.Workplane("XY")
            .workplane(offset=-0.5)
            .center(xc_a, 0.5 * (wy0 + wy1))
            .rect(80.0, wy1 - wy0)
            .extrude(BASE_THICKNESS + 1.0)
            .edges("|Z")
            .fillet(10.0)
        )
        base = base.cut(win)

    # 3. 底座 4 角 Ø5.5 mm 桌面安装孔（位于内腔底板边缘安全区）
    for fx in (8.0, L_INNER - 8.0):
        for fy in (PLATE_Y_MIN + 8.0, PLATE_Y_MAX - 8.0):
            f_hole = (
                cq.Workplane("XY")
                .workplane(offset=-0.5)
                .center(fx, fy)
                .circle(5.5 / 2.0)
                .extrude(BASE_THICKNESS + 1.0)
            )
            base = base.cut(f_hole)

    # 4. 前后端面各 3 × Ø5.6 × 10 mm M4 热熔孔 (Z=4.0, Y ∈ P5_BASE_JOINT_YS)
    for hy in P5_BASE_JOINT_YS:
        base = base.cut(_extrude_x_cyl(ax0 - 0.5, ax0 + 10.0, hy, 4.0, HEAT_INSERT_M4_DIA))
        base = base.cut(_extrude_x_cyl(ax1 - 10.0, ax1 + 0.5, hy, 4.0, HEAT_INSERT_M4_DIA))

    # 5. 左右侧边各 2 × Ø4.2 × 6 mm M3 热熔孔 (Z=4.0, X ∈ {30, 90} 锁左右亚克力侧板)
    for hx in (30.0, 90.0):
        left_m3 = (
            cq.Workplane("XZ")
            .workplane(offset=-(py0 - 0.5))
            .center(hx, 4.0)
            .circle(HEAT_INSERT_M3_DIA / 2.0)
            .extrude(-6.5)
        )
        right_m3 = (
            cq.Workplane("XZ")
            .workplane(offset=-(py1 + 0.5))
            .center(hx, 4.0)
            .circle(HEAT_INSERT_M3_DIA / 2.0)
            .extrude(6.5)
        )
        base = base.cut(left_m3).cut(right_m3)

    return base


def _cut_wall_truss_windows(wall: cq.Workplane, x0: float, x1: float) -> cq.Workplane:
    """在 P5B/P5C 端壁上开工业桁架镂空减重窗，严格避开所有轴承窝、联接孔与热熔孔至少 10 mm。"""
    # (y0, y1, z0, z1, fillet_r)
    windows = [
        (-144.0, -108.0, 32.0, 128.0, 8.0),
        (-54.0, -26.0, 82.0, 128.0, 6.0),
        (26.0, 44.0, 32.0, 128.0, 6.0),
        (-14.0, 14.0, 30.0, 52.0, 5.0),
        (-14.0, 14.0, 112.0, 130.0, 5.0),
        (56.0, 84.0, 30.0, 52.0, 5.0),
        (56.0, 84.0, 112.0, 130.0, 5.0),
    ]
    for y0, y1, z0, z1, r_f in windows:
        cut_w = (
            cq.Workplane("YZ")
            .workplane(offset=x0 - 0.5)
            .center(0.5 * (y0 + y1), 0.5 * (z0 + z1))
            .rect(y1 - y0, z1 - z0)
            .extrude((x1 - x0) + 1.0)
            .edges("|X")
            .fillet(r_f)
        )
        wall = wall.cut(cut_w)
    return wall


def build_P5B_housing_front_wall() -> cq.Workplane:
    """
    P5B: 主箱体前壁板 (X ∈ [-12.0, -4.0], Y ∈ [-159.0, 120.0], Z ∈ [0.0, 155.0])。
    - 取消外部 Ø22 凸台，外表面 X=-12.0 纯平贴热床免支撑打印
    - 工业桁架镂空减重窗
    - 3 × Ø26.15 mm 前轴承半窝 (X ∈ [-8, -4]) + 输入轴穿出孔 (Ø12.0 mm)
    - 8 × M4 基准板热熔孔 (从 -X 侧即内侧 X=-4 挖深 6.5 mm)
    - 底部 3 × Ø4.4 mm 过孔 + 外侧 Ø7.6 × 3.0 mm 沉头孔 (Z=4.0, Y ∈ {-110, -20, 75})
    - 顶边 2×M3 孔 (Z=155, Y ∈ {-135, 96}) 与左右边各 2×M3 孔 (Z ∈ {40, 120})
    """
    x0, x1 = WALL_FRONT_3DP_X  # (-12.0, -4.0)
    py0, py1 = P5_PRINT_Y      # (-159.0, 120.0)
    pz1 = P5_PRINT_Z_MAX       # 155.0
    yc = 0.5 * (py0 + py1)
    zc = 0.5 * pz1
    x_mid = 0.5 * (x0 + x1)    # -8.0

    wall = (
        cq.Workplane("YZ")
        .workplane(offset=x0)
        .center(yc, zc)
        .rect(py1 - py0, pz1)
        .extrude(x1 - x0)
    )

    # 工业桁架镂空减重窗
    wall = _cut_wall_truss_windows(wall, x0, x1)

    # 3 × 前轴承半窝 [-8, -4]
    for y_ax in (Y_IN, Y_MID, Y_OUT):
        wall = wall.cut(
            _extrude_x_cyl(BEARING_FRONT_X[0], x1 + 0.5, y_ax, Z_SHAFT, BEARING_BORE_3DP)
        )

    # 输入轴穿出孔 (Ø12.0 mm)
    wall = wall.cut(_extrude_x_cyl(x0 - 0.5, x1 + 0.5, Y_IN, Z_SHAFT, SHAFT_DIA_STD + 2.0))

    # 8 × M4 P12/M4A 热熔孔 (从内侧 X=-4.0 挖深 6.5 mm)
    for hy, hz in PLATE_M4_HOLES_YZ:
        wall = wall.cut(_extrude_x_cyl(x1 - 6.5, x1 + 0.5, hy, hz, HEAT_INSERT_M4_DIA))

    # 底部 3 × Ø4.4 mm 过孔 + 外侧 Ø7.6 × 3.0 mm 沉头让位孔
    for hy, hz in P5_JOINT_HOLES_YZ:
        wall = wall.cut(_extrude_x_cyl(x0 - 0.5, x1 + 0.5, hy, hz, P5_JOINT_THROUGH_DIA))
        wall = wall.cut(_extrude_x_cyl(x0 - 0.5, x0 + P5_JOINT_CBORE_DEPTH, hy, hz, P5_JOINT_CBORE_DIA))

    # 顶边 (Z=155) 2 × Ø4.2 × 6 mm M3 热熔孔 (Y ∈ {-135, 96})
    for hy in ACRYLIC_TOP_CORNER_YS:
        top_m3 = (
            cq.Workplane("XY")
            .workplane(offset=pz1 - 6.0)
            .center(x_mid, hy)
            .circle(HEAT_INSERT_M3_DIA / 2.0)
            .extrude(6.5)
        )
        wall = wall.cut(top_m3)

    # 左右边各 2 × Ø4.2 × 6 mm M3 热熔孔 (Z ∈ {40, 120})
    for hz in (40.0, 120.0):
        left_m3 = (
            cq.Workplane("XZ")
            .workplane(offset=-(py0 - 0.5))
            .center(x_mid, hz)
            .circle(HEAT_INSERT_M3_DIA / 2.0)
            .extrude(-6.5)
        )
        right_m3 = (
            cq.Workplane("XZ")
            .workplane(offset=-(py1 + 0.5))
            .center(x_mid, hz)
            .circle(HEAT_INSERT_M3_DIA / 2.0)
            .extrude(6.5)
        )
        wall = wall.cut(left_m3).cut(right_m3)

    return wall


def build_P5C_housing_rear_wall() -> cq.Workplane:
    """
    P5C: 主箱体后壁板 (X ∈ [124.0, 132.0], Y ∈ [-159.0, 120.0], Z ∈ [0.0, 155.0])。
    - 工业桁架镂空减重窗
    - 3 × Ø26.15 mm 后轴承半窝 (X ∈ [124, 128]) + 输出轴穿出孔 (Ø12.0 mm)
    - P13 的 8 × M4 孔从 -X 侧 (X=124.0) 挖深 6.5 mm
    - 面向 +X (X=132.0) 增设 4 × P6A 独立 M4 热熔孔 (深 6.5 mm) 与 4 × 新版 P6B M4 热熔孔 (深 6.5 mm)
    - 底部 3 × Ø4.4 mm 过孔 + 外侧 Ø7.6 × 3.0 mm 沉头让位孔
    - 顶边 2×M3 孔 (Z=155, Y ∈ {-135, 96}) 与左右边各 2×M3 孔 (Z ∈ {40, 120})
    """
    x0, x1 = WALL_REAR_3DP_X  # (124.0, 132.0)
    py0, py1 = P5_PRINT_Y     # (-159.0, 120.0)
    pz1 = P5_PRINT_Z_MAX      # 155.0
    yc = 0.5 * (py0 + py1)
    zc = 0.5 * pz1
    x_mid = 0.5 * (x0 + x1)   # 128.0

    wall = (
        cq.Workplane("YZ")
        .workplane(offset=x0)
        .center(yc, zc)
        .rect(py1 - py0, pz1)
        .extrude(x1 - x0)
    )

    # 工业桁架镂空减重窗
    wall = _cut_wall_truss_windows(wall, x0, x1)

    # 3 × 后轴承半窝 [124, 128]
    for y_ax in (Y_IN, Y_MID, Y_OUT):
        wall = wall.cut(
            _extrude_x_cyl(x0 - 0.5, BEARING_REAR_X[1], y_ax, Z_SHAFT, BEARING_BORE_3DP)
        )

    # 输出轴穿出孔 [127.5, 132.5]
    wall = wall.cut(_extrude_x_cyl(BEARING_REAR_X[1] - 0.5, x1 + 0.5, Y_OUT, Z_SHAFT, SHAFT_DIA_STD + 2.0))

    # P13/M4B 8 × M4 热熔孔贯通 X ∈ [124, 132]（消除盲孔顶面悬空）
    for hy, hz in PLATE_M4_HOLES_YZ:
        wall = wall.cut(_extrude_x_cyl(x0 - 0.5, x1 + 0.5, hy, hz, HEAT_INSERT_M4_DIA))

    # 底部 3 × Ø4.4 mm 过孔 + 外侧 Ø7.6 × 3.0 mm 沉头让位孔
    for hy, hz in P5_JOINT_HOLES_YZ:
        wall = wall.cut(_extrude_x_cyl(x0 - 0.5, x1 + 0.5, hy, hz, P5_JOINT_THROUGH_DIA))
        wall = wall.cut(_extrude_x_cyl(x1 - P5_JOINT_CBORE_DEPTH, x1 + 0.5, hy, hz, P5_JOINT_CBORE_DIA))

    # 面向 +X 的 4 × P6A 独立 M4 热熔孔 (深 6.5 mm) 与 4 × 新版 P6B M4 热熔孔 (深 6.5 mm)
    for hy, hz in P6A_FLANGE_HOLES_YZ:
        wall = wall.cut(_extrude_x_cyl(x1 - 6.5, x1 + 0.5, hy, hz, HEAT_INSERT_M4_DIA))
    for hy, hz in P6B_MOUNT_HOLES_YZ:
        wall = wall.cut(_extrude_x_cyl(x1 - 6.5, x1 + 0.5, hy, hz, HEAT_INSERT_M4_DIA))

    # 顶边 (Z=155) 2 × Ø4.2 × 6 mm M3 热熔孔 (Y ∈ {-135, 96})
    for hy in ACRYLIC_TOP_CORNER_YS:
        top_m3 = (
            cq.Workplane("XY")
            .workplane(offset=pz1 - 6.0)
            .center(x_mid, hy)
            .circle(HEAT_INSERT_M3_DIA / 2.0)
            .extrude(6.5)
        )
        wall = wall.cut(top_m3)

    # 左右边各 2 × Ø4.2 × 6 mm M3 热熔孔 (Z ∈ {40, 120})
    for hz in (40.0, 120.0):
        left_m3 = (
            cq.Workplane("XZ")
            .workplane(offset=-(py0 - 0.5))
            .center(x_mid, hz)
            .circle(HEAT_INSERT_M3_DIA / 2.0)
            .extrude(-6.5)
        )
        right_m3 = (
            cq.Workplane("XZ")
            .workplane(offset=-(py1 + 0.5))
            .center(x_mid, hz)
            .circle(HEAT_INSERT_M3_DIA / 2.0)
            .extrude(6.5)
        )
        wall = wall.cut(left_m3).cut(right_m3)

    return wall


def build_P6A_stator_ring() -> cq.Workplane:
    """
    P6A: 独立 12 极 9 槽三相永磁发电机定子外环 + 收窄支撑脚 + 4 外露安装耳前法兰。
    - 前连接法兰 X ∈ [132, 138], Y ∈ [-8, 120], Z ∈ [0, 155]，开 4 × Ø4.5 mm 过孔于 P6A_FLANGE_HOLES_YZ
    - 定子外环中心 (Y_OUT, Z_SHAFT)，X ∈ [138, 178]，R_in=57.5, R_out=72.0
    - 底脚收窄为 Y ∈ [35, 105], Z ∈ [0, 35]（避开 (114, 14)）
    - 9 个径向 M3 铁芯锁紧孔全部外加同轴 Ø7.5 mm 让位孔从 R=72.0 贯通至 R=105.0
    """
    x_flange0 = P6A_X[0]        # 132.0
    st_x0, st_x1 = P6_STATOR_X  # (138.0, 178.0)
    fl_y0, fl_y1 = P6A_Y        # (-8.0, 120.0)
    fl_z0, fl_z1 = P6A_Z        # (0.0, 155.0)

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

    # 2. 定子外环（X ∈ [132, 178]，与法兰齐平着床，彻底消除悬挑月牙）
    stator_ring = _extrude_x_cyl(x_flange0, st_x1, Y_OUT, Z_SHAFT, P6_STATOR_R_OUT * 2.0)

    # 3. 定子底部平底支撑脚（Z ∈ [0, 35]，X ∈ [132, 178]，Y ∈ [35, 105]）
    stator_foot = (
        cq.Workplane("XY")
        .workplane(offset=0.0)
        .center(0.5 * (x_flange0 + st_x1), Y_OUT)
        .rect(st_x1 - x_flange0, 70.0)
        .extrude(35.0)
    )

    p6a = flange.union(stator_ring).union(stator_foot)

    # 4. 统一挖出定子内孔 Ø115.0 mm (R = 57.5)，贯穿 X ∈ [131.5, 178.5]
    p6a = p6a.cut(_extrude_x_cyl(x_flange0 - 0.5, st_x1 + 0.5, Y_OUT, Z_SHAFT, P6_STATOR_R_IN * 2.0))

    # 5. 周向 9 个径向 Ø10.2 mm 铁芯插槽、Ø24.0 让位沉槽、外端 M3 锁紧孔及同轴 Ø7.5 mm 贯通让位孔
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
            .extrude(-(P6_STATOR_R_OUT - r_sock_out + 0.5))
            .rotate((0, 0, 0), (1, 0, 0), ang_deg)
            .translate((X_GEN, Y_OUT, Z_SHAFT))
        )
        relief_75 = (
            cq.Workplane("XZ")
            .workplane(offset=-(P6_STATOR_R_OUT - 1.0))
            .center(0.0, 0.0)
            .circle(7.5 / 2.0)
            .extrude(-(105.0 - (P6_STATOR_R_OUT - 1.0)))
            .rotate((0, 0, 0), (1, 0, 0), ang_deg)
            .translate((X_GEN, Y_OUT, Z_SHAFT))
        )
        p6a = p6a.cut(bobbin_relief).cut(socket).cut(m3_lock).cut(relief_75)

    return p6a


def build_P6B_electronics_console() -> cq.Workplane:
    """
    P6B: 加大独立左侧电控数显盒 (X ∈ [132.0, 212.0], Y ∈ [-102.0, -12.0], Z ∈ [0.0, 82.0])。
    - 内腔 70 × 82 × 76 mm，可完整平放 5×7 cm 洞洞板（底板 4×M3 孔按 44 × 64 mm 居中布置）
    - 距 P6A (-8.0) 留 4.0 mm 净空
    - 前壁 (X ∈ [132, 138]) 开 4 × Ø4.4 mm M4 过孔对齐 P5C 后壁
    - 修复 Workplane("XZ") 负号 Bug：-Y 外壁电压表槽 (45.5 × 26.5) 与 +Y 内壁进线孔 (Ø10) 真实切穿
    - +X 出线孔 (Ø8 mm)
    """
    con_x0, con_x1 = P6B_X      # (132.0, 212.0)
    con_y0, con_y1 = P6B_Y      # (-102.0, -12.0)
    con_z0, con_z1 = P6B_Z      # (0.0, 82.0)
    con_h = con_z1 - con_z0

    # 1. 外壳方盒 (80 × 90 × 82 mm)
    console = (
        cq.Workplane("XY")
        .workplane(offset=con_z0)
        .center(0.5 * (con_x0 + con_x1), 0.5 * (con_y0 + con_y1))
        .rect(con_x1 - con_x0, con_y1 - con_y0)
        .extrude(con_h)
    )

    # 2. 挖空内腔（前壁厚 6 mm: X∈[132,138]，其余侧壁厚 4 mm，底板厚 6 mm -> 内腔 70 × 82 × 76 mm）
    cav_x0 = con_x0 + 6.0   # 138.0
    cav_x1 = con_x1 - 4.0   # 208.0
    cav_y0 = con_y0 + 4.0   # -98.0
    cav_y1 = con_y1 - 4.0   # -16.0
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

    # 4. 0.28 寸双显电压电流表槽（45.5 × 26.5 mm，真实切穿 -Y 外壁 Y ∈ [-102, -98]）
    meter_cut = (
        cq.Workplane("XZ")
        .workplane(offset=-(con_y0 - 1.0))
        .center(0.5 * (cav_x0 + cav_x1), 46.0)
        .rect(45.5, 26.5)
        .extrude(-8.0)
    )
    console = console.cut(meter_cut)

    # 5. 5×7 cm 洞洞板底板 4 × M3 热熔螺母孔（按 44 × 64 mm 孔距居中布置）
    xc_cav = 0.5 * (cav_x0 + cav_x1)  # 173.0
    yc_cav = 0.5 * (cav_y0 + cav_y1)  # -57.0
    for mx in (xc_cav - 22.0, xc_cav + 22.0):
        for my in (yc_cav - 32.0, yc_cav + 32.0):
            console = console.cut(
                cq.Workplane("XY")
                .workplane(offset=2.0)
                .center(mx, my)
                .circle(HEAT_INSERT_M3_DIA / 2.0)
                .extrude(5.0)
            )

    # 6. +Y 进线孔 (Ø10 mm，真实切穿 Y ∈ [-16, -12]) 与 +X 出线孔 (Ø8 mm)
    wire_in = (
        cq.Workplane("XZ")
        .workplane(offset=-(con_y1 + 1.0))
        .center(X_GEN, 22.0)
        .circle(5.0)
        .extrude(8.0)
    )
    wire_out = _extrude_x_cyl(con_x1 - 5.0, con_x1 + 1.0, yc_cav, 22.0, 8.0)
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


def build_P8A_shift_slider(shift_s: float = 0.0) -> cq.Workplane:
    """P8A: Ø6 导杆滑块 + 下垂耳片(2×M3水平同轴) + Ø5 钢珠盲孔 + Ø6.0 光杆顶杆(顶端 Ø2.8×10 M3底孔)。"""
    xc = 56.0 + shift_s
    # 滑块主体（X ∈ [xc-10.0, xc+7.5]，即宽 17.5 mm，中心 xc-1.25）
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

    # 拨杆光杆（Ø6.0 mm 从 Z=153 伸至 Z=182.0），杆顶中心开 Ø2.8×10.0 mm M3 螺钉底孔
    lever = (
        cq.Workplane("XY")
        .workplane(offset=153.0)
        .center(xc, Y_ROD)
        .circle(3.0)
        .extrude(29.0)
    )
    slider_with_lever = slider.union(lever)
    top_pilot = (
        cq.Workplane("XY")
        .workplane(offset=172.0)
        .center(xc, Y_ROD)
        .circle(2.8 / 2.0)
        .extrude(10.5)
    )
    return slider_with_lever.cut(top_pilot)


def build_P8B_shift_knob(shift_s: float = 0.0) -> cq.Workplane:
    """P8B: 独立免支撑快拆球头 (Ø20×18 mm, Z ∈ [176, 194])，底面平齐、底部 Ø6.25×7 盲孔 + 顶面 Ø3.4 过孔与 Ø6.2×4 沉头孔。"""
    xc = 56.0 + shift_s
    knob = (
        cq.Workplane("XY")
        .workplane(offset=176.0)
        .center(xc, Y_ROD)
        .circle(10.0)
        .extrude(18.0)
        .faces(">Z")
        .edges()
        .fillet(4.0)
    )
    bottom_socket = (
        cq.Workplane("XY")
        .workplane(offset=175.5)
        .center(xc, Y_ROD)
        .circle(6.25 / 2.0)
        .extrude(7.5)
    )
    top_through = (
        cq.Workplane("XY")
        .workplane(offset=182.5)
        .center(xc, Y_ROD)
        .circle(3.4 / 2.0)
        .extrude(12.0)
    )
    top_cbore = (
        cq.Workplane("XY")
        .workplane(offset=190.0)
        .center(xc, Y_ROD)
        .circle(6.2 / 2.0)
        .extrude(4.5)
    )
    return knob.cut(bottom_socket).cut(top_through).cut(top_cbore)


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


def build_P19_M1_groove_spacers() -> cq.Workplane:
    """P19: 一对通用前端轴承隔套（Ø10.2 ID / Ø13.6 OD × 5.9 mm 厚，总装分别位于 Y_IN 与 Y_MID 的 X ∈ [0.05, 5.95]）。"""
    x0 = 0.05
    x1 = x0 + P19_THICK  # 5.95
    solids: list[cq.Shape] = []
    for y_ax in (Y_IN, Y_MID):
        ring = _extrude_x_cyl(x0, x1, y_ax, Z_SHAFT, P19_OD).cut(
            _extrude_x_cyl(x0 - 0.5, x1 + 0.5, y_ax, Z_SHAFT, P19_ID)
        )
        solids.append(ring.val())
    comp = cq.Compound.makeCompound(solids)
    return cq.Workplane("XY").newObject([comp])


def orient_for_print(name: str, shape: cq.Workplane) -> cq.Workplane:
    """
    将装配坐标系中的打印件旋转至拓竹 H2D Pro 最佳免支撑打印朝向，并使底面贴齐 Z=0。
    """
    if name == "P19_M1_groove_spacers":
        # 一对垫圈平放于热床 XY 平面并排打印（Z ∈ [0, 2.0]，0 悬空）
        solids: list[cq.Shape] = []
        for idx in range(2):
            cx = idx * (P19_OD + 4.0) + P19_OD / 2.0
            cy = P19_OD / 2.0
            ring = (
                cq.Workplane("XY")
                .workplane(offset=0.0)
                .center(cx, cy)
                .circle(P19_OD / 2.0)
                .circle(P19_ID / 2.0)
                .extrude(P19_THICK)
            )
            solids.append(ring.val())
        return cq.Workplane("XY").newObject([cq.Compound.makeCompound(solids)])

    s = shape
    if name in (
        "P1_gear_Z64_input",
        "P2_gear_Z17_stage1",
        "P3_triple_sliding_cluster",
        "P4_output_gear_cluster",
        "P5B_housing_front_wall",
        "P6A_stator_ring",
        "P14_rotor_magnet_cage",
        "P14B_magnet_retainer_cap",
    ):
        # 轴线/法线从 +X 转为竖直 +Z（P5B 外平面 X=-12 贴热床、P6A 法兰背面 X=132 贴热床、垫圈平放）
        s = s.rotate((0, 0, 0), (0, 1, 0), -90.0)
    elif name in (
        "P5A_housing_base",
        "P6B_electronics_console",
        "P7_shift_gate_top_rail",
        "P8A_shift_slider",
        "P8B_shift_knob",
        "P10_tolerance_test_jig",
        "P15_coil_bobbin",
        "P16_winding_jig",
        "P17_detent_bar",
    ):
        # 平底板/电控盒/滑块/球头/校准卡/线轴/绕线工装：本身底面即朝 -Z，无需翻转
        pass
    elif name in (
        "P5C_housing_rear_wall",
        "P9_crank_arm",
        "P9_crank_handle",
        "P11_shift_fork_printed",
        "P12_bearing_plate_front_printed",
        "P13_bearing_plate_rear_printed",
    ):
        # P5C 绕 Y 轴转 +90° 使外平面 X=132 贴热床、3 个轴承半窝朝上；摇臂、手柄及 P11/P12/P13 平放
        s = s.rotate((0, 0, 0), (0, 1, 0), 90.0)

    bb = s.val().BoundingBox()
    return s.translate((-bb.xmin, -bb.ymin, -bb.zmin))


if __name__ == "__main__":
    all_p = {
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
    for k, v in all_p.items():
        bb = orient_for_print(k, v).val().BoundingBox()
        print(f"{k}: valid={v.val().isValid()}, print_bbox=({bb.xlen:.1f}, {bb.ylen:.1f}, {bb.zlen:.1f}) mm")
