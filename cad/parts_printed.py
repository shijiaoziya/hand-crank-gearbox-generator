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
    HOUSING_X,
    HOUSING_Y,
    HOUSING_Z,
    L_INNER,
    M4_THROUGH_HOLE_PRINT,
    P3_BORE_ACROSS,
    P3_CENTERS_S0,
    P3_GROOVE_CENTER_S0,
    P3_GROOVE_DIA,
    P3_GROOVE_X_S0,
    P3_TEETH,
    P4_CENTERS,
    P4_TEETH,
    P6_CONSOLE_X,
    P6_CONSOLE_Y,
    P6_CORE_SOCKET_DIA,
    P6_CORE_SOCKET_R,
    P6_STATOR_R_IN,
    P6_STATOR_R_OUT,
    P6_STATOR_X,
    P14_BORE_ID,
    P14_OD,
    P14_SLOT_SIZE,
    P14_X,
    P16_CHUCK_DIA,
    P16_MANDREL_DIA,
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
    """P1: 输入轴一级 64T 大齿轮（带减重孔、轮毂隔套与 M3 顶丝孔）。"""
    local = make_spur_gear(
        z=Z1,
        width=B1,
        bore_dia=SHAFT_DIA_STD + 0.15,
        phase_deg=90.0,
        hub_dia=24.0,
        hub_length=5.0,
        lighten_holes=6,
        lighten_hole_dia=22.0,
        lighten_pcd=76.0,
    )
    # 旋转至全局 +X，轮毂位于 +X 侧 [16.0, 21.0]（完全避开 X=0 前铝板与 X>=25 的 P3）
    g = orient_gear_to_global_x(local, X1_CENTER, Y_IN, Z_SHAFT, B1)
    # M3 顶丝孔（轮毂中心 X=18.5）
    set_hole = (
        cq.Workplane("XY")
        .workplane(offset=Z_SHAFT)
        .center(X1_CENTER + B1 / 2.0 + 2.5, Y_IN)
        .circle(HEAT_INSERT_M3_DIA / 2.0)
        .extrude(14.0)
    )
    return g.cut(set_hole)


def build_P2_gear_Z17_stage1() -> cq.Workplane:
    """P2: 中间轴一级 17T 从动小齿轮（精确对齿相位，含轮毂）。"""
    phase = meshing_phase_deg(Z2, driver_phase_deg=90.0, z_driver=Z1)
    local = make_spur_gear(
        z=Z2,
        width=B1,
        bore_dia=SHAFT_DIA_STD + 0.15,
        phase_deg=phase,
        hub_dia=22.0,
        hub_length=3.0,
    )
    g = orient_gear_to_global_x(local, X1_CENTER, Y_MID, Z_SHAFT, B1)
    set_hole = (
        cq.Workplane("XY")
        .workplane(offset=Z_SHAFT)
        .center(X1_CENTER + B1 / 2.0 + 1.5, Y_MID)
        .circle(2.8 / 2.0)
        .extrude(13.0)
    )
    return g.cut(set_hole)


def build_P3_triple_sliding_cluster(shift_s: float = 0.0) -> cq.Workplane:
    """P3: 35T/46T/53T 一体三联滑移齿轮（8.3 mm 双扁方孔 + Ø36×16 mm 拨叉腰槽）。"""
    x_min = P3_CENTERS_S0[0] - B2 / 2.0 + shift_s   # 25.0 + s
    x_max = P3_CENTERS_S0[-1] + B2 / 2.0 + shift_s  # 74.0 + s

    # 主连接套筒（外径 Ø36 mm，贯穿整个三联包络，形成 35T-46T 隔套与 46T-53T 拨叉腰槽）
    sleeve = _extrude_x_cyl(x_min, x_max, Y_MID, Z_SHAFT, P3_GROOVE_DIA)

    # 切出贯穿双扁方孔 (Ø12.3, 跨距 8.3 mm)
    from cad.gears import make_double_flat_wire

    bore_local = make_double_flat_wire(
        cq.Workplane("XY"), S_MID_FLAT_DIA + 0.3, P3_BORE_ACROSS
    ).extrude((x_max - x_min) + 2.0)
    bore_global = bore_local.rotate((0, 0, 0), (0, 1, 0), 90.0).translate(
        (x_min - 1.0, Y_MID, Z_SHAFT)
    )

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

    return cluster.cut(bore_global)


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
    return cluster.cut(bore)


def build_P5_main_housing() -> cq.Workplane:
    """P5: 卧式主变速箱体（含底脚安装孔、前后铝板槽、3DP端壁与轴承孔、顶部亚克力观察窗台阶）。"""
    hx0, hx1 = HOUSING_X  # (-12, 132)
    hy0, hy1 = HOUSING_Y  # (-158, 119)
    hz0, hz1 = HOUSING_Z  # (0, 158)
    xc = 0.5 * (hx0 + hx1)
    yc = 0.5 * (hy0 + hy1)
    lx = hx1 - hx0        # 144.0
    ly = hy1 - hy0        # 277.0

    # 1. 整体外框（Z ∈ [0, 158]）
    outer = (
        cq.Workplane("XY")
        .workplane(offset=hz0)
        .center(xc, yc)
        .rect(lx, ly)
        .extrude(hz1 - hz0)
    )

    # 2. 挖空内腔（X ∈ [0, 120], Y ∈ [-152, 113], Z ∈ [8, 159]）
    #    同时在前后铝板区间 X ∈ [-4, 0] 和 [120, 124] 挖出铝板安装槽
    inner_cav = (
        cq.Workplane("XY")
        .workplane(offset=BASE_THICKNESS)
        .center(0.5 * L_INNER, 0.5 * (PLATE_Y_MIN + PLATE_Y_MAX))
        .rect(L_INNER, PLATE_Y_MAX - PLATE_Y_MIN)
        .extrude(hz1 - BASE_THICKNESS + 2.0)
    )
    front_slot = (
        cq.Workplane("XY")
        .workplane(offset=PLATE_Z_MIN)
        .center(0.5 * (PLATE_FRONT_AL_X[0] + PLATE_FRONT_AL_X[1]), 0.5 * (PLATE_Y_MIN + PLATE_Y_MAX))
        .rect(PLATE_FRONT_AL_X[1] - PLATE_FRONT_AL_X[0], PLATE_Y_MAX - PLATE_Y_MIN)
        .extrude(hz1 - PLATE_Z_MIN + 2.0)
    )
    rear_slot = (
        cq.Workplane("XY")
        .workplane(offset=PLATE_Z_MIN)
        .center(0.5 * (PLATE_REAR_AL_X[0] + PLATE_REAR_AL_X[1]), 0.5 * (PLATE_Y_MIN + PLATE_Y_MAX))
        .rect(PLATE_REAR_AL_X[1] - PLATE_REAR_AL_X[0], PLATE_Y_MAX - PLATE_Y_MIN)
        .extrude(hz1 - PLATE_Z_MIN + 2.0)
    )
    housing = outer.cut(inner_cav).cut(front_slot).cut(rear_slot)

    # 3. 顶部亚克力观察窗台阶（Z ∈ [155, 158]，240 × 124 mm）
    win_cut = (
        cq.Workplane("XY")
        .workplane(offset=hz1 - ACRYLIC_WINDOW_T)
        .center(xc, yc)
        .rect(ACRYLIC_WINDOW_W + 0.4, ACRYLIC_WINDOW_L + 0.4)
        .extrude(ACRYLIC_WINDOW_T + 1.0)
    )
    housing = housing.cut(win_cut)

    # 4. 前后 3DP 端壁轴承孔 Ø26.15 与穿轴孔
    for y_ax in (Y_IN, Y_MID, Y_OUT):
        # 前轴承半窝 [-8, -4]
        housing = housing.cut(
            _extrude_x_cyl(BEARING_FRONT_X[0], WALL_FRONT_3DP_X[1] + 0.5, y_ax, Z_SHAFT, BEARING_BORE_3DP)
        )
        # 后轴承半窝 [124, 128]
        housing = housing.cut(
            _extrude_x_cyl(WALL_REAR_3DP_X[0] - 0.5, BEARING_REAR_X[1], y_ax, Z_SHAFT, BEARING_BORE_3DP)
        )

    # 输入轴前端穿出孔 [-12.5, -7.5] + 前端 Ø22 防尘挡边凸台
    housing = housing.union(
        _extrude_x_cyl(WALL_FRONT_3DP_X[0] - 3.0, WALL_FRONT_3DP_X[0], Y_IN, Z_SHAFT, FRONT_FLANGE_OD)
    )
    housing = housing.cut(
        _extrude_x_cyl(WALL_FRONT_3DP_X[0] - 3.5, WALL_FRONT_3DP_X[1], Y_IN, Z_SHAFT, SHAFT_DIA_STD + 2.0)
    )
    # 输出轴后端穿出孔 [127.5, 132.5]
    housing = housing.cut(
        _extrude_x_cyl(BEARING_REAR_X[1] - 0.5, WALL_REAR_3DP_X[1] + 0.5, Y_OUT, Z_SHAFT, SHAFT_DIA_STD + 2.0)
    )

    # 5. 前后壁 M4 热熔螺母预留孔（与 M4 铝板孔对齐）
    for hy, hz in PLATE_M4_HOLES_YZ:
        housing = housing.cut(
            _extrude_x_cyl(WALL_FRONT_3DP_X[0] - 0.5, WALL_FRONT_3DP_X[1] + 0.5, hy, hz, HEAT_INSERT_M4_DIA)
        )
        housing = housing.cut(
            _extrude_x_cyl(WALL_REAR_3DP_X[0] - 0.5, WALL_REAR_3DP_X[1] + 0.5, hy, hz, HEAT_INSERT_M4_DIA)
        )

    # 6. 底座 4 角 Ø5.5 mm 固定安装孔（内部角落台阶或底板贯穿孔）
    for fx in (hx0 + 6.0, hx1 - 6.0):
        for fy in (hy0 + 10.0, hy1 - 10.0):
            f_hole = (
                cq.Workplane("XY")
                .workplane(offset=-0.5)
                .center(fx, fy)
                .circle(5.5 / 2.0)
                .extrude(BASE_THICKNESS + 1.0)
            )
            housing = housing.cut(f_hole)

    return housing


def build_P6_stator_housing_and_console() -> cq.Workplane:
    """
    P6: 自制 12 极 9 槽三相永磁发电机定子外环 + 底部支撑脚 + 左侧电控数显舱。
    - 通过 4 × M4 螺钉孔固接在 P5 后壁 (X = 132.0)
    - 定子外环中心 (Y_OUT, Z_SHAFT)，X ∈ [138, 178]，R_in=57.5, R_out=70.0
    - 9 个径向 Ø10.2 mm 铁芯插槽 (R ∈ [57.5, 65.5]) + M3 锁紧螺钉孔
    - 左侧电控数显舱 Y ∈ [-70, -5], X ∈ [132, 184]，集成 45.5×26.5 mm 表头槽、整流板仓、DC-DC 卡槽与出线孔
    """
    x_flange0 = WALL_REAR_3DP_X[1]  # 132.0
    st_x0, st_x1 = P6_STATOR_X      # (138.0, 178.0)
    con_x0, con_x1 = P6_CONSOLE_X   # (132.0, 184.0)
    con_y0, con_y1 = P6_CONSOLE_Y   # (-70.0, -5.0)
    con_h = 72.0

    # 1. 前连接法兰（X ∈ [132, 138]，对齐 P5 后壁 4×M4 孔 Y∈{-40, 35}, Z∈{18, 142}）
    fl_y0, fl_y1 = -50.0, 113.0
    fl_z0, fl_z1 = 0.0, PLATE_Z_MAX  # (0.0, 152.0)
    flange = (
        cq.Workplane("YZ")
        .workplane(offset=x_flange0)
        .center(0.5 * (fl_y0 + fl_y1), 0.5 * (fl_z0 + fl_z1))
        .rect(fl_y1 - fl_y0, fl_z1 - fl_z0)
        .extrude(st_x0 - x_flange0)
    )
    # 切除 4 × M4 过孔 Ø4.5 mm
    for hy in (-40.0, 35.0):
        for hz in (18.0, 142.0):
            flange = flange.cut(
                _extrude_x_cyl(x_flange0 - 0.5, st_x0 + 0.5, hy, hz, 4.5)
            )

    # 2. 定子外环（X ∈ [138, 178]，R_in=57.5, R_out=70.0）
    stator_ring = _extrude_x_cyl(st_x0, st_x1, Y_OUT, Z_SHAFT, P6_STATOR_R_OUT * 2.0)

    # 3. 定子底部平底支撑脚（Z ∈ [0, 35]，X ∈ [138, 178]，Y ∈ [30, 110]）
    stator_foot = (
        cq.Workplane("XY")
        .workplane(offset=0.0)
        .center(0.5 * (st_x0 + st_x1), Y_OUT)
        .rect(st_x1 - st_x0, 80.0)
        .extrude(35.0)
    )

    # 4. 左侧电控数显舱（X ∈ [132, 184], Y ∈ [-70, -5], Z ∈ [0, 72]）
    console = (
        cq.Workplane("XY")
        .workplane(offset=0.0)
        .center(0.5 * (con_x0 + con_x1), 0.5 * (con_y0 + con_y1))
        .rect(con_x1 - con_x0, con_y1 - con_y0)
        .extrude(con_h)
    )
    # 连接桥（将电控舱与定子底座连为一体，Z ∈ [0, 35], Y ∈ [-10, 35], X ∈ [138, 178]）
    bridge = (
        cq.Workplane("XY")
        .workplane(offset=0.0)
        .center(0.5 * (st_x0 + st_x1), 12.5)
        .rect(st_x1 - st_x0, 45.0)
        .extrude(35.0)
    )

    housing = flange.union(stator_ring).union(stator_foot).union(console).union(bridge)

    # 5. 统一挖出定子内孔 Ø115.0 mm (R = 57.5)，贯穿 X ∈ [131.5, 178.5]
    housing = housing.cut(
        _extrude_x_cyl(x_flange0 - 0.5, st_x1 + 0.5, Y_OUT, Z_SHAFT, P6_STATOR_R_IN * 2.0)
    )

    # 6. 挖空电控舱内腔（壁厚 4 mm，底板厚 6 mm，顶部敞开便于免支撑打印与接线）
    cav = (
        cq.Workplane("XY")
        .workplane(offset=6.0)
        .center(0.5 * (con_x0 + con_x1), 0.5 * (con_y0 + con_y1))
        .rect((con_x1 - con_x0) - 8.0, (con_y1 - con_y0) - 8.0)
        .extrude(con_h)
    )
    housing = housing.cut(cav)

    # DC-DC 模块两侧卡槽（内壁凹槽，宽 2.5 mm，深 2.0 mm，X ∈ [142, 174]）
    for sy in (con_y0 + 3.0, con_y1 - 3.0):
        slot = (
            cq.Workplane("XY")
            .workplane(offset=16.0)
            .center(0.5 * (con_x0 + con_x1), sy)
            .rect(32.0, 2.5)
            .extrude(con_h - 14.0)
        )
        housing = housing.cut(slot)

    # 0.28 寸双显电压电流表槽（45.5 × 26.5 mm，位于 -Y 外壁）
    meter_cut = (
        cq.Workplane("XZ")
        .workplane(offset=con_y0 - 1.0)
        .center(0.5 * (con_x0 + con_x1), 44.0)
        .rect(45.5, 26.5)
        .extrude(8.0)
    )
    housing = housing.cut(meter_cut)

    # 三相整流/滤波洞洞板底板 M3 热熔螺母孔 (4 个)
    for mx in (143.0, 173.0):
        for my in (-54.0, -21.0):
            housing = housing.cut(
                cq.Workplane("XY")
                .workplane(offset=2.0)
                .center(mx, my)
                .circle(HEAT_INSERT_M3_DIA / 2.0)
                .extrude(6.0)
            )

    # 舱内过线孔（定子腔 -> 电控舱 Ø10 mm；电控舱 +X 侧输出出线孔 Ø8 mm）
    wire_in = (
        cq.Workplane("XZ")
        .workplane(offset=con_y1 - 6.0)
        .center(X_GEN, 22.0)
        .circle(5.0)
        .extrude(-25.0)
    )
    wire_out = _extrude_x_cyl(con_x1 - 6.0, con_x1 + 1.0, 0.5 * (con_y0 + con_y1), 22.0, 8.0)
    housing = housing.cut(wire_in).cut(wire_out)

    # 7. 周向 9 个径向 Ø10.2 mm 铁芯插槽 (R ∈ [57.5, 65.5])、线轴挡盘让位沉槽 (Ø24.0, R ∈ [55.0, 58.5]) 及外端 M3 锁紧螺钉孔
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
            .circle(3.2 / 2.0)
            .extrude(-(P6_STATOR_R_OUT - r_sock_out + 1.0))
            .rotate((0, 0, 0), (1, 0, 0), ang_deg)
            .translate((X_GEN, Y_OUT, Z_SHAFT))
        )
        housing = housing.cut(bobbin_relief).cut(socket).cut(m3_lock)

    return housing


def build_P7_shift_gate_top_rail() -> cq.Workplane:
    """P7: 顶部浮雕 1-2-3-N 换挡导槽压条（Z ∈ [158, 165]，跨越 X ∈ [36, 112]）。"""
    x0, x1 = 36.0, 112.0
    z_bot = HOUSING_Z[1]  # 158.0
    rail_h = 7.0

    rail = (
        cq.Workplane("XY")
        .workplane(offset=z_bot)
        .center(0.5 * (x0 + x1), Y_ROD)
        .rect(x1 - x0, 36.0)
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

    # 4 角 M3 固定过孔 Ø3.4 mm
    for hx in (x0 + 5.0, x1 - 5.0):
        for hy in (Y_ROD - 13.0, Y_ROD + 13.0):
            rail = rail.cut(
                cq.Workplane("XY")
                .workplane(offset=z_bot - 0.5)
                .center(hx, hy)
                .circle(3.4 / 2.0)
                .extrude(rail_h + 1.0)
            )

    return rail


def build_P8_shift_slider_and_lever(shift_s: float = 0.0) -> cq.Workplane:
    """P8: Ø6 导杆滑块 + Ø5 钢珠弹簧定位腔 + 球头换挡拨杆。"""
    xc = 56.0 + shift_s
    # 滑块主体（X ∈ [xc-10, xc+10], Y ∈ [-13, 13], Z ∈ [139, 154]）
    slider = (
        cq.Workplane("XY")
        .workplane(offset=139.0)
        .center(xc, Y_ROD)
        .rect(20.0, 26.0)
        .extrude(15.0)
    )

    # Ø6.2 mm 导杆滑移孔
    slider = slider.cut(_extrude_x_cyl(xc - 11.0, xc + 11.0, Y_ROD, Z_ROD, ROD_DIA + 0.2))

    # 底部 2×M3 热熔螺母孔（与 M3 拨叉顶缘对齐）
    for hy in (-8.0, 8.0):
        slider = slider.cut(
            cq.Workplane("XY")
            .workplane(offset=138.5)
            .center(xc, hy)
            .circle(HEAT_INSERT_M3_DIA / 2.0)
            .extrude(7.0)
        )

    # Ø5 钢珠弹簧腔（侧向 Ø5.4 mm 盲孔）
    ball_pocket = (
        cq.Workplane("XZ")
        .workplane(offset=Y_ROD + 3.0)
        .center(xc, Z_ROD)
        .circle(5.4 / 2.0)
        .extrude(11.0)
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
    """P9A: 加长人体工学手摇曲柄臂（有效回转半径 110 mm）。"""
    x0 = S_IN_FRONT_X          # -38.0
    thickness = 12.0
    arm_len = 110.0

    # 沿 +Z 方向伸展 110 mm，大头在 (Y_IN, Z_SHAFT)，小头在 (Y_IN, Z_SHAFT + 110)
    hub1 = _extrude_x_cyl(x0, x0 + thickness, Y_IN, Z_SHAFT, 26.0)
    hub2 = _extrude_x_cyl(x0, x0 + thickness, Y_IN, Z_SHAFT + arm_len, 22.0)
    bar = (
        cq.Workplane("YZ")
        .workplane(offset=x0)
        .center(Y_IN, Z_SHAFT + arm_len / 2.0)
        .rect(18.0, arm_len)
        .extrude(thickness)
    )
    arm = hub1.union(bar).union(hub2)
    # 轴孔 Ø10.1 mm 与手柄螺栓孔 Ø8.4 mm
    arm = arm.cut(_extrude_x_cyl(x0 - 1.0, x0 + thickness + 1.0, Y_IN, Z_SHAFT, SHAFT_DIA_STD + 0.1))
    arm = arm.cut(_extrude_x_cyl(x0 - 1.0, x0 + thickness + 1.0, Y_IN, Z_SHAFT + arm_len, 8.4))
    return arm


def build_P9_crank_handle() -> cq.Workplane:
    """P9B: 分体式人体工学自由旋转手柄（Ø24 × 85 mm）。"""
    x_end = S_IN_FRONT_X       # -38.0
    h_len = 85.0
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

    # 3× 双扁方滑移槽测试 8.2 / 8.3 / 8.4 (Ø12.3)
    from cad.gears import make_double_flat_wire

    for idx, flat in enumerate([8.2, 8.3, 8.4]):
        cx = -42.0 + idx * 22.0
        slot = make_double_flat_wire(
            cq.Workplane("XY").workplane(offset=-0.5).center(cx, -14.0),
            S_MID_FLAT_DIA + 0.3,
            flat,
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
    - 12 个向内贯通磁铁槽 (20.4 × 10.3 × 5.2 mm) 及两端限位挡边
    """
    x0, x1 = P14_X
    cage = _extrude_x_cyl(x0, x1, Y_OUT, Z_SHAFT, P14_OD).cut(
        _extrude_x_cyl(x0 - 0.5, x1 + 0.5, Y_OUT, Z_SHAFT, P14_BORE_ID)
    )

    slot_len, slot_w, slot_thick = P14_SLOT_SIZE
    sx0 = X_GEN - slot_len / 2.0
    r_slot_in = 27.5
    r_slot_out = 28.0 + slot_thick  # 33.2 mm，保留 0.6 mm 外挡边

    for i in range(GEN_NUM_POLES):
        ang_deg = i * (360.0 / GEN_NUM_POLES)
        slot = (
            cq.Workplane("YZ")
            .workplane(offset=sx0)
            .center(0.5 * (r_slot_in + r_slot_out), 0.0)
            .rect(r_slot_out - r_slot_in, slot_w)
            .extrude(slot_len)
            .rotate((0, 0, 0), (1, 0, 0), ang_deg)
            .translate((0.0, Y_OUT, Z_SHAFT))
        )
        cage = cage.cut(slot)

    return cage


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
    ):
        # 齿轮类与转子保持架：轴线从全局 +X 转为竖直 +Z（平放打印，精度最高、免支撑）
        s = s.rotate((0, 0, 0), (0, 1, 0), -90.0)
    elif name in (
        "P5_main_housing",
        "P6_stator_housing_and_console",
        "P7_shift_gate_top_rail",
        "P8_shift_slider_and_lever",
        "P10_tolerance_test_jig",
        "P15_coil_bobbin",
        "P16_winding_jig",
    ):
        # 箱体/定子座/滑块/校准卡/线轴/绕线工装：本身底面即朝 -Z，无需翻转
        pass
    elif name in (
        "P9_crank_arm",
        "P9_crank_handle",
        "P11_shift_fork_printed",
        "P12_bearing_plate_front_printed",
        "P13_bearing_plate_rear_printed",
    ):
        # 摇臂、手柄及 P11/P12/P13 平板类零件：绕 Y 轴转 90° 平放（厚度方向沿 Z 轴，免支撑）
        s = s.rotate((0, 0, 0), (0, 1, 0), 90.0)

    bb = s.val().BoundingBox()
    return s.translate((-bb.xmin, -bb.ymin, -bb.zmin))


if __name__ == "__main__":
    all_p = {
        "P1_gear_Z64_input": build_P1_gear_Z64_input(),
        "P2_gear_Z17_stage1": build_P2_gear_Z17_stage1(),
        "P3_triple_sliding_cluster": build_P3_triple_sliding_cluster(0.0),
        "P4_output_gear_cluster": build_P4_output_gear_cluster(),
        "P5_main_housing": build_P5_main_housing(),
        "P6_stator_housing_and_console": build_P6_stator_housing_and_console(),
        "P7_shift_gate_top_rail": build_P7_shift_gate_top_rail(),
        "P8_shift_slider_and_lever": build_P8_shift_slider_and_lever(0.0),
        "P9_crank_arm": build_P9_crank_arm(),
        "P9_crank_handle": build_P9_crank_handle(),
        "P10_tolerance_test_jig": build_P10_tolerance_test_jig(),
        "P11_shift_fork_printed": build_P11_shift_fork_printed(0.0),
        "P12_bearing_plate_front_printed": build_P12_bearing_plate_front_printed(),
        "P13_bearing_plate_rear_printed": build_P13_bearing_plate_rear_printed(),
        "P14_rotor_magnet_cage": build_P14_rotor_magnet_cage(),
        "P15_coil_bobbin": build_P15_coil_bobbin(),
        "P16_winding_jig": build_P16_winding_jig(),
    }
    for k, v in all_p.items():
        bb = orient_for_print(k, v).val().BoundingBox()
        print(f"{k}: valid={v.val().isValid()}, print_bbox=({bb.xlen:.1f}, {bb.ylen:.1f}, {bb.zlen:.1f}) mm")
