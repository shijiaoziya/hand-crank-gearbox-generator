"""
金属加工件与标准参考件三维实体建模 (CadQuery 2.8.0)
包含：
  - M1_intermediate_sliding_shaft (Ø12 双扁方 8.0 mm 阶梯滑移轴)
  - M2_rotor_yoke_flywheel (Ø56×24 + Ø26×6 mm 45钢导磁背铁飞轮)
  - M3_shift_fork (4 mm 厚线切割 U 形拨叉)
  - M4_bearing_plate_front / M4_bearing_plate_rear (4 mm 厚 6061 铝基准板)
  - REF_* 标准参考件（输入/输出光轴、6000-2RS 轴承、Ø6 导杆、亚克力观察窗、12极钕铁硼磁铁、9槽定子铁芯）
所有尺寸直接从 cad.params 导入。
"""

from __future__ import annotations

import cadquery as cq

from cad.gears import make_double_flat_wire, make_single_d_wire
from cad.params import (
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
    BASE_THICKNESS,
    BEARING_6000_ID,
    BEARING_6000_OD,
    BEARING_6000_W,
    BEARING_BORE_AL,
    BEARING_FRONT_X,
    BEARING_REAR_X,
    FORK_INNER_DIA,
    FORK_THICKNESS,
    GEN_NUM_POLES,
    GEN_NUM_SLOTS,
    HOUSING_SIDE_WALL_T,
    HOUSING_X,
    HOUSING_Y,
    HOUSING_Z,
    M1B_ID,
    M1B_OD,
    M1B_X,
    M2_BORE_ACROSS,
    M2_BORE_ID,
    M2_BORE_SINGLE_D_H,
    M2_DRUM_OD,
    M2_DRUM_X,
    MAGNET_LEN,
    MAGNET_R_IN,
    MAGNET_THICK,
    MAGNET_WIDTH,
    MAGNET_X,
    P3_GROOVE_CENTER_S0,
    P7_HOLE_DIA,
    P7_HOLE_XS,
    P7_HOLE_YS,
    P17_PIN_HOLE_DIA,
    P17_PIN_YZ,
    PLATE_FRONT_AL_X,
    PLATE_REAR_AL_X,
    ROD_DIA,
    ROD_SPAN_X,
    S_IN_FRONT_X,
    S_IN_REAR_X,
    S_MID_FLAT_DIA,
    S_MID_FLAT_X,
    S_MID_MID_X,
    S_MID_REAR_DIA,
    S_MID_REAR_SHOULDER_CHAMFER,
    S_MID_ROUND_X,
    S_MID_SINGLE_D_H,
    S_OUT_FLAT_ACROSS,
    S_OUT_FLAT_X,
    S_OUT_FRONT_X,
    S_OUT_REAR_X,
    S_OUT_SINGLE_D_H,
    SHAFT_DIA_STD,
    STATOR_CORE_DIA,
    STATOR_CORE_LEN,
    STATOR_CORE_R_IN,
    X_GEN,
    Y_IN,
    Y_MID,
    Y_OUT,
    Y_ROD,
    Z_ROD,
    Z_SHAFT,
)

# 铝基准板 YZ 包络（内腔 Y ∈ [-152.0, 113.0] 保持不变，侧壁厚 HOUSING_SIDE_WALL_T = 10.0 mm）
PLATE_Y_MIN: float = HOUSING_Y[0] + HOUSING_SIDE_WALL_T   # -152.0
PLATE_Y_MAX: float = HOUSING_Y[1] - HOUSING_SIDE_WALL_T   # +113.0
PLATE_Z_MIN: float = BASE_THICKNESS       # 8.0
PLATE_Z_MAX: float = HOUSING_Z[1] - 6.0   # 152.0

# 铝板 M4 紧固孔坐标 (Y, Z)
PLATE_M4_HOLES_YZ: list[tuple[float, float]] = [
    (PLATE_Y_MIN + 10.0, PLATE_Z_MIN + 10.0),
    (PLATE_Y_MIN + 10.0, PLATE_Z_MAX - 10.0),
    (-40.0, PLATE_Z_MIN + 10.0),
    (-40.0, PLATE_Z_MAX - 10.0),
    (35.0, PLATE_Z_MIN + 10.0),
    (35.0, PLATE_Z_MAX - 10.0),
    (PLATE_Y_MAX - 10.0, PLATE_Z_MIN + 10.0),
    (PLATE_Y_MAX - 10.0, PLATE_Z_MAX - 10.0),
]


def _extrude_x_cylinder(x0: float, x1: float, y: float, z: float, dia: float) -> cq.Workplane:
    return (
        cq.Workplane("YZ")
        .workplane(offset=x0)
        .center(y, z)
        .circle(dia / 2.0)
        .extrude(x1 - x0)
    )


def build_M1_intermediate_sliding_shaft() -> cq.Workplane:
    """M1: 4段阶梯无槽滑移轴（前端Ø10[-8,24] + 中左纯圆Ø16[24,58] + 中右单D Ø16/14[58,119.5] + 后端Ø10[119.5,128]），右台肩1.2×45°倒角。"""
    x_front = BEARING_FRONT_X[0]     # -8.0
    x_rear = BEARING_REAR_X[1]       # 128.0
    round_x0, round_x1 = S_MID_ROUND_X  # (24.0, 58.0)
    flat_x0, flat_x1 = S_MID_FLAT_X     # (58.0, 119.5)

    # 1. 前端 Ø10.0 轴段 [-8.0, 24.0] (32.00 mm)
    front_seg = _extrude_x_cylinder(x_front, round_x0, Y_MID, Z_SHAFT, SHAFT_DIA_STD)
    # 2. 中左纯圆 Ø16.0 轴段 [24.0, 58.0] (34.00 mm)
    round_seg = _extrude_x_cylinder(round_x0, round_x1, Y_MID, Z_SHAFT, S_MID_FLAT_DIA)
    # 3. 中右单 D Ø16.0 / 14.0 滑移段 [58.0, 119.5] (61.50 mm)
    flat_local = make_single_d_wire(
        cq.Workplane("XY"), S_MID_FLAT_DIA, S_MID_SINGLE_D_H
    ).extrude(flat_x1 - flat_x0)
    flat_seg = (
        flat_local.rotate((0, 0, 0), (0, 1, 0), 90.0)
        .translate((flat_x0, Y_MID, Z_SHAFT))
    )
    # 4. 后端 Ø10.0 轴段 [119.5, 128.0] (8.50 mm，直接进后 6000-2RS 轴承)
    rear_seg = _extrude_x_cylinder(flat_x1, x_rear, Y_MID, Z_SHAFT, S_MID_REAR_DIA)

    shaft = front_seg.union(round_seg).union(flat_seg).union(rear_seg)

    # 5. 右端 Ø16 台肩 X=119.5 倒角 1.2×45°（锥形切除环：X∈[118.3, 119.5] 将 Ø16 缩至 Ø13.6，避开单 D 棱边 OCC chamfer 失败）
    ch = S_MID_REAR_SHOULDER_CHAMFER
    r_mid = S_MID_FLAT_DIA / 2.0
    pad = 0.1
    x_a = flat_x1 - ch - pad
    x_b = flat_x1 + pad
    ring_outer = _extrude_x_cylinder(x_a, x_b, Y_MID, Z_SHAFT, S_MID_FLAT_DIA + 3.0)
    cone_inner = (
        cq.Workplane("YZ")
        .workplane(offset=x_a)
        .center(Y_MID, Z_SHAFT)
        .circle(r_mid + pad)
        .workplane(offset=x_b - x_a)
        .circle(r_mid - ch - pad)
        .loft()
    )
    shaft = shaft.cut(ring_outer.cut(cone_inner))

    return shaft


def build_M1B_rear_bushing() -> cq.Workplane:
    """M1B: M1 后端过渡衬套（Ø8.05 内孔 / Ø10.00 外圆 / 长 12.0 mm，X ∈ [116.0, 128.0]，配合后 6000-2RS 轴承）。"""
    x0, x1 = M1B_X
    outer = _extrude_x_cylinder(x0, x1, Y_MID, Z_SHAFT, M1B_OD)
    bore = _extrude_x_cylinder(x0 - 0.5, x1 + 0.5, Y_MID, Z_SHAFT, M1B_ID)
    return outer.cut(bore)


def build_M2_rotor_yoke_flywheel() -> cq.Workplane:
    """M2: 45 钢导磁背铁飞轮（纯圆柱 Ø56.00×24.00 mm + 线切割单 D 孔 Ø10.05/8.55，双端倒角 0.5×45°）。"""
    dr_x0, dr_x1 = M2_DRUM_X

    # 纯圆柱 Ø56.00 × 24.00 mm，双端外缘 0.5×45° 倒角（无台肩、无 M4 顶丝孔）
    fw = _extrude_x_cylinder(dr_x0, dr_x1, Y_OUT, Z_SHAFT, M2_DRUM_OD)
    fw = fw.faces("<X or >X").edges().chamfer(0.5)

    # 线切割贯穿中心单 D 孔（Ø10.05 / 8.55）
    bore_local = make_single_d_wire(
        cq.Workplane("XY"), M2_BORE_ID, M2_BORE_SINGLE_D_H
    ).extrude((dr_x1 - dr_x0) + 2.0)
    bore = (
        bore_local.rotate((0, 0, 0), (0, 1, 0), 90.0)
        .translate((dr_x0 - 1.0, Y_OUT, Z_SHAFT))
    )
    fw = fw.cut(bore)

    return fw


build_M2_inertia_flywheel = build_M2_rotor_yoke_flywheel


def build_M3_shift_fork(shift_s: float = 0.0) -> cq.Workplane:
    """
    M3: 4 mm 厚线切割 U 形拨叉。
    - 叉口内径 Ø38 mm，配合 P3 Ø36×16 mm 腰槽。
    - 随换挡位移 shift_s 沿 +X 移动，中心 X = P3_GROOVE_CENTER_S0 + shift_s。
    """
    x_center = P3_GROOVE_CENTER_S0 + shift_s
    x0 = x_center - FORK_THICKNESS / 2.0
    r_in = FORK_INNER_DIA / 2.0   # 19.0
    r_out = 26.0                  # 外圆半径 26，确保 Y ∈ [-26, 26]，与 P4 (Y=70, R_max=37 -> Y>=33) 保留 7 mm 间隙

    # 在 YZ 平面绘制实体：先画 U 形半环 + 上方连杆 + 顶部滑块安装凸缘
    # U 形外轮廓（从 Y=-26, Z=76 向上至 Z=82 半圆，或用整圆减去下方矩形开口）
    ring_outer = (
        cq.Workplane("YZ")
        .workplane(offset=x0)
        .center(Y_MID, Z_SHAFT)
        .circle(r_out)
        .extrude(FORK_THICKNESS)
    )
    # 减去下半圆以下矩形，使 U 形向 -Z 开口
    bottom_cut = (
        cq.Workplane("YZ")
        .workplane(offset=x0 - 0.5)
        .center(Y_MID, Z_SHAFT - r_out / 2.0 - 2.0)
        .rect(2.0 * r_out + 4.0, r_out + 4.0)
        .extrude(FORK_THICKNESS + 1.0)
    )
    # 再加上两臂向下延伸 4 mm 包住腰槽中心线（Z ∈ [78, 82]）
    arms = (
        cq.Workplane("YZ")
        .workplane(offset=x0)
        .center(Y_MID, Z_SHAFT - 2.0)
        .rect(2.0 * r_out, 4.0)
        .extrude(FORK_THICKNESS)
    )
    u_base = ring_outer.cut(bottom_cut).union(arms)

    # 切出 Ø38 叉口与向下直槽开口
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

    # 上方连接颈（Z ∈ [100, 134]，Y ∈ [-8, 8]）
    neck = (
        cq.Workplane("YZ")
        .workplane(offset=x0)
        .center(Y_MID, 117.0)
        .rect(16.0, 34.0)
        .extrude(FORK_THICKNESS)
    )
    # 顶部滑块安装耳片（Z ∈ [132, 139]，Y ∈ [-13, 13]，留足至 Z_ROD=145 的间隙）
    top_flange = (
        cq.Workplane("YZ")
        .workplane(offset=x0)
        .center(Y_MID, 135.5)
        .rect(26.0, 7.0)
        .extrude(FORK_THICKNESS)
    )
    fork = u_fork.union(neck).union(top_flange)

    # 顶部 2×M3 安装过孔 Ø3.2 mm (Y = ±8.0, Z = 135.5)
    for hy in (-8.0, 8.0):
        hole = (
            cq.Workplane("YZ")
            .workplane(offset=x0 - 0.5)
            .center(hy, 135.5)
            .circle(3.2 / 2.0)
            .extrude(FORK_THICKNESS + 1.0)
        )
        fork = fork.cut(hole)

    return fork


def _build_bearing_plate(x_span: tuple[float, float]) -> cq.Workplane:
    """构建 4 mm 厚 6061 铝基准板（M4A / M4B 共用参数化模板）。"""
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

    # 三个 6000 轴承镗孔 Ø26.00
    for y_ax in (Y_IN, Y_MID, Y_OUT):
        bore = _extrude_x_cylinder(x0 - 0.5, x1 + 0.5, y_ax, Z_SHAFT, BEARING_BORE_AL)
        plate = plate.cut(bore)

    # Ø6 换挡导杆孔 (Ø6.05 滑配)
    rod_hole = _extrude_x_cylinder(x0 - 0.5, x1 + 0.5, Y_ROD, Z_ROD, ROD_DIA + 0.05)
    plate = plate.cut(rod_hole)

    # P17 定位条 Ø4.2 mm 定位销孔 (Y = 18.0, Z = 145.0)
    p17_hole = _extrude_x_cylinder(x0 - 0.5, x1 + 0.5, P17_PIN_YZ[0], P17_PIN_YZ[1], P17_PIN_HOLE_DIA)
    plate = plate.cut(p17_hole)

    # M4 紧固过孔 Ø4.3 mm
    for hy, hz in PLATE_M4_HOLES_YZ:
        mh = _extrude_x_cylinder(x0 - 0.5, x1 + 0.5, hy, hz, 4.3)
        plate = plate.cut(mh)

    return plate


def build_M4_bearing_plate_front() -> cq.Workplane:
    return _build_bearing_plate(PLATE_FRONT_AL_X)


def build_M4_bearing_plate_rear() -> cq.Workplane:
    return _build_bearing_plate(PLATE_REAR_AL_X)


# ==============================================================================
# 标准参考件 (REF_*)
# ==============================================================================

def build_REF_input_shaft() -> cq.Workplane:
    return _extrude_x_cylinder(S_IN_FRONT_X, S_IN_REAR_X, Y_IN, Z_SHAFT, SHAFT_DIA_STD)


def build_REF_output_shaft() -> cq.Workplane:
    """REF_output_shaft: 前端纯圆段 [-10.0, 146.0] Ø10.0 + 后端单 D 铣扁段 [146.0, 188.0] Ø10.0/8.50。"""
    flat_x0, flat_x1 = S_OUT_FLAT_X
    front_seg = _extrude_x_cylinder(S_OUT_FRONT_X, flat_x0, Y_OUT, Z_SHAFT, SHAFT_DIA_STD)
    flat_local = make_single_d_wire(
        cq.Workplane("XY"), SHAFT_DIA_STD, S_OUT_SINGLE_D_H
    ).extrude(flat_x1 - flat_x0)
    flat_seg = (
        flat_local.rotate((0, 0, 0), (0, 1, 0), 90.0)
        .translate((flat_x0, Y_OUT, Z_SHAFT))
    )
    return front_seg.union(flat_seg)


def build_REF_shift_rod() -> cq.Workplane:
    return _extrude_x_cylinder(ROD_SPAN_X[0], ROD_SPAN_X[1], Y_ROD, Z_ROD, ROD_DIA)


def build_REF_bearings() -> cq.Workplane:
    """生成 6 颗 6000-2RS 深沟球轴承（组合实体，仅用于装配干涉校验与渲染）。"""
    solids: list[cq.Workplane] = []
    for x0, x1 in (BEARING_FRONT_X, BEARING_REAR_X):
        for y_ax in (Y_IN, Y_MID, Y_OUT):
            ring = _extrude_x_cylinder(x0, x1, y_ax, Z_SHAFT, BEARING_6000_OD).cut(
                _extrude_x_cylinder(x0 - 0.2, x1 + 0.2, y_ax, Z_SHAFT, BEARING_6000_ID)
            )
            solids.append(ring)
    combined = solids[0]
    for s in solids[1:]:
        combined = combined.union(s)
    return combined


def build_REF_acrylic_lid() -> cq.Workplane:
    """顶部透明亚克力全景盖板 144 × 279 × 3 mm（X ∈ [-12, 132], Y ∈ [-159, 120], Z ∈ [155, 158]）。"""
    x_center = 0.5 * (HOUSING_X[0] + HOUSING_X[1])  # 60.0
    y_center = -19.5  # 0.5 * (-159.0 + 120.0)
    z_bot = HOUSING_Z[1] - ACRYLIC_THICK            # 155.0

    lid = (
        cq.Workplane("XY")
        .workplane(offset=z_bot)
        .center(x_center, y_center)
        .rect(ACRYLIC_TOP_W, ACRYLIC_TOP_L)
        .extrude(ACRYLIC_THICK)
    )
    # 4 角 Ø3.4 mm 固定孔 (X ∈ {-8.0, 128.0}, Y ∈ {-135.0, +96.0})
    for hx in ACRYLIC_TOP_CORNER_XS:
        for hy in ACRYLIC_TOP_CORNER_YS:
            hole = (
                cq.Workplane("XY")
                .workplane(offset=z_bot - 0.5)
                .center(hx, hy)
                .circle(ACRYLIC_HOLE_DIA / 2.0)
                .extrude(ACRYLIC_THICK + 1.0)
            )
            lid = lid.cut(hole)

    # 换挡长腰槽：X ∈ [52.5, 98.5], Y = 0.0, 槽宽 8.0 mm（两端 Ø8 半圆弧，覆盖 1/2/3/N 四挡行程）
    slot_x0, slot_x1 = 52.5, 98.5
    slot_w = 8.0
    slot_r = slot_w / 2.0
    slot_rect = (
        cq.Workplane("XY")
        .workplane(offset=z_bot - 0.5)
        .center(0.5 * (slot_x0 + slot_x1), Y_ROD)
        .rect((slot_x1 - slot_x0) - slot_w, slot_w)
        .extrude(ACRYLIC_THICK + 1.0)
    )
    slot_end1 = (
        cq.Workplane("XY")
        .workplane(offset=z_bot - 0.5)
        .center(slot_x0 + slot_r, Y_ROD)
        .circle(slot_r)
        .extrude(ACRYLIC_THICK + 1.0)
    )
    slot_end2 = (
        cq.Workplane("XY")
        .workplane(offset=z_bot - 0.5)
        .center(slot_x1 - slot_r, Y_ROD)
        .circle(slot_r)
        .extrude(ACRYLIC_THICK + 1.0)
    )
    lid = lid.cut(slot_rect).cut(slot_end1).cut(slot_end2)

    # 与 P7 压条紧固螺丝完全对齐的 4 × Ø3.4 mm 过孔 (X ∈ {41.0, 107.0}, Y ∈ {-13.0, +13.0})
    for hx in P7_HOLE_XS:
        for hy in P7_HOLE_YS:
            p7_hole = (
                cq.Workplane("XY")
                .workplane(offset=z_bot - 0.5)
                .center(hx, hy)
                .circle(P7_HOLE_DIA / 2.0)
                .extrude(ACRYLIC_THICK + 1.0)
            )
            lid = lid.cut(p7_hole)

    return lid


def _build_REF_acrylic_side(y_start: float) -> cq.Workplane:
    """左/右侧透明亚克力全景侧板 144 × 155 × 3 mm（X ∈ [-12, 132], Z ∈ [0, 155]）。"""
    x_center = 0.5 * (HOUSING_X[0] + HOUSING_X[1])  # 60.0
    z_center = 0.5 * ACRYLIC_SIDE_H                  # 77.5
    panel = (
        cq.Workplane("XZ")
        .workplane(offset=-y_start)
        .center(x_center, z_center)
        .rect(ACRYLIC_SIDE_L, ACRYLIC_SIDE_H)
        .extrude(-ACRYLIC_THICK)
    )
    for hx, hz in ACRYLIC_SIDE_HOLES_XZ:
        hole = (
            cq.Workplane("XZ")
            .workplane(offset=-(y_start - 0.5))
            .center(hx, hz)
            .circle(ACRYLIC_HOLE_DIA / 2.0)
            .extrude(-(ACRYLIC_THICK + 1.0))
        )
        panel = panel.cut(hole)
    return panel


def build_REF_acrylic_left() -> cq.Workplane:
    """左侧透明亚克力全景侧板 (Y ∈ [-162.0, -159.0])。"""
    return _build_REF_acrylic_side(HOUSING_Y[0])


def build_REF_acrylic_right() -> cq.Workplane:
    """右侧透明亚克力全景侧板 (Y ∈ [120.0, 123.0])。"""
    return _build_REF_acrylic_side(HOUSING_Y[1] - ACRYLIC_THICK)


def build_REF_magnets() -> cq.Workplane:
    """12 块 20 × 10 × 5 mm 钕铁硼强磁（轴向 X ∈ [148, 168]，径向 R ∈ [28, 33]，周向每 30° 均布）。"""
    mx0 = MAGNET_X[0]
    solids: list[cq.Shape] = []
    for i in range(GEN_NUM_POLES):
        ang_deg = i * (360.0 / GEN_NUM_POLES)
        mag = (
            cq.Workplane("YZ")
            .workplane(offset=mx0)
            .center(MAGNET_R_IN + MAGNET_THICK / 2.0, 0.0)
            .rect(MAGNET_THICK, MAGNET_WIDTH)
            .extrude(MAGNET_LEN)
            .rotate((0, 0, 0), (1, 0, 0), ang_deg)
            .translate((0.0, Y_OUT, Z_SHAFT))
        )
        solids.append(mag.val())
    comp = cq.Compound.makeCompound(solids)
    return cq.Workplane("XY").newObject([comp])


def build_REF_stator_cores() -> cq.Workplane:
    """9 根 Ø10 × 30 mm 铁芯圆柱销（轴向中心 X_GEN = 158.0，径向 R ∈ [35.5, 65.5]，周向每 40° 均布）。"""
    solids: list[cq.Shape] = []
    for i in range(GEN_NUM_SLOTS):
        ang_deg = i * (360.0 / GEN_NUM_SLOTS)
        core = (
            cq.Workplane("XZ")
            .workplane(offset=-STATOR_CORE_R_IN)
            .center(0.0, 0.0)
            .circle(STATOR_CORE_DIA / 2.0)
            .extrude(-STATOR_CORE_LEN)
            .rotate((0, 0, 0), (1, 0, 0), ang_deg)
            .translate((X_GEN, Y_OUT, Z_SHAFT))
        )
        solids.append(core.val())
    comp = cq.Compound.makeCompound(solids)
    return cq.Workplane("XY").newObject([comp])


if __name__ == "__main__":
    parts = {
        "M1": build_M1_intermediate_sliding_shaft(),
        "M1B": build_M1B_rear_bushing(),
        "M2": build_M2_rotor_yoke_flywheel(),
        "M3": build_M3_shift_fork(0.0),
        "M4_front": build_M4_bearing_plate_front(),
        "M4_rear": build_M4_bearing_plate_rear(),
        "REF_bearings": build_REF_bearings(),
        "REF_acrylic": build_REF_acrylic_lid(),
        "REF_magnets": build_REF_magnets(),
        "REF_stator_cores": build_REF_stator_cores(),
    }
    for k, v in parts.items():
        print(f"{k}: valid={v.val().isValid()}, vol={v.val().Volume():.1f} mm^3")
