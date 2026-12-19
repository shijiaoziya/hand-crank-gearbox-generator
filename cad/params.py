"""
手摇两级变速发电机箱体 —— 统一参数真源 (Single Source of Truth)
定案日期：2026-12-13
# 2026-12-18 v1.4.0 三面透明亚克力全景箱体 + 全机可装配性终极修复
坐标系：全局右手坐标系，单位 mm
  - X 轴：轴向（由曲柄输入端指向发电机输出端；X=0.0 为箱体内腔前基准面）
  - Y 轴：水平横向（三轴水平一字布置：输入轴 Y=-81.0，中间轴 Y=0.0，输出轴 Y=+70.0）
  - Z 轴：竖直高度（箱体底面 Z=0.0，三轴轴心高度 Z_shaft=82.0）
"""

from __future__ import annotations

# ==============================================================================
# 1. 全局基准与坐标轴向布局 (mm)
# ==============================================================================
L_INNER: float = 120.0               # 箱体内腔净跨度 X ∈ [0.0, 120.0]

# 前后铝基准板 (M4A / M4B) 与 3D 打印端壁
WALL_FRONT_3DP_X: tuple[float, float] = (-12.0, -4.0)   # 前 3D 打印壁（含前端 Ø22 挡边）
PLATE_FRONT_AL_X: tuple[float, float] = (-4.0, 0.0)     # 前铝基准板 M4A
PLATE_REAR_AL_X: tuple[float, float] = (120.0, 124.0)   # 后铝基准板 M4B
WALL_REAR_3DP_X: tuple[float, float] = (124.0, 132.0)   # 后 3D 打印壁

# 6000-2RS 深沟球轴承参数 (ID=10, OD=26, W=8)
BEARING_6000_ID: float = 10.0
BEARING_6000_OD: float = 26.0
BEARING_6000_W: float = 8.0
BEARING_FRONT_X: tuple[float, float] = (-8.0, 0.0)      # 前轴承安装区间（跨前铝板与前3DP壁）
BEARING_REAR_X: tuple[float, float] = (120.0, 128.0)    # 后轴承安装区间（跨后铝板与后3DP壁）
BEARING_BORE_3DP: float = 26.15                         # 3D 打印轴承座孔基准（含打印补偿）
BEARING_OD_PRINT: float = BEARING_BORE_3DP              # 3D 打印 6000-2RS 轴承座孔别名
BEARING_BORE_AL: float = 26.00                          # 铝板 CNC/镗孔基准（过渡配合）
FRONT_FLANGE_OD: float = 22.0                           # 前端防尘挡边外径

# ==============================================================================
# 2. 三轴空间定位与轴系零件 (mm)
# ==============================================================================
BASE_THICKNESS: float = 8.0          # 底座底板厚度 Z ∈ [0.0, 8.0]
Z_SHAFT: float = 82.0                # 三轴统一中心高度

# Y 轴坐标（水平一字布置，间距即为两级齿轮中心距 a1=81.0, a2=70.0）
Y_IN: float = -81.0                  # 输入轴 S_in
Y_MID: float = 0.0                   # 中间滑移轴 S_mid
Y_OUT: float = 70.0                  # 输出轴 S_out

SHAFT_DIA_STD: float = 10.0          # 输入/输出/轴承位标准轴径 Ø10

# 输入轴 S_in
S_IN_FRONT_X: float = -38.0          # 前端伸出至 X=-38.0 装手摇曲柄
S_IN_REAR_X: float = 128.0

# 中间滑移轴 S_mid（金属件 M1）
# 2026-12-17 v1.2.2 车间工艺优化（中左纯圆+中右铣扁+后端Ø10直进轴承，取消M1B/P18）
# 2026-12-17 v1.3.1 M1与P3改单D型（轴14.00/孔14.30）免翻面易铣削
# 2026-12-19 v1.4.1 M1取消两道3.2mm槽、单D延段至61.50mm、右肩1.2×45°倒角
S_MID_FLAT_DIA: float = 16.0         # 中间段外圆 Ø16.0 mm
S_MID_SINGLE_D_H: float = 14.0       # Ø16.00 单面铣平 2.00 mm，平面到对侧圆底总高 14.00 (0/-0.05) mm
S_MID_FLAT_ACROSS: float = S_MID_SINGLE_D_H  # 兼容别名
S_MID_MID_X: tuple[float, float] = (24.0, 119.5)        # 中间 Ø16 总区间（中左 34 + 中右 61.5 = 95.5 mm）
S_MID_ROUND_X: tuple[float, float] = (24.0, 58.0)       # 中左 34.0 mm 纯圆段，不铣扁
S_MID_FLAT_X: tuple[float, float] = (58.0, 119.5)       # 中右 61.5 mm 局部单 D 段，右端开口直进刀
S_MID_REAR_DIA: float = 10.0         # 后端恢复 Ø10 (8.50 mm, X∈[119.5,128.0]) 直接进后 6000-2RS 轴承
S_MID_REAR_SHOULDER_CHAMFER: float = 1.2                # 右端 Ø16 台肩 X=119.5 倒角 1.2×45°（端面缩至 Ø13.6 < Ø14.8 内圈）
S_MID_GROOVE_X0S: tuple[float, ...] = ()                # v1.4.1 取消切槽
S_MID_GROOVE_W: float = 3.2          # deprecated in v1.4.1（兼容常量，避免外部导入报错）
S_MID_GROOVE_DIA: float = 9.0        # deprecated in v1.4.1（兼容常量，避免外部导入报错）
P3_BORE_DIA: float = 16.3            # 滑移齿轮内孔外圆 Ø16.3 mm
P3_BORE_SINGLE_D_H: float = 14.3     # 单 D 孔总高 14.30 mm（平边距圆心 6.15 mm > Ø10 半径 5.00 mm，无阻滑入）
P3_BORE_ACROSS: float = P3_BORE_SINGLE_D_H  # 兼容别名
P3_FLAT_BORE_LEN: float = 12.0       # 仅 P3 后端 12 mm 为单 D 孔，前端 37 mm 为 Ø16.3 纯圆孔

# M1B 后端过渡衬套（金属件）与 P18（3D打印备用衬套） # deprecated in v1.2.2
M1B_X: tuple[float, float] = (116.0, 128.0)             # deprecated in v1.2.2
M1B_ID: float = 8.05                                    # deprecated in v1.2.2
M1B_OD: float = 10.00                                   # deprecated in v1.2.2
P18_ID: float = 8.15                                    # deprecated in v1.2.2
P18_OD: float = 10.05                                   # deprecated in v1.2.2

# 输出轴 S_out 及后端自制 12 极 9 槽三相径向磁通发电机
# 2026-12-17 v1.3.1 老师建议：M2 取消台肩改线切割单D孔（孔8.55）+ S_out 后端二次单面铣扁（轴8.50），便于铣床单面加工
X_GEN: float = 158.0                 # 发电机磁路轴向中心
S_OUT_FRONT_X: float = -10.0         # 输出轴前端基准
S_OUT_REAR_X: float = 188.0          # 输出轴后端伸出至 X=188.0（总长 198.0 mm，悬臂承载转子，无需联轴器）
S_OUT_LEN: float = 198.0
S_OUT_FLAT_X: tuple[float, float] = (146.0, 188.0)      # 右端 42.0 mm 单面铣扁，右端开口直进刀
S_OUT_SINGLE_D_H: float = 8.50                          # Ø10.00 单面铣平 1.50 mm，平面到对侧圆底总高 8.50 (0/-0.05) mm
S_OUT_FLAT_ACROSS: float = S_OUT_SINGLE_D_H             # 兼容别名

# M2_rotor_yoke_flywheel（45 钢导磁背铁飞轮 — 纯圆柱 Ø56×24 + 线切割单 D 孔）
M2_DRUM_X: tuple[float, float] = (146.0, 170.0)         # 导磁背铁鼓（长 24.0 mm）
M2_DRUM_OD: float = 56.0                                # 外径 Ø56.0 mm (R = 28.0 mm)
M2_DRUM_W: float = 24.0
M2_BORE_ID: float = 10.05                               # 线切割单 D 孔圆弧直径 Ø10.05 (+0.03/0)
M2_BORE_SINGLE_D_H: float = 8.55                        # 线切割单 D 孔平边到对侧圆底总高 8.55 (+0.03/0)
M2_BORE_ACROSS: float = M2_BORE_SINGLE_D_H              # 兼容别名
M2_WIRE_START_HOLE_DIA: float = 5.0                     # 先钻 Ø5.0~6.0 穿丝孔
FLYWHEEL_DENSITY_KG_M3: float = 7850.0                  # 45 钢密度

# 旧 M2 台肩与顶丝参数 # deprecated in v1.3.1
M2_SHOULDER_X: tuple[float, float] = (136.0, 146.0)     # deprecated in v1.3.1
M2_SHOULDER_OD: float = 26.0                            # deprecated in v1.3.1
M2_SETSCREW_X: float = 141.0                            # deprecated in v1.3.1
M2_SETSCREW_COUNT: int = 2                              # deprecated in v1.3.1

# REF_magnets（12 块现货 20 × 10 × 5 mm 钕铁硼强磁，每 30° 一块）
GEN_NUM_POLES: int = 12
GEN_POLE_PAIRS: int = 6
MAGNET_X: tuple[float, float] = (148.0, 168.0)          # 轴向长 20.0 mm
MAGNET_LEN: float = 20.0
MAGNET_WIDTH: float = 10.0                              # 切向宽 10.0 mm
MAGNET_THICK: float = 5.0                               # 径向厚 5.0 mm
MAGNET_R_IN: float = 28.0
MAGNET_R_OUT: float = 33.0

# P14_rotor_magnet_cage（3D 打印 12 极转子磁铁保持架）与 P14B_magnet_retainer_cap（后端压盖圆环）
P14_X: tuple[float, float] = (146.0, 170.0)
P14_BORE_ID: float = 56.3                               # 套在 M2 外圆（留 0.15 mm 单边装配间隙）
P14_OD: float = 67.6                                    # 外径 Ø67.6 mm (R = 33.8 mm)
P14_SLOT_SIZE: tuple[float, float, float] = (20.4, 10.3, 5.2)  # 12 个后端开口轴向滑槽
P14_END_RIM_W: float = 2.0                              # 前端 2 mm 限位挡边
P14B_X: tuple[float, float] = (170.2, 172.7)            # 后端压盖圆环（厚 2.5 mm）
P14B_ID: float = 12.0                                   # 内孔 Ø12.0 mm（避让 Ø10 输出轴）
P14B_HOLE_R: float = 30.8                               # 3 × M3 压盖螺钉分布半径 R=30.8 mm
P14B_HOLE_ANGLES: tuple[float, float, float] = (15.0, 135.0, 255.0)

# REF_stator_cores（9 根现货 Ø10 × 30 mm 45 钢/碳钢圆柱销铁芯，每 40° 一根）
GEN_NUM_SLOTS: int = 9
STATOR_CORE_DIA: float = 10.0
STATOR_CORE_LEN: float = 30.0
STATOR_CORE_R_IN: float = 35.5                          # 距转子外径 R=33.8 留 1.7 mm 径向气隙
STATOR_CORE_R_OUT: float = 65.5
AIR_GAP_RADIAL: float = 1.7

# P15_coil_bobbin（3D 打印工字绕线骨架，需打印 9 个）
BOBBIN_BORE_ID: float = 10.3
BOBBIN_R_SPAN: tuple[float, float] = (37.0, 57.0)       # 径向长度 20.0 mm
BOBBIN_LEN: float = 20.0
BOBBIN_BARREL_OD: float = 12.8
BOBBIN_FLANGE_OD: float = 23.0
BOBBIN_FLANGE_T: float = 1.5
BOBBIN_WINDOW_W: float = 17.0                           # 绕线窗宽 17.0 mm
BOBBIN_WINDOW_D: float = 5.1                            # 绕线窗深 5.1 mm

# P6A_stator_ring 与 P6B_electronics_console（分体式定子外环 + 独立电控数显盒）
# 2026-12-18 v1.4.0: P6A 4 外露安装耳避开定子大环/底脚/P13孔；P6B 加大以平放 5×7cm 洞洞板并留 4.0mm 净空
P6A_X: tuple[float, float] = (132.0, 178.0)
P6A_Y: tuple[float, float] = (-8.0, 120.0)
P6A_Z: tuple[float, float] = (0.0, 155.0)
P6A_FLANGE_HOLES_YZ: list[tuple[float, float]] = [
    (-2.0, 14.0),
    (-2.0, 148.0),
    (114.0, 14.0),
    (114.0, 148.0),
]  # 距定子圆心 R = 79.3 ~ 99.0 mm >> 72.0 mm，100% 避开定子大环、底脚和 P13 孔

P6_STATOR_X: tuple[float, float] = (138.0, 178.0)
P6_STATOR_R_IN: float = 57.5
P6_STATOR_R_OUT: float = 72.0                           # Ø144.0 mm，实壁厚 6.5 mm，底部延伸支撑脚至 Z = 0.0
P6_CORE_SOCKET_DIA: float = 10.2                        # 9 个径向 Ø10.2 mm 铁芯插槽 (R ∈ [57.5, 65.5]，配 M3 热熔锁紧孔)
P6_CORE_SOCKET_R: tuple[float, float] = (57.5, 65.5)

P6B_X: tuple[float, float] = (132.0, 212.0)             # 外 80 / 内 70 mm
P6B_Y: tuple[float, float] = (-102.0, -12.0)            # 外 90 / 内 82 mm，距 P6A 法兰 (-8.0) 留 4.0 mm 净空
P6B_Z: tuple[float, float] = (0.0, 82.0)                # 外 82 / 内 76 mm
P6B_MOUNT_HOLES_YZ: list[tuple[float, float]] = [
    (-90.0, 18.0),
    (-90.0, 68.0),
    (-24.0, 18.0),
    (-24.0, 68.0),
]  # 前壁 4×Ø4.4 mm M4 过孔，对应 P5C 后壁 4×Ø5.6×6.5 mm 热熔孔
P6_CONSOLE_Y: tuple[float, float] = P6B_Y
P6_CONSOLE_X: tuple[float, float] = P6B_X

# P19_M1_groove_spacers（v1.4.1 通用前端轴承隔套 × 2，分别位于 Y_IN 与 Y_MID 的 X ∈ [0.05, 5.95]）
P19_ID: float = 10.2
P19_OD: float = 13.6
P19_THICK: float = 5.9

# P16_winding_jig（绕线工装）
P16_CHUCK_DIA: float = 8.0                              # Ø8 mm 夹柄
P16_MANDREL_DIA: float = 10.0                           # Ø10.0 mm 芯轴 + 快拆挡片

# ==============================================================================
# 3. 齿轮啮合与几何参数 (mm)
# ==============================================================================
MODULE: float = 2.0                  # 模数 m = 2.0 mm
ALPHA_DEG: float = 20.0              # 标准压力角 20°
HA_STAR: float = 1.0                 # 齿顶高系数
C_STAR: float = 0.25                 # 顶隙系数
BACKLASH_PER_TOOTH: float = 0.18     # 3D 打印单边齿侧隙减薄量（分度圆齿厚减薄 0.18 mm）

# 一级定轴常啮合：Z1=64 → Z2=17
A1: float = 81.0                     # 一级中心距
B1: float = 10.0                     # 一级齿宽
X1_CENTER: float = 11.0              # 轴向中心 X ∈ [6.0, 16.0]
Z1: int = 64                         # 输入轴主动大齿轮
Z2: int = 17                         # 中间轴从动小齿轮

# 二级三联滑移变速：P3 [35, 46, 53] ↔ P4 [35, 24, 17]
A2: float = 70.0                     # 二级中心距
B2: float = 10.0                     # 二级单联齿宽

# 三联滑移齿轮 P3（在 s=0 即 1 挡位置时）
P3_TEETH: list[int] = [35, 46, 53]
P3_CENTERS_S0: list[float] = [30.0, 43.0, 69.0]         # 占 [25.0, 74.0]，总宽 49.0 mm
P3_GROOVE_X_S0: tuple[float, float] = (48.0, 64.0)      # 16.0 mm 宽拨叉腰槽，中心 X=56.0
P3_GROOVE_CENTER_S0: float = 56.0
P3_GROOVE_DIA: float = 36.0          # 腰槽颈径 Ø36 mm

# 输出轴固定三联齿轮 P4
P4_TEETH: list[int] = [35, 24, 17]
P4_CENTERS: list[float] = [30.0, 56.0, 95.0]            # 占 [25.0, 100.0]

# 四挡换挡行程（相对 s=0 向 +X 方向滑移）
SHIFT_POSITIONS: dict[str, float] = {
    "1": 0.0,
    "2": 13.0,
    "3": 26.0,
    "N": 39.0,
}

# ==============================================================================
# 4. 换挡机构、壳体包络与标准紧固件接口 (mm)
# ==============================================================================
Y_ROD: float = 0.0                   # Ø6 换挡导杆 Y 坐标
Z_ROD: float = 145.0                 # Ø6 换挡导杆 Z 坐标
ROD_DIA: float = 6.0
ROD_SPAN_X: tuple[float, float] = (-4.0, 124.0)

FORK_THICKNESS: float = 4.0          # 金属拨叉 M3 厚度
FORK_INNER_DIA: float = 38.0         # U 形叉口内径 Ø38 mm（配合 Ø36 腰槽）
FORK_INNER_DIA_PRINT: float = 38.4   # 3D 打印拨叉 P11 叉口内径（对 Ø36 腰槽单边留 1.2 mm 间隙防刮）
FORK_M3_HOLE_PRINT: float = 3.4      # 3D 打印拨叉 P11 顶部 M3 安装孔径
ROD_HOLE_PRINT: float = ROD_DIA + 0.20  # 3D 打印端板 P12/P13 Ø6 导杆孔（Ø6.20 mm）
M4_THROUGH_HOLE_PRINT: float = 4.3   # 3D 打印端板 P12/P13 M4 过孔（Ø4.3 mm）

# P17_detent_bar（4 挡定位条，位于 +Y 侧与 P8 钢珠配合）
P17_X: tuple[float, float] = (0.2, 119.8)
P17_Y: tuple[float, float] = (14.0, 22.0)
P17_Z: tuple[float, float] = (141.0, 149.0)
P17_PIN_YZ: tuple[float, float] = (18.0, 145.0)
P17_PIN_DIA: float = 4.0
P17_PIN_LEN: float = 3.5
P17_PIN_HOLE_DIA: float = 4.2
P17_DETENT_XS: tuple[float, float, float, float] = (56.0, 69.0, 82.0, 95.0)
P17_DETENT_DIA: float = 4.6
P17_DETENT_DEPTH: float = 2.0

# 主箱体外部包络（适配拓竹 H2D Pro 300×320×325 mm 打印平台）
# 2026-12-18 v1.4.0: 三面透明亚克力全景箱体（P5A 平底板 + P5B 前壁 + P5C 后壁 + 顶/左/右 3 块 3mm 亚克力）
HOUSING_X: tuple[float, float] = (-12.0, 132.0)         # 跨度 144 mm
HOUSING_Y: tuple[float, float] = (-162.0, 123.0)        # 跨度 285 mm <= 300 mm；左右各贴 3.0 mm 亚克力
HOUSING_Z: tuple[float, float] = (0.0, 158.0)           # 跨度 158 mm；顶盖 3.0 mm 亚克力平压于 Z ∈ [155.0, 158.0]
HOUSING_SIDE_WALL_T: float = 10.0                       # 内腔 Y ∈ [-152.0, 113.0] 保持不变，保住 M4A/M4B/P12/P13
P5A_X: tuple[float, float] = (-4.0, 124.0)              # P5A 平底板轴向区间
P5_PRINT_Y: tuple[float, float] = (-159.0, 120.0)       # 3D 打印板宽 279.0 mm
P5_PRINT_Z_MAX: float = 155.0                           # P5B/P5C 高度 155.0 mm
P5_BASE_JOINT_YS: tuple[float, float, float] = (-110.0, -20.0, 75.0)  # 底板与前后板各 3 × M4×16 联接于 Z = 4.0
P5_JOINT_HOLES_YZ: list[tuple[float, float]] = [
    (y, 4.0) for y in P5_BASE_JOINT_YS
]
P5_JOINT_CBORE_DIA: float = 7.6                         # Ø7.6×3.0 mm 沉头让位孔（适配 M4 内六角 Ø7.0，且避免与 Z=0 底面相切）
P5_JOINT_CBORE_DEPTH: float = 3.0
P5_JOINT_THROUGH_DIA: float = 4.4

# 三面透明亚克力全景板与 P7 换挡导槽压条
ACRYLIC_THICK: float = 3.0
ACRYLIC_TOP_L: float = 279.0                            # Y 向 [-159.0, 120.0]
ACRYLIC_TOP_W: float = 144.0                            # X 向 [-12.0, 132.0]
ACRYLIC_TOP_CORNER_XS: tuple[float, float] = (-8.0, 128.0)
ACRYLIC_TOP_CORNER_YS: tuple[float, float] = (-135.0, 96.0)
ACRYLIC_SIDE_L: float = 144.0                           # X 向 [-12.0, 132.0]
ACRYLIC_SIDE_H: float = 155.0                           # Z 向 [0.0, 155.0]
ACRYLIC_SIDE_HOLES_XZ: list[tuple[float, float]] = [
    (-8.0, 40.0),
    (-8.0, 120.0),
    (128.0, 40.0),
    (128.0, 120.0),
    (30.0, 4.0),
    (90.0, 4.0),
]
ACRYLIC_WINDOW_L: float = ACRYLIC_TOP_L
ACRYLIC_WINDOW_W: float = ACRYLIC_TOP_W
ACRYLIC_WINDOW_T: float = ACRYLIC_THICK
ACRYLIC_HOLE_DIA: float = 3.4                           # Ø3.4 mm M3 固定孔

P7_X: tuple[float, float] = (36.0, 112.0)
P7_WIDTH: float = 36.0               # Y ∈ [-18.0, +18.0]（v1.0.0 原值，保住已打印 P7）
P7_HEIGHT: float = 7.0               # Z ∈ [158.0, 165.0]
P7_HOLE_XS: tuple[float, float] = (41.0, 107.0)
P7_HOLE_YS: tuple[float, float] = (-13.0, 13.0)
P7_HOLE_DIA: float = 3.4             # 4 × Ø3.4 mm M3 过孔

# P1/P2 一级齿轮轮毂加厚三孔锁死（2026-12-19 v1.4.1）与 P9 手摇手柄
P1_HUB_DIA: float = 32.0
P1_HUB_LEN: float = 14.0             # X ∈ [16.0, 30.0]，X=23.0 均布 3×Ø5.6 mm M4 热熔孔
P2_HUB_DIA: float = 24.0
P2_HUB_LEN: float = 7.8              # X ∈ [16.0, 23.8]，X=19.9 均布 3×Ø4.2 mm M3 热熔孔
P9_HANDLE_LEN: float = 85.0          # X ∈ [-123.0, -38.0]，配 3×M8 平垫片(4.8mm)后 M8×110 末端位于 X=-17.8 mm

# 热熔螺母预留孔径
HEAT_INSERT_M3_DIA: float = 4.2
HEAT_INSERT_M4_DIA: float = 5.6

# ==============================================================================
# 5. 自制 12 极 9 槽三相发电机电磁与手摇工况参数（用于性能验算）
# ==============================================================================
CRANK_RPM_RANGE: tuple[float, float] = (40.0, 120.0)
CRANK_RPM_NOMINAL: float = 60.0      # 舒适手摇参考转速 60 RPM

# 12 极 9 槽三相星形（Y 接）法拉第电磁感应模型参数
GEN_COILS_PER_PHASE: int = 3         # 9 槽三相，每相 3 个线圈串联
GEN_TURNS_PER_COIL: int = 200        # 单线圈 200 匝 Ø0.40 mm 漆包铜线
GEN_WIRE_DIA_MM: float = 0.40
GEN_CORE_AREA_MM2: float = 78.5398   # Ø10 mm 铁芯截面积 pi * 5^2 = 78.54 mm^2
GEN_BG_TESLA: float = 0.32           # 气隙磁密 Bg = 0.32 T
GEN_KW: float = 0.866                # 12 极 9 槽绕组系数 kw = 0.866
GEN_R_COIL_OHM: float = 1.5          # 单线圈电阻 1.5 Ω
GEN_R_PHASE_OHM: float = 4.5         # 每相电阻 4.5 Ω（3 线圈串联）
GEN_RECTIFIER_DROP_V: float = 0.8    # 三相全桥 1N5822 肖特基压降 0.8 V
GEN_LOAD_OHM: float = 20.0           # 典型测试负载电阻 20 Ω
