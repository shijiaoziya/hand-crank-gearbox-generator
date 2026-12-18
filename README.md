# 三挡 + 空挡滑移齿轮可视变速箱 + 自制 12 极 9 槽三相径向磁通手摇发电机（拓竹 H2D Pro + 金工实习）

> **当前版本**：`v1.4.0`（2026-12-18，**三面透明亚克力全景 0 支撑快打 + 全机可装配性终极修复**）  
> **项目定位**：面向高校金工实习与工程训练的桌面级“可视机械变速 + 自制三相永磁发电机”一体化教具与课程作品。箱体、齿轮与发电机骨架采用 **拓竹 H2D Pro** 高精度 3D 打印（**24 个活动 STL / 32 个打印实体**，核心结构实现 **0 支撑快打**），仅保留 **2 件必做金属件（`M1` / `M2`）+ `S_out` 二次加工** 在金工车间车铣/线切割完成，兼顾零干涉可靠性、极低加工门槛与三面透明全景演示效果。
>
> **全套零件与变更记录**：👉 **[05_全部零件图鉴.md](docs/05_全部零件图鉴.md)**（含全部 **29 张单件图鉴**与 **STL / STEP / DXF** 直达下载）｜ 📋 **[CHANGELOG.md](CHANGELOG.md)**（`v1.4.0` 升级明细与新旧零件对照替换表；**金属件 `M1/M2/S_out` 与已打印件 `P1、P2、P4、P7、P9、P11–P16` 全不动，淘宝购物车 0 加购**）

---

## 1. 总装预览

![总装等轴测预览](docs/images/assembly_iso.png)

---

## 2. 核心亮点与参数速览

| 维度 | 核心参数 / 指标 | 说明与验证结论 |
| :--- | :--- | :--- |
| **齿轮传动体系** | 模数 `m = 2.0 mm`，压力角 `α = 20°` | 8 颗标准直齿圆柱齿轮：一级定轴常啮合 `Z1=64 / Z2=17`，二级三联滑移 `P3=[35, 46, 53]` ↔ `P4=[35, 24, 17]`；单边齿侧隙减薄 `0.18 mm` |
| **三挡 + 空挡总速比** | **`3.76x` / `7.22x` / `11.74x` + 空挡 `N`** | 精确总速比 `3.7647`（1挡，`s=0.0 mm`）、`7.2157`（2挡，`s=13.0 mm`）、`11.7370`（3挡，`s=26.0 mm`）、空挡 `N`（`s=39.0 mm`） |
| **自制三相发电机** | **12 极 9 槽径向磁通（Y 接）** | 12 块 `20×10×5 mm` 钕铁硼强磁 + 9 根 `Ø10×30 mm` 铁芯，每槽绕 `200` 匝 `Ø0.40 mm` 漆包铜线，经 `1N5822` 三相全桥整流 + `1000µF 25V` 电容滤波 |
| **发电输出性能** | **60–100 RPM 3 挡空载直流 `8.76–15.13 V`** | 3 挡（`11.74x`）手摇 `60–100 RPM` 带 `20 Ω` 负载输出 `6.04–10.43 V`（`1.82–5.44 W`）；`120 RPM` 空载可达 `18.31 V`（带载 `7.98 W`） |
| **黄金懒人高分组合** | **仅做 `M1 / M2` 自制件（2 件）+ `S_out` 二次铣扁 + 24 个打印件** | `M1` 中间滑移轴（`Ø10 g6` 前端 `32.00 mm` 含两道 `3.2 mm` 宽槽配 `P19` 垫圈 + `Ø16 h8` 中左纯圆 `34.00 mm` + `Ø16 h8 / 14.00 (0/-0.05)` 中右单 D `56.00 mm` + `Ø10 g6` 后端 `14.00 mm` 直进轴承）+ `M2` 45 钢/Q235 导磁背铁飞轮（纯圆柱 `Ø56.00×24.00` + 线切割单 D 孔 `Ø10.05/8.55`，`0.4505 kg`，$J=1.8174\times 10^{-4}\text{ kg}\cdot\text{m}^2$）+ `S_out` 输出轴二次加工（`Ø10×200` 截短至 `198.00 mm`，右端 `42.00 mm` 单面铣单 D `8.50 mm`）；其余 `P3`（单 D 孔）、`P5A` 平底板、`P5B/P5C` 桁架端壁、`P6A/P6B`、`P8A/P8B` 分体拨杆球头、`P11`、`P12/P13`、`P14/P14B`、`P15`×9、`P16`、`P17`、`P19` 均由拓竹 H2D Pro 成型 |
| **全自动几何与干涉校验** | **181 项 B-Rep 零干涉 + 11 项 DFA 门禁 + 7 份 DXF 零错** | `24/24` STL 全部 `watertight=True`、`fits=True`；**181 项** OpenCASCADE B-Rep 干涉全部 `0.000000 mm³`；**11 项** DFA 门禁（`DFA-1 ~ DFA-11`）全部 PASS（含 `DFA-10` 全孔道可达性与 `DFA-11` 0 支撑悬空 `<150 mm²` 门禁）；**7 份** DXF `ezdxf.audit()` 全部 `errors=0` 且通过圆弧朝向自动断言；全行程最小非啮合轴向间隙 `3.00 mm`，`ε_α > 1.63` |
| **箱体包络与成本** | 主箱体 `144 × 285 × 158 mm`，BOM 约 `268 元` | 完美适配拓竹 H2D Pro（`300×320×325 mm`）平台；采用三面 `3 mm` 透明亚克力全景封装（顶盖 `279×144 mm` ×1 + 侧板 `144×155 mm` ×2），`P5A+P5B+P5C` 耗材体积骤降 **50.8%** |

---

## 2.5 `v1.4.0` 新旧零件对照替换表（0 支撑快打 & 零浪费升级）

| 旧件 / 状态 | 新件 / 升级方案 | 体积变化 & 核心工程改进 |
| :--- | :--- | :--- |
| `P5A_housing_u_body`（旧巨型 U 槽，701.4 cm³） | **`P5A_housing_base`** + 左右亚克力侧板 **`REF_acrylic_left` / `REF_acrylic_right`** | `8 mm` 双窗镂空平底板（**`153.9 cm³`，-78.1%，0 支撑**）+ 2 块 `144 × 155 × 3 mm` 透明亚克力侧板（每块 `6 × M3×8` 锁固） |
| `P8_shift_slider_and_lever`（旧一体不可拆球头） | 拆分为 **`P8A_shift_slider`**（滑块 + `Ø6` 光杆）+ **`P8B_shift_knob`**（`Ø20` 分体可拆球头） | `P8A` `Ø6` 光杆穿出顶盖 `8 mm` 槽与 `P7` `7 mm` 槽后，从上方套入 `P8B` 并用 **`1 × M3×12`** 螺丝从顶面锁紧，彻底破解拓扑死结 |
| `P5B_housing_front_wall`（351.3 cm³）& `P5C_housing_rear_wall`（349.7 cm³） | **`P5B_housing_front_wall`**（`268.6 cm³`，**-23.5%**）& **`P5C_housing_rear_wall`**（`267.3 cm³`，**-23.6%**） | 取消 `P5B` 外部 `Ø22` 凸台、工业桁架镂空、轴承窝朝上 **0 支撑**；`P5C` 增设 `4 × M4` 独立 `P6A` 外露安装耳孔与新版 `P6B` 孔 |
| `P6A_stator_ring` | 新版 **`P6A_stator_ring`**（`325.9 cm³`） | 法兰背面贴热床平躺（仅 `46 mm` 高，**大平面悬空 `0.0 mm²` 彻底 0 支架**），新增 **4 个外露安装耳**，底部 #6/#7 铁芯 M3 锁紧孔连同 `Ø7.5` 让位孔彻底贯通外表面 |
| `P6B_electronics_console` | 新版 **`P6B_electronics_console`**（`148.2 cm³`） | 外框加大至 **`80 × 90 × 82 mm`**（内腔 `70 × 82 × 76 mm`，完整平放 `5×7` 洞洞板与 `DSN-VC288` 表头），距 `P6A` 留 `4.0 mm` 净空，修复电压表槽（`45.5×26.5`）与 `+Y` 进线孔（`Ø10`）`XZ` 负号 Bug |
| *(无对应件)* | 新增 **`P19_M1_groove_spacers`**（`0.5 cm³`） | 一对 `Ø10.2/Ø16.0×2.0 mm` 小垫圈（3 分钟平放 **0 支撑**，配合 `M1` `3.2 mm` 宽槽） |
| `REF_acrylic_lid`（旧单顶盖） | 升级 **`REF_acrylic_lid`**（`279 × 144 × 3 mm`）+ 左右侧板（`144 × 155 × 3 mm` ×2） | 共 3 块 `3 mm` 透明亚克力，附 1:1 纯轮廓激光切割 [`LASER_acrylic_3panels.dxf`](output/dxf/LASER_acrylic_3panels.dxf) |
| **零改动保留清单** | **金属件 + 大部分已打印件 + 淘宝购物车** | 金属件 **`M1`/`M2`/`S_out`** 全不动；已打印件 **`P1、P2、P4、P7、P9、P11、P12、P13、P14、P15、P16`**（及 `P3/P10/P14B/P17`）全不动；淘宝购物车 **0 加购**（亚克力替换为 `亚克力定制研究院` 按图定制） |

---

## 3. 核心设计图集

### 3.1 四挡滑移啮合状态（1挡 / 2挡 / 3挡 / 空挡）
![四挡滑移状态图](docs/images/gears_4positions.png)

### 3.2 金工车间核心金属件工程图（M1 + M2 及可选升级件 M3/M4）
![核心金属件工程图](docs/images/drawing_metal_parts.png)

### 3.3 传动速比、飞轮储能与发电输出特性曲线
![传动与发电性能分析](docs/images/gear_performance.png)

### 3.4 拓竹 H2D Pro 3D 打印件总览图鉴（24 个打印 STL / 32 个实体）
![3D 打印件总览图鉴](docs/images/parts_catalog_printed.png)

### 3.5 金工车间金属件总览图鉴（2 个必做 + 3 个可选升级）
![金工金属件总览图鉴](docs/images/parts_catalog_metal.png)

---

## 4. 组员分工快速导航

| 组别 | 核心交付物与文件入口 | 配套操作指南 |
| :--- | :--- | :--- |
| **更新日志（置顶）** | **[CHANGELOG.md](CHANGELOG.md)**（`v1.4.0` 三面透明亚克力全景 0 支撑快打 + 全机可装配性终极修复、新旧零件对照替换表、零返工 & 0 加购说明） | 查阅版本演进与 `v1.4.0` 升级明细 |
| **全部零件图鉴（置顶）** | **[05_全部零件图鉴.md](docs/05_全部零件图鉴.md)**（含全部 29 张单件图与 24 STL / 38 独立 STEP / 7 DXF 下载） | 一站式查阅每个零件的尺寸、材料、数量与模型下载 |
| **3D 打印组** | [`output/3mf/bambu_h2d_pro_all_printed.3mf`](output/3mf/bambu_h2d_pro_all_printed.3mf)（24 个打印 STL / 32 个实体整盘工程） | [`docs/02_拓竹H2D_Pro打印与切片指南.md`](docs/02_拓竹H2D_Pro打印与切片指南.md) |
| **金工车间组** | [`output/dxf/`](output/dxf/)（`M1`、`M2`、`S_out` 二次加工、亚克力激光切割及可选 `M3/M4` 工程图纸） | [`docs/03_金工车间加工工艺卡.md`](docs/03_金工车间加工工艺卡.md) |
| **正式国标工程图（A4/A3 矢量 PDF + 规范 DXF）** | [`output/drawings/`](output/drawings/)（**6 份** A4/A3 矢量 PDF：[`M1`](output/drawings/M1_中间滑移轴.pdf) / [`M2`](output/drawings/M2_导磁背铁飞轮.pdf) / [`M3`](output/drawings/M3_换挡拨叉.pdf) / [`M4`](output/drawings/M4_轴承定位基准板.pdf) / [`三面亚克力板`](output/drawings/REF_透明亚克力顶盖.pdf) / [`S_out 输出轴`](output/drawings/S_out_输出轴二次加工.pdf)）<br>[`output/dxf/`](output/dxf/)（**7 份**规范 DXF：[`M1`](output/dxf/M1_shaft.dxf) / [`M2`](output/dxf/M2_flywheel.dxf) / [`M3`](output/dxf/M3_shift_fork.dxf) / [`M4`](output/dxf/M4_bearing_plates.dxf) / [`亚克力标注图`](output/dxf/REF_acrylic_lid.dxf) / [`1:1 纯轮廓激光切割排料`](output/dxf/LASER_acrylic_3panels.dxf) / [`S_out 输出轴`](output/dxf/S_out_shaft.dxf)） | 带 `simhei.ttf` 与 GB/T 图框标注，DXF 可直接 AutoCAD 打开；`LASER_acrylic_3panels.dxf` 为纯轮廓无标注 1:1 排料图，直接发淘宝 `亚克力定制研究院` 激光切割；预览图见 [`docs/images/drawings/`](docs/images/drawings/) |
| **绕线电控与报告组** | [`docs/01_设计计算书与BOM清单.md`](docs/01_设计计算书与BOM清单.md)（含淘宝采购 BOM、亚克力客服话术与电磁算例） | [`docs/04_总装调试与电控实测手册.md`](docs/04_总装调试与电控实测手册.md) |
| **SOLIDWORKS 查看总装** | [`output/step/FULL_ASSEMBLY.step`](output/step/FULL_ASSEMBLY.step)（全装配体 3D STEP 模型） | 直接拖入 SOLIDWORKS / Bambu Studio 检查装配关系 |

---

## 5. 一键复现与干涉校验命令

项目所有尺寸均由统一参数真源 [`cad/params.py`](cad/params.py) 驱动。在仓库根目录 `hand_crank_gearbox_v1/` 下运行以下命令即可完成力学/电磁验算、全套 CAD 模型重构、181 项 B-Rep 干涉校验、11 项 DFA 门禁与 7 份 DXF 工程图导出：

```bash
# 1. 运行齿轮几何、全行程滑移扫描与发电机电磁/飞轮储能验算
python scripts/design_calc.py

# 2. 重新生成全套 3D 装配体（STEP / STL / 3MF）
python -m cad.assembly

# 3. 执行 181 项 B-Rep 实体零干涉与 11 项 DFA 门禁校验 (DFA-1 ~ DFA-11)
python -m cad.verify_assembly

# 4. 导出全套国标工程图 (7 DXF / 6 PDF / 6 PNG) 并执行 ezdxf.audit() 与圆弧朝向校验
python scripts/export_engineering_drawings.py
```
