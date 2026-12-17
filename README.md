# 三挡 + 空挡滑移齿轮可视变速箱 + 自制 12 极 9 槽三相径向磁通手摇发电机（拓竹 H2D Pro + 金工实习）

> **项目定位**：面向高校金工实习与工程训练的桌面级“可视机械变速 + 自制三相永磁发电机”一体化教具与课程作品。箱体、齿轮与发电机骨架采用 **拓竹 H2D Pro** 高精度 3D 打印（**22 个活动 STL / 30 个打印实体**），仅保留 **2 件必做金属件（`M1` / `M2`）** 在金工车间车铣加工，兼顾零干涉可靠性、极低加工门槛与强演示效果。
>
> **全套零件与变更记录**：👉 **[05_全部零件图鉴.md](docs/05_全部零件图鉴.md)**（含全部 **27 张单件图鉴**与 **STL / STEP / DXF** 直达下载）｜ 📋 **[CHANGELOG.md](CHANGELOG.md)**（**`v1.3.1` 全机单 D 型工艺定案**：`M2` 改 `Ø56×24` 纯圆柱 + 线切割单 D 孔，`S_out` 右端单面铣平形成 `8.50` 单 D，`M1` 中右 `56.00 mm` 单面铣平 `2.00 mm` 成单 D 总高 `14.00 (0/-0.05) mm`，`P3` 后端 `12 mm` 同步改单 D 孔 `Ø16.30 / 14.30 mm`，`P10` 同步更新单 D 配合测试孔 `14.2/14.3/14.4`；**尚未重打 `P3` 的同学仅需打印最新版 `P3` 及按需 `P10`，其余已打印件零返工，淘宝购物车 0 加购**）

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
| **黄金懒人高分组合** | **仅做 `M1 / M2` 自制件（2 件）+ `S_out` 二次铣扁 + 22 个打印件** | `M1` 中间滑移轴（`Ø10 g6` 前端 `32.00 mm` 含两道 `3.2 mm` 宽槽 + `Ø16 h8` 中左纯圆 `34.00 mm` + `Ø16 h8 / 14.00 (0/-0.05)` 中右单 D `56.00 mm` 单面铣平 `2.00 mm` + `Ø10 g6` 后端 `14.00 mm` 直进轴承）+ `M2` 45 钢/Q235 导磁背铁飞轮（纯圆柱 `Ø56.00×24.00`，毛坯 `Ø60×30`，中心钻 `Ø5.0~6.0` 穿丝孔 + 线切割单 D 孔 `Ø10.05/8.55`，`0.4505 kg`，$J=1.8174\times 10^{-4}\text{ kg}\cdot\text{m}^2$）+ `S_out` 输出轴二次加工（已购 `Ø10×200` 光轴截短至 `198.00 mm`，右端 `42.00 mm` 单面铣/磨平 `1.50 mm` 形成单 D 扁方总高 `8.50 (0/-0.05) mm`，左靠 `X=146.0` 单 D 台阶、右端 `P14B` 后 `15.3 mm` 轴头锁已购 `Ø10` 开口固定环）；其余 `P3`（前端 `37 mm` `Ø16.3` 纯圆孔 + 后端 `12 mm` `Ø16.30 / 14.30` 单 D 孔无阻滑入）、拨叉 `P11`、端板 `P12/P13`、分体箱体 `P5A/P5B/P5C`、定子/电控 `P6A/P6B`、磁铁压盖 `P14B` 与定位条 `P17` 等均由拓竹 H2D Pro 成型（**尚未重打 `P3` 的组员本次仅需打印最新版 `P3` 及按需 `P10`，其余打印件零返工、淘宝 0 加购**） |
| **全自动几何与干涉校验** | **147 项 B-Rep 零干涉 + 9 项 DFA 门禁 + 6 份 DXF 零错** | `22/22` STL 全部 `watertight=True`、`fits=True`，**147 项** OpenCASCADE B-Rep 干涉全部 `0.000000 mm³`（含 `GEN: M2 vs REF_output_shaft`），`9/9` DFA 物理可装配性断言（`DFA-1 ~ DFA-9`）全部 PASS（`DFA-1` 实测 `P3` 旋转 `90°`/`180°` 均产生 `155.3 mm³` 干涉防转锁死；`DFA-9` 实测 `M2` 旋转 `90°`/`180°` 均产生 `173.0 mm³` 干涉）；**6 份** DXF `ezdxf.audit()` 全部 `errors=0` 且通过 `audit_all_dxf()` 锁定 `M1` 单 D 圆弧 `mid=270.0° (span=277.2°)` 及 `M2`/`S_out` 圆弧朝向；全行程 `s ∈ [0.0, 39.0] mm` 最小非啮合轴向间隙 `3.00 mm`，`ε_α > 1.63` |
| **箱体包络与成本** | 主箱体 `144 × 285 × 158 mm`，BOM 约 `268 元` | 完美适配拓竹 H2D Pro（`300×320×325 mm`）平台；左右侧壁加厚至 `10.0 mm`，顶部配 `240×124×3 mm` 透明亚克力可视窗 |

---

## 3. 核心设计图集

### 3.1 四挡滑移啮合状态（1挡 / 2挡 / 3挡 / 空挡）
![四挡滑移状态图](docs/images/gears_4positions.png)

### 3.2 金工车间核心金属件工程图（M1 + M2 及可选升级件 M3/M4）
![核心金属件工程图](docs/images/drawing_metal_parts.png)

### 3.3 传动速比、飞轮储能与发电输出特性曲线
![传动与发电性能分析](docs/images/gear_performance.png)

### 3.4 拓竹 H2D Pro 3D 打印件总览图鉴（22 个打印 STL / 30 个实体）
![3D 打印件总览图鉴](docs/images/parts_catalog_printed.png)

### 3.5 金工车间金属件总览图鉴（2 个必做 + 3 个可选升级）
![金工金属件总览图鉴](docs/images/parts_catalog_metal.png)

---

## 4. 组员分工快速导航

| 组别 | 核心交付物与文件入口 | 配套操作指南 |
| :--- | :--- | :--- |
| **更新日志（置顶）** | **[CHANGELOG.md](CHANGELOG.md)**（`v1.3.1` 全机单 D 型工艺定案、`M1`/`M2`/`S_out`/`P3` 单面单 D 统一、零返工 & 0 加购说明） | 查阅版本演进、`v1.3.1` 全机轴系单面铣削统一与单 D 升级核对 |
| **全部零件图鉴（置顶）** | **[05_全部零件图鉴.md](docs/05_全部零件图鉴.md)**（含全部 27 张单件图与 22 STL / 34 独立 STEP / 6 DXF 下载） | 一站式查阅每个零件的尺寸、材料、数量与模型下载 |
| **3D 打印组** | [`output/3mf/bambu_h2d_pro_all_printed.3mf`](output/3mf/bambu_h2d_pro_all_printed.3mf)（22 个打印 STL / 30 个实体整盘工程） | [`docs/02_拓竹H2D_Pro打印与切片指南.md`](docs/02_拓竹H2D_Pro打印与切片指南.md) |
| **金工车间组** | [`output/dxf/`](output/dxf/)（`M1`、`M2`、`S_out` 二次加工及可选 `M3/M4` 工程图纸） | [`docs/03_金工车间加工工艺卡.md`](docs/03_金工车间加工工艺卡.md) |
| **正式国标工程图（A4/A3 矢量 PDF + 规范 DXF）** | [`output/drawings/`](output/drawings/)（**6 份** A4/A3 矢量 PDF：[`M1`](output/drawings/M1_中间滑移轴.pdf) / [`M2`](output/drawings/M2_导磁背铁飞轮.pdf) / [`M3`](output/drawings/M3_换挡拨叉.pdf) / [`M4`](output/drawings/M4_轴承定位基准板.pdf) / [`亚克力顶盖`](output/drawings/REF_透明亚克力顶盖.pdf) / [`S_out 输出轴`](output/drawings/S_out_输出轴二次加工.pdf)）<br>[`output/dxf/`](output/dxf/)（**6 份** `simhei.ttf` 中文 DXF：[`M1`](output/dxf/M1_shaft.dxf) / [`M2`](output/dxf/M2_flywheel.dxf) / [`M3`](output/dxf/M3_shift_fork.dxf) / [`M4`](output/dxf/M4_bearing_plates.dxf) / [`亚克力顶盖`](output/dxf/REF_acrylic_lid.dxf) / [`S_out 输出轴`](output/dxf/S_out_shaft.dxf)） | 带 `simhei.ttf` 与 GB/T 图框标注，DXF 可直接 AutoCAD 打开；A4/A3 矢量 PDF 可直接打印进车间或发淘宝定制；预览图见 [`docs/images/drawings/`](docs/images/drawings/) |
| **绕线电控与报告组** | [`docs/01_设计计算书与BOM清单.md`](docs/01_设计计算书与BOM清单.md)（含淘宝采购 BOM 与电磁算例） | [`docs/04_总装调试与电控实测手册.md`](docs/04_总装调试与电控实测手册.md) |
| **SOLIDWORKS 查看总装** | [`output/step/FULL_ASSEMBLY.step`](output/step/FULL_ASSEMBLY.step)（全装配体 3D STEP 模型） | 直接拖入 SOLIDWORKS / Bambu Studio 检查装配关系 |

---

## 5. 一键复现与干涉校验命令

项目所有尺寸均由统一参数真源 [`cad/params.py`](cad/params.py) 驱动。在仓库根目录 `hand_crank_gearbox_v1/` 下运行以下命令即可完成力学/电磁验算、全套 CAD 模型重构、147 项 B-Rep 干涉校验、9 项 DFA 门禁与 6 份国标工程图导出：

```bash
# 1. 运行齿轮几何、全行程滑移扫描与发电机电磁/飞轮储能验算
python scripts/design_calc.py

# 2. 重新生成全套 3D 装配体（STEP / STL / 3MF）
python -m cad.assembly

# 3. 执行 147 项 B-Rep 实体零干涉与 9 项 DFA 物理可装配性校验
python -m cad.verify_assembly

# 4. 导出全套 6 份国标工程图 (DXF / PDF / PNG) 并执行 ezdxf.audit() 与圆弧朝向校验
python scripts/export_engineering_drawings.py
```
