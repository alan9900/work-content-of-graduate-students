# 2012 款 LEAF SV 的 CLTC-P 仿真工程

在本文件夹内可复算 1,800 s 的 CLTC-P 工况。Simulink 生成整车和电机轴端时序，MATLAB 读取随转矩、转速和永磁体温度变化的 EM61 图谱，在 66 节点热网络中计算分项损耗、温升及电机端电耗。仿真使用随工程提供的 Motor-CAD 导出数据，运行环境为 MATLAB 与 Simulink R2025a。

## 启动仿真

**25 °C 整套系统冷启动。** 电机 66 节点网络、减速器 11 节点网络、环境与冷却液入口均从 25 °C 开始，环境与入口在循环内保持 25 °C，冷却液流量为 6.5 L/min。在本目录运行以下命令，可重新计算电机与减速器的完整 CLTC-P 工况。

```powershell
.\Run-CLTCP.ps1 -ColdStart
```

在 MATLAB 中的等价入口是 `run_leaf2012_cold_start()`。程序用有损减速器工况重算 EM61 绕组、磁体和壳温，再更新减速器的电机壳温边界，直到两个算例在全程的壳温差小于 0.0002 °C。该传热边界沿用由电机向减速器单向给温的模型。定温图谱和热网络取自工程内的 Motor-CAD 导出，参考绕组电阻仍以 65 °C 为基准。电机端输入能量统计到电机电端。

直接运行[冷启动 Simulink 模型](traction_leaf2012_cold25.slx)可复算已匹配壳温边界下的车速、轴端载荷和减速器温度。两套系统的[中文曲线](results/LEAF2012/CLTC-P_cold25/25度冷启动_电机与减速器.png)、[逐秒结果](results/LEAF2012/CLTC-P_cold25/CLTC-P_cold25_1s.csv)、[同工况 25/65 °C 汇总](results/LEAF2012/CLTC-P_cold25/25C_vs_65C.csv)均在 `results/LEAF2012/CLTC-P_cold25`，其 `motor` 和 `gearbox` 子目录含各自的全步长时序与验证结果。

**原 65 °C 算例。**

在本文件夹打开 PowerShell，运行以下命令。启动器把临时文件、MATLAB 首选项、Simulink 缓存和日志放在工程内的 `_work` 下，并把结果写入 `results/LEAF2012/`。

```powershell
.\Run-CLTCP.ps1
```

如果 MATLAB 命令不在 `PATH` 中，可以通过 `-MatlabExe` 指定 `matlab.exe` 的完整路径。

也可在 MATLAB 中将当前文件夹切换到本目录。首次运行前先保存并关闭其他目录中已打开的同名模型，再按需运行以下命令。

```matlab
verify_leaf2012_model();
[trace, summary, verification] = run_leaf2012_cltcp_electrothermal();
plot_leaf2012_cltcp_results();
```

第一行校核两级传动与整车机械能量平衡并导出机械结果。第二行运行完整电磁热仿真，并检查图谱有效性、热平衡和热步长收敛。第三行根据逐秒结果生成中文曲线。可使用 `open_system('traction_leaf2012.slx')` 查看或单独运行 Simulink 的整车机械模型。修改 `leaf2012_parameters.m` 中的整车或传动参数后，运行 `build_traction_model()` 更新本目录的 `.slx`。电磁图谱与热网络采用单独标定的数据文件。

## 模型与输入

需要计算两级减速器分项机械损耗和油温时，在本目录运行下方 PowerShell 命令，或在 MATLAB 调用 `run_leaf2012_gearbox()`。有损传动模型在整车闭环内计算轮端转矩，结果写入 `results/LEAF2012/CLTC-P_gearbox`。参数来源、热节点及复算说明见[减速器损耗与热网络](减速器损耗与热网络.md)。

```powershell
.\Run-CLTCP.ps1 -Gearbox
```

| 文件 | 用途 |
| --- | --- |
| [`traction_leaf2012.slx`](traction_leaf2012.slx) | 驾驶员、EM61 轴端限矩、两级减速器、行驶阻力、摩擦制动和底盘 |
| [`build_traction_model.m`](build_traction_model.m)、[`leaf2012_parameters.m`](leaf2012_parameters.m) | 重建 Simulink 模型，定义整车、电机、冷却及齿轮参数 |
| [`run_traction_cycle.m`](run_traction_cycle.m)、[`traction_cycle_data.m`](traction_cycle_data.m) | 载入工况、运行机械仿真、提取日志 |
| [`run_leaf2012_cltcp_electrothermal.m`](run_leaf2012_cltcp_electrothermal.m) | 时序查表、铜损温度修正、热网络积分和分段统计 |
| [`data/cltc-p.csv`](data/cltc-p.csv) | 0–1,800 s 的 1,801 个逐秒参考车速点 |
| [`EM61_温度维查表.mat`](MotorCAD_EM61_step4_temperature/EM61_温度维查表.mat) | 25、65 和 100 °C 的损耗、相电流和限矩图谱 |
| [`EM61_3615rpm_热网络.mat`](MotorCAD_EM61_step3_thermal/EM61_3615rpm_热网络.mat) | 3,615 r/min 下的热导、热容、发热分配、温度边界和温升校核数据 |

两级斜齿轮按 `31/17 × 74/17` 的总传动比和理想传动计算。初始电机温度、环境和水套入口均取 65 °C，冷却液流量为 6.5 L/min。循环能耗以电机端为统计边界。

本工况关闭电机再生制动。驾驶员发出制动指令时，电机轴端转矩指令置零，车轮摩擦制动器提供所需的制动转矩。CLTC-P 全循环的电机回收电能为 0 kWh。

## 结果文件

| 文件 | 内容 |
| --- | --- |
| [`CLTC-P_mechanical_summary.csv`](results/LEAF2012/CLTC-P_mechanical_summary.csv) | 里程、车速跟踪误差和电机峰值转速、转矩、轴功率 |
| [`CLTC-P_electrothermal_summary.csv`](results/LEAF2012/CLTC-P_electrothermal/CLTC-P_electrothermal_summary.csv) | 全程及低、中、高速分段能耗、损耗、效率和温度峰值 |
| [`CLTC-P_electrothermal_1s.csv`](results/LEAF2012/CLTC-P_electrothermal/CLTC-P_electrothermal_1s.csv)、[`CLTC-P_temperature_peaks.csv`](results/LEAF2012/CLTC-P_electrothermal/CLTC-P_temperature_peaks.csv) | 逐秒结果与各测点的峰值、达峰时间和终点温度 |
| [`CLTC-P_verification.json`](results/LEAF2012/CLTC-P_electrothermal/CLTC-P_verification.json)、[`MotorCAD_step_validation.csv`](results/LEAF2012/CLTC-P_electrothermal/MotorCAD_step_validation.csv) | 能量平衡、步长收敛和温升基准校核 |
| [`CLTC-P_电磁热响应.png`](results/LEAF2012/CLTC-P_electrothermal/CLTC-P_电磁热响应.png) | 中文车速、分项损耗和温度时序图 |

## 复跑记录

2026 年 11 月 26 日用 MATLAB 与 Simulink R2025a 从本目录完成全循环复跑。仿真里程为 14.48317 km，电机端输入电能为 1.84342 kWh，绕组热点峰值为 74.10 °C，永磁体温度峰值为 68.00 °C。生成的机械、电磁热 CSV 和校核 JSON 与原项目对应文件逐项一致。

在独立测试目录用源码重建了 `traction_leaf2012.slx`，重建模型的机械工况摘要和逐秒数据均与本工程结果一致。运行脚本会在本地生成 `_work/CLTC-P.log`。
