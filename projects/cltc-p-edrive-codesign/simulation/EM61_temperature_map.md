# EM61 全温域电磁查表：生成、接入与复核

**状态：九温参考图、六点独立校核与 CLTC-P 冷热复核已完成。** 原三温图与归档保持不变；25/65/100°C 复用已验证归档，其余六层分别重建。两优化候选的整循环仍沿用几何缩放；排序翻转区间属于模型结果，不是台架结论。见 [阶段报告](reports/em61/) 和 [外部基准及台架可辨识性预审](reports/em61/2026-12-05-15-外部基准与台架可辨识性.md)。以下是复现流程，不是待办列表。不要把插值、Lab 温度缩放或合成测试标成新独立有限元结果。

## 1. 复现：原工程、六点校核与九温表

1. 从生成三温表的 Windows Motor-CAD 工作站找出原始 `.mot` 及其所需材料库。记录版本、文件 SHA-256、绕组、磁钢、母线/电流限制、控制策略、网格、转子 Web Thickness。单点对照中 21 mm 和 8.423923 mm 两个转子不等价；先复现归档的 65°C 基准，不按 289.26 或 267.56 N·m 猜测原图版本。
2. 在当前折中电机 146 mm / 1.22 mm 上按 [六点清单](inputs/em61_pilot_cases.csv) 做 E-Magnetic 独立求解，磁钢温度为 30/70°C，绕组固定 65°C。清单的转矩是轴端需求，不是电磁平均转矩；如软件按电流/角度输入，搜索满足目标轴端转矩的可行工作点。统一控制、压限与损耗口径，尤其导出线电压峰值、相电流 RMS、分项损耗以及实际轴端转矩；无法满足约束应明确判不可行，而非提高限值。可另跑高绕组温度的最高转速点核查电压裕量。
3. 按 25、35、45、55、65、75、85、95、100°C 导出同一几何的整图。优先沿用原轴：转矩 0:5:280 N·m、转速 0:125:8000 r/min。为各温度保留原始导出、求解日志、运行 ID。仅更改 Lab 计算温度的切片要标为 `lab_temperature_scaled`；独立重求才标为 `temperature_specific_emag`。Lab 磁钢损耗模型不直接包含磁钢温度：[Ansys 文档](https://ansyshelp.ansys.com/public/Views/Secured/MotorCAD/v252/en/Motor-CAD_UG/MotorCAD/topics/lab_magnet_loss_model_build.html)。30/70°C 单点不要混入整层。需要冬季工况可额外加低温片，越界不可按外推判可行。

## 2. 组装现有 MATLAB 接口的 MAT

准备精确列名的 UTF-8 CSV，不从图像读取：
- **grid.csv**：`torque_Nm,rpm,temperature_degC,copper_W,statorYoke_W,statorTooth_W,rotorYoke_W,rotorPole_W,magnet_W,current_Arms,lineVoltage_Vpeak,labElectricalValid`。每个网格组合一行，最后一列 0/1；无效区也要明确提供，但该区输出可留空。损耗分项应与原图定义一致，绕组参考温度为 65°C，避免重复做铜耗温度修正。
- **envelope.csv**：`rpm,temperature_degC,maxTorque_Nm`。每个转速 × 磁钢温度组合一行，使用同一求解流程的可用轴端转矩包络。
- **source.json**：`project_sha256`、`solver_version`、`geometry_id`、`stack_mm`、`gap_mm`、`web_mm`、`winding_reference_degC: 65`、`copper_temperature_coefficient_per_K`（原 EM61 图为 0.003862）、`slices`。每个 `slices` 条目含 `temperature_degC`、`method`（上两种之一）、`run_id`。同一包的切片须来自同一几何和质控口径。清单的来源是提交方声明，脚本不会替代原工程/日志验真。

在 `simulation` 运行（Python 3.11+、NumPy、SciPy；输出目录先建好）：

```powershell
python tools/pack_em61_map.py grid.csv envelope.csv source.json _work/em61_reference_full.mat
python -m unittest discover -s tools -p test_pack_em61_map.py
```

打包不做插值，不生成缺失温度，且拒绝覆盖已有 MAT。切片完整性通过不等于求解准确性通过。

## 3. 对照复算

默认仍读原三温表。新表按需赋值到研究配置：
- 基准几何（160 mm / 1 mm）图：`c.motorTemperatureMapFile = "绝对路径.mat"`；候选仍使用归档的几何缩放。
- 若提供对应候选自己的图，再设置 `c.motorTemperatureMapExact = true`；脚本核对叠长、气隙并关闭该候选查表的几何缩放。热网络、质量和转矩脉动评分仍用现有模型，不因此完成校核。
- 请用非 C 盘的 MATLAB R2025a 命令行，在项目 `simulation` 下运行：

```matlab
report = verify_em61_temperature_maps(fullfile(pwd,'_work','em61_reference_full.mat'));
% 同时有两套候选各自的图时：
% report = verify_em61_temperature_maps(referenceMat, previousMat, stagedMat);
```

复算输出旧/新图下 25/65°C 的两候选电机交流端完整循环电量、分项总损耗、可行性、守恒和排序变化，不覆盖历史 CSV。对照先看越界／不可行，再看排名：冷态归档差只有约 3.489 Wh。独立单点误差要结合完整循环比较，不能拿一个功率误差直接当循环误差。若新旧图的几何、磁材或电压/控制口径不同，不得把能耗差全部归因于温度轴。
