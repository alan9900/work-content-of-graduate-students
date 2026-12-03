# 电驱动系统机电热耦合建模与多目标协同优化

以 2012 LEAF / EM61 和两级平行轴斜齿轮减速器为基础，在相同 CLTC-P 轮端任务下计算分项损耗、瞬态温度与电机端用电，联合搜索电机几何和传动参数。三项目标为最小化总成质量、最小化循环电量和最大化综合电磁得分。此版归档更新至 2026 年 12 月 3 日。

| 材料 | 入口 |
| --- | --- |
| 开题报告 | [公开版 PDF](proposal/开题报告_公开版.pdf) |
| 研究内容、阶段安排与完成情况 | [研究内容与阶段进度](proposal/研究内容与阶段进度.md) |
| 参考文献与文献导读 | [参考文献资料](references/) |
| MATLAB/Simulink 工程及复算步骤 | [仿真工程说明](simulation/) · [所需输入和待补数据](simulation/输入数据清单.md) |
| 当前折中方案与逐秒温度耦合模型 | [折中方案模型](simulation/cltcp_nsga2_staged.slx) · [温度耦合模型](simulation/cltcp_thermal_coupled.slx) |
| 技术报告与小论文 | [技术报告 Word](simulation/reports/电驱动协同优化技术报告_目标修订版.docx) · [小论文 Word](simulation/reports/电驱动协同优化小论文_目标修订版.docx) · [Markdown 源稿和图表](simulation/reports/) |
| 优化与复算数据 | [NSGA-II 结果对照](simulation/results/NSGA2_staged/comparison.csv) · [完整循环性能](simulation/results/thermal_coupled/cycle_summary.csv) · [温度反馈对照](simulation/results/thermal_coupled/feedback_comparison.csv) |
| 全循环图表 | [温度轨迹](simulation/reports/figures/CLTC-P全循环温度预测.pdf) · [温度与损耗闭环](simulation/reports/figures/CLTC-P全循环动态损耗.pdf) · [动态与固定温度对照](simulation/reports/figures/CLTC-P动态与固定温度对比.pdf) |

## 当前仿真结果

- 25 °C 冷启动的一轮 CLTC-P 为 1800 s、14.47975 km。折中设计的总成估算质量为 **76.608 kg**，电机交流端循环电量为 **1.890696 kWh**，综合电磁得分为 **1.01091**，原始结构的得分基准为 1。
- 保持相同轮端工况，把电机和减速器的损耗计算温度都固定在 25 °C，循环电量为 **1.889485 kWh**。开启温度反馈后电量增加 **1.211 Wh**。动态计算还给出了绕组、永磁体、油池和轴承的温升、达峰时刻及对应的损耗变化。
- 当前模型按零回收的电机交流端计量。候选电机损耗沿用基准电磁图的几何缩放。高保真候选几何对照、减速器物性与热参数标定属于后续研究。

## 复算入口

在非 C 盘的克隆目录中，用 MATLAB/Simulink R2025a 打开 `simulation` 后运行 `run_coupled_cycle`。Windows 上也可从仓库根目录执行以下命令。

~~~powershell
Set-Location 'projects/cltc-p-edrive-codesign/simulation'
.\Run-Research.ps1 -Task "run_coupled_cycle"
~~~

同一目录下的 `run_research`、`run_nsga2('uniform')`、`run_nsga2('staged')` 和 `verify_nsga2_candidates` 分别用于基准扫描、两组优化及对照复算。
