# CLTC-P 电驱动机电热耦合与协同优化研究工程

在 MATLAB R2025a / Simulink 中使用。研究模型为 [cltcp_codesign.slx](cltcp_codesign.slx)，主要参数入口为 [research_inputs.m](research_inputs.m)，各组数据的数值、单位、来源和待补项见 [输入数据清单](输入数据清单.md)。

## 完整循环的逐秒温度耦合与性能

[逐秒温度耦合模型](cltcp_thermal_coupled.slx)载入分级配齿折中方案。每个计算区间由步初状态更新损耗。油池温度用于两级啮合、轴承和搅油查表。等效绕组温度修正铜阻，永磁体温度与电机转速、转矩共同确定电磁损耗查表点。电磁图保留固定铁芯温度的建表假设，两壳体的温差则在热网络内通过 3 W/K 的支路交换热量。分项损耗驱动两套热网络，更新后的温度进入下一区间。

在工程目录执行 `.\Run-Research.ps1 -Task "run_coupled_cycle"` 可生成当次模型的[逐秒时序](results/thermal_coupled/cycle_trace.csv)、[循环性能](results/thermal_coupled/cycle_summary.csv)、[十项损耗汇总](results/thermal_coupled/loss_breakdown.csv)和[温度反馈对照](results/thermal_coupled/feedback_comparison.csv)。完整轮端任务为 25 °C 冷启动的一轮 1800 s CLTC-P，摩擦制动，无能量回收，电量计于电机交流端。

时序中的 `intervalEnd_s` 标记区间终点。`windingLossInput_C`、`magnetLossInput_C` 和 `oilLossInput_C` 记录相应损耗计算所用温度。`gearToMotor_W` 取从减速器壳流向电机壳为正。模型的 `lossTemperatureTrace` 和 `updatedTemperatureTrace` 分别保存每步输入和更新后的热状态，均按 35 个电机动态节点、11 个减速器动态节点排列。

温度反馈对照包括单独固定油温、单独固定电机损耗温度、同时固定两类损耗温度及令壳间热导为零。固定值为冷启动初温 25 °C，各算例均继续求解热网络。[动态与固定温度对比图](reports/figures/CLTC-P动态与固定温度对比.pdf)采用同轮端任务下的[全动态时序](results/thermal_coupled/cycle_trace.csv)和[全固定温度时序](results/thermal_coupled/fixed_temperature_trace.csv)。

## 本轮 NSGA-II 协同优化

优化方向为最小化总成质量、最小化电机端循环电量、最大化综合电磁得分。输出字段 emScore 是归一化正向得分，原始结构为 1。等权得分为 1 ÷ (0.5 × 基准平均转矩 / 候选平均转矩 + 0.5 × 候选转矩脉动率 / 基准转矩脉动率)。

25 °C 起始的一轮 CLTC-P 中，分级配齿折中解估算为 **76.608 kg、1.890696 kWh、综合电磁得分 1.01091**。相对上一轮可行折中，质量降低 14.262%，电量降低 0.184%，得分提高 1.101%。该解的同激励平均转矩为 227.73 N·m，脉动率为 20.108%。65 °C 热态复算时，所选设计比上一轮多用 9.323 Wh。详细输入、约束、分项代价和文献对照见[修订技术报告](reports/电驱动协同优化技术报告_目标修订版.docx)和[修订小论文](reports/电驱动协同优化小论文_目标修订版.docx)。

打开[已配置的折中方案模型](cltcp_nsga2_staged.slx)，即可运行已选设计。模型文件内已保存电机与两级齿轮参数。若在通用模型中切换比较，执行 `load_nsga2_design('staged'); open_system('cltcp_codesign'); out = sim('cltcp_codesign');`。如需重算搜索，请在此工程目录的 PowerShell 执行以下命令。

~~~powershell
.\Run-Research.ps1 -Task "run_nsga2('uniform')"
.\Run-Research.ps1 -Task "run_nsga2('staged')"
.\Run-Research.ps1 -Task "verify_nsga2_candidates"
.\Run-Research.ps1 -Task "export_nsga2_model"
~~~

两组搜索的[同比缩放结果](results/NSGA2)和[分级配齿结果](results/NSGA2_staged)分别保存逐设计评估、非支配解、每代记录、选定结构和逐秒轨迹。[交叉复算目录](results/NSGA2_verification)包含固定与动态润滑温度、冷热边界、详细减速器方程以及固定其中一部件的配对试验。

## 如何运行和改参数

1. 在此目录打开 PowerShell，执行 `.\Run-Research.ps1`。脚本将 MATLAB 临时文件、偏好、计算缓存和日志放在此工程的 `_work` 目录，完整计算基准、两种油温设定、结构扫描、半步长对照和 Simulink 复核。结果写入 `results`。
2. 查看模型框图时，将 MATLAB 当前文件夹切到本目录，执行下列命令。模型点击“运行”即可计算默认设计。工作区输出的第 1 列为区间平均车速，全部 34 列的名称见 `research_columns.m`。
3. 改工况时，替换副本内的 `baseline/data/cltc-p.csv`；改设计或物性时，按输入清单修改研究参数或基础参数副本。减速器会检查建表参数与详细损耗函数，重新生成相应查表。改电机几何后，应为正式研究提供该几何的电磁或热数据。

```matlab
research_setup
open_system('cltcp_codesign')
out = sim('cltcp_codesign');
trace = array2table(out.researchTrace,'VariableNames',research_columns);
trace = addvars(trace,out.tout + 1,'Before',1,'NewVariableNames','intervalEnd_s'); % 默认步长 1 s
plot(trace.intervalEnd_s,[trace.windingHot_C trace.magnet_C trace.oil_C])
legend('绕组热点','永磁体','油池')
```

只算一个设计时，可直接运行同一组 MATLAB 物理方程。以下示例替换定子叠长、气隙、一级从动齿数及齿轮尺度因子。把 `c.dynamicOil` 改为 `false` 即可做固定油温对照。

```matlab
research_setup
c = research_inputs;
x = [152 1.08 30 1.35];
a = research_prepare(c,x);
t = research_cycle(a);
disp(research_summary(a,t))
```

要让打开的 Simulink 模型运行上述自选设计，在仿真前设置模型工作区。要切回默认设计，将两项赋回 `research_inputs()` 和 `c.x0`；只临时改参数时可关闭模型并放弃保存。

```matlab
load_system('cltcp_codesign')
ws = get_param('cltcp_codesign','ModelWorkspace');
ws.assignin('researchConfig',c);
ws.assignin('researchDesign',x);
out = sim('cltcp_codesign');
```

## 模型怎样工作

基础工程副本位于 [baseline](baseline)，包含原 25 °C 冷启动模型、两级减速器模型、原 MATLAB 源文件、多温度 Motor-CAD 查表、热矩阵及已有结果。公开版本中的基准输入与参考结果可在该目录查看。大体积中间状态可由对应仿真入口再生成。

| 研究版模块 | 计算与数据流 |
|---|---|
| CLTC-P interval duty → Wheel demand | 按每个区间速度中值和加速度逆算滚阻、风阻、坡阻、惯性力及轮端转矩。不同设计使用同一轮端需求，便于比较损耗。基础副本保留驾驶员跟踪车速的正向模型。 |
| Two-stage reducer | 按整数齿数重算三轴转速，迭代求轴端转矩。沿用基础模型的接触路径、轴承摩擦和搅油方程生成设计专用查表；摩擦制动吸收其余减速功率，电机不回收能量。 |
| EM61 losses | 由转速、转矩、永磁体和绕组温度计算六项电磁损耗、电流及电压。非基准几何采用可替换的缩放模型，按可解掩码与转矩边界筛查。 |
| Motor and gear thermal networks → Thermal states | 电机保留 35 个动态状态和代数节点重构，减速器独立积分 11 个热节点。两个壳体以相等、相反的热流交换热量；下一步用新温度更新损耗。电机采用隐式步进，减速器采用显式步进。 |
| Cycle measurements | 输出能量、分项损耗、温度、转矩裕量以及机械功率和热量平衡残差。每行对应一个已经完成的区间，功率取区间值，温度取区间末值，积分使用区间求和。 |
| MATLAB 设计扫描 | 对叠长、气隙、一级从动齿数和齿轮尺寸族做全因子设计，拟合二次响应面并留出检查。代理模型提出补充设计，逐个用完整循环回算，再做约束筛选和非支配排序。 |

模型逆算完成指定轨迹所需的功率与转矩。若某设计电机转矩不足或查表越界，结果表会标记不可行；如需查看饱和后实际车速偏差，应使用基础工程的正向车辆模型。固定油温对照只固定损耗计算用的润滑温度，实际热网络仍积分。温度约束的作用通过 `pareto` 与 `paretoNoThermal` 对照。

## 随工程交付的算例

以下数值对应 25 °C 起始、一轮 1800 s CLTC-P、零能量回收和电机交流端能耗。平均转矩及脉动率评价的是固定电磁激励点。结构变化后的数值来自估算模型。

| 指标 | 基准结构 | 动态油温折中设计 |
|---|---:|---:|
| 定子叠长 / 气隙 / 一级从动齿数 / 齿轮尺度 | 160 mm / 1.00 mm / 31 / 1.00 | 152 mm / 1.08 mm / 30 / 1.35 |
| 总传动比 | 7.9377 | 7.6817 |
| 总成质量估值 | 77.25 kg | 89.35 kg |
| 电机端循环电量 | 1.91490 kWh | 1.89419 kWh |
| 电机端百公里电耗 | 13.2247 kWh/100 km | 13.0816 kWh/100 km |
| 电磁参考点平均转矩 / 脉动率 | 267.56 N·m / 25.02% | 247.42 N·m / 22.99% |
| 绕组热点 / 永磁体 / 油温峰值 | 35.13 / 28.25 / 37.20 °C | 33.32 / 28.03 / 30.84 °C |
| 齿根弯曲应力初筛 | 1026.6 MPa，超出暂定 450 MPa | 413.7 MPa，通过同一暂定门槛 |

在 54 个全因子设计之外又回算了 4 个代理推荐设计。58 个设计均在两种油温模式下求解。动态油温下 23 个通过现有全部筛选，4 个属于质量、循环电量、综合电磁得分的非支配解。折中规则将这三项目标在各自可行前沿内做极差归一化并等权求和。四项原始指标分别参与筛选的结果见 `paretoFourMetrics`。

本次两种油温设定选中了同一组几何参数。该设计在固定 25 °C 油物性下为 13.0811 kWh/100 km，动态油温下为 13.0816 kWh/100 km。去掉温度约束也没有改变当前三目标前沿。单轮冷启动下的差异很小，不支持实际样机节能或设计排序改变的结论。扩大齿轮规格后的包装空间、具体模数、轴承寿命和正式齿轮强度均需另外核实。

## 验证与结果文件

- [逐秒基准结果](results/baseline_cycle.csv)、[折中设计逐秒结果](results/compromise_cycle.csv)、[基准汇总](results/baseline_summary.csv)和[算例图](results/研究算例.png)用于查看循环与温升。
- [全部结构方案](results/designs.csv)、[三目标非支配解](results/pareto.csv)及[油温方案同设计复评](results/oil_mode_reassessment.csv)保留每项约束和可行性标记。
- [局部敏感性](results/sensitivity.csv)为其他变量固定时每单位输入变化对应的输出变化量；[代理留出误差](results/surrogate_holdout.csv)的单位与相应输出相同。误差只评价响应面对当前估算模型的逼近。
- [数值核查](results/verification.csv)给出 MATLAB 与 Simulink 的逐项差异、机械和热平衡、半步长差及 16 个运行点与原生减速器损耗方程的抽查。基准工况步长由 1 s 减至 0.5 s 后，循环电能变化 0.000032 kWh，绕组热点变化 0.012 °C。16 点损耗查表的均方根误差约 2.26 W。
- 作为独立的工程内交叉参照，原正向冷启动模型记录电机端 1.90413 kWh、油温峰值 37.00 °C，本研究版为 1.91490 kWh 和 37.20 °C。两者的车速跟踪、时间离散和润滑温度处理不同。原输出见 `inputs/base_forward_reference.csv`。尚缺整机台架的能耗、传动损耗及瞬态温度数据。

## EM61 温度图扩展

新增温点的求解清单、CSV 打包及独立复算见 [EM61 全温域查表](EM61_temperature_map.md)。默认仍使用归档三温图。
