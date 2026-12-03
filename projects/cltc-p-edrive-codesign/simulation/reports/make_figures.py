"""Scientific figures from the directly evaluated project traces and search archives."""
from pathlib import Path
import os

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
QA = ROOT / "_work" / "writing" / "qa"
if ROOT.drive.upper() == "C:":
    raise RuntimeError("Run from a non-C working copy.")
os.environ.setdefault("MPLCONFIGDIR", str(ROOT / "_work" / "writing" / "mpl"))
os.environ.setdefault("MPLBACKEND", "Agg")
import matplotlib as mpl
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib import font_manager
import numpy as np
import pandas as pd

OUT = HERE / "figures"
OUT.mkdir(exist_ok=True)
QA.mkdir(parents=True, exist_ok=True)
font = Path("C:/Windows/Fonts/msyh.ttc")
if font.is_file():
    font_manager.fontManager.addfont(str(font))
mpl.rcParams.update({"font.family": "sans-serif", "font.sans-serif": ["Microsoft YaHei", "DejaVu Sans"],
    "font.size": 9, "axes.spines.top": False, "axes.spines.right": False,
    "axes.linewidth": .7, "pdf.fonttype": 42, "svg.fonttype": "none", "legend.frameon": False,
    "axes.unicode_minus": False, "savefig.facecolor": "white"})
blue, amber, ink = "#226681", "#AF572E", "#242C34"


def save(fig, stem):
    fig.canvas.draw()
    fig.savefig(OUT / f"{stem}.pdf")
    fig.savefig(OUT / f"{stem}.svg")
    fig.savefig(OUT / f"{stem}.png", dpi=600)
    fig.savefig(QA / f"{stem}.tiff", dpi=600, pil_kwargs={"compression":"tiff_lzw"})
    plt.close(fig)


def tradeoffs():
    fig, ax = plt.subplots(figsize=(6.2, 3.45))
    fig.subplots_adjust(left=.12, right=.97, bottom=.16, top=.77)
    handles = []
    for directory, label, color in [("NSGA2", "同比缩放", blue), ("NSGA2_staged", "分级配齿", amber)]:
        data = pd.read_csv(ROOT / "results" / directory / "evaluations.csv")
        ok = data[data.feasible == 1]
        ax.scatter(ok.systemMass_kg, ok.kWh_per_100km, color=color, s=8, alpha=.29, linewidths=0, zorder=2)
        chosen = pd.read_csv(ROOT / "results" / directory / "comparison.csv").iloc[-1]
        ax.scatter(chosen.systemMass_kg, chosen.kWh_per_100km, marker="D", s=50, facecolor=color,
                   linewidth=.9, edgecolor=ink, zorder=6)
        handles.append(Line2D([], [], marker="o", color=color, ms=5, linestyle="none", label=label+"可行设计"))
    refs = pd.read_csv(ROOT / "results/NSGA2/comparison.csv")
    for i, m, label in [(0, "x", "原始基准（强度超限）"), (1, "s", "上一轮折中")]:
        ax.plot(refs.systemMass_kg[i], refs.kWh_per_100km[i], m, ms=6, mfc="white", mec=ink, color=ink, zorder=5)
        handles.append(Line2D([], [], marker=m, color=ink, mfc="white", ms=5, linestyle="none", label=label))
    handles.append(Line2D([], [], marker="D", mfc="#CCCCCC", mec=ink, color=ink, ms=5, linestyle="none", label="选中折中解"))
    ax.set_xlabel("电机与减速器总质量 / kg")
    ax.set_ylabel("电机端电耗 / (kWh/100 km)")
    ax.grid(axis="y", color="#DCE2E4", lw=.55, zorder=0)
    fig.legend(handles=handles, loc="upper center", ncols=3, fontsize=8, columnspacing=1.2, handletextpad=.3)
    save(fig, "质量与电耗")


def energy():
    checks = pd.read_csv(ROOT / "results/NSGA2_verification/boundary_and_loss_checks.csv")
    c = checks[checks["mode"] == "cold_dynamic"].set_index("design")
    fig, ax = plt.subplots(figsize=(6.2, 3.0))
    fig.subplots_adjust(left=.27, right=.97, bottom=.18, top=.85)
    parts = ["copper_Wh", "core_pm", "mesh", "bearing_Wh", "churning_Wh"]
    c = c.assign(core_pm=c.statorIron_Wh + c.rotorIron_Wh + c.magnet_Wh, mesh=c.mesh1_Wh+c.mesh2_Wh)
    loc = np.arange(len(parts))
    for design, delta, label, color in [("uniform", -.18, "同比缩放", blue), ("staged", .18, "分级配齿", amber)]:
        values = c.loc[design,parts].to_numpy(float) - c.loc["previous",parts].to_numpy(float)
        ax.barh(loc+delta, values, height=.31, color=color, label=label)
    ax.axvline(0, color=ink, lw=.8)
    ax.set_yticks(loc, ["绕组铜损", "铁损与永磁体损耗", "两级啮合损耗", "轴承损耗", "搅油损耗"])
    ax.invert_yaxis()
    ax.set_xlabel("相对上一轮折中方案的循环损耗变化 / Wh")
    fig.legend(*ax.get_legend_handles_labels(), loc="upper center", ncols=2, fontsize=8.5)
    save(fig, "循环损耗差")


def thermal():
    fig, ax = plt.subplots(figsize=(6.2, 2.85))
    fig.subplots_adjust(left=.12, right=.97, bottom=.19, top=.82)
    for file, label, style in [("NSGA2/selected_cycle.csv","同比缩放","-"),("NSGA2_staged/selected_cycle.csv","分级配齿","--")]:
        t = pd.read_csv(ROOT / "results" / file)
        for column, component, color in [("oil_C", "油池", amber), ("windingHot_C", "绕组热点", blue)]:
            ax.plot(t.intervalEnd_s,t[column],color=color,lw=1.15,linestyle=style,label=label+" · "+component)
    ax.set_xlim(0,1800); ax.set_xticks([0,300,600,900,1200,1500,1800])
    ax.grid(axis="y", color="#DCE2E4", lw=.55)
    ax.set_xlabel("CLTC-P 时间 / s"); ax.set_ylabel("温度 / °C")
    fig.legend(*ax.get_legend_handles_labels(),loc="upper center",ncols=4,fontsize=7.5,columnspacing=1.0)
    save(fig, "冷启动温度")


def staged_temperatures():
    trace = pd.read_csv(ROOT / "results/NSGA2_staged/selected_cycle.csv")
    panels = [
        ("a  电机", [("windingHot_C", "绕组热点", blue, "-"),
                    ("magnet_C", "永磁体", "#30796F", "--"),
                    ("motorCase_C", "电机壳体", "#59626D", ":")]),
        ("b  减速器", [("bearingHot_C", "最热轴承", amber, "-"),
                      ("oil_C", "润滑油池", "#30796F", "--"),
                      ("gearCase_C", "减速器壳体", "#59626D", ":")]),
    ]
    fig, axes = plt.subplots(2, 1, figsize=(6.7, 5.2), sharex=True, sharey=True)
    fig.subplots_adjust(left=.12, right=.965, bottom=.12, top=.80, hspace=.43)
    fig.suptitle("CLTC-P 全循环温度预测", y=.965, fontsize=14, fontweight="bold", color=ink)
    fig.text(.5, .906, "分级配齿折中方案  ·  25 °C 冷启动  ·  1 s 步长",
             ha="center", va="center", color="#465560")
    for ax, (title, channels) in zip(axes, panels):
        for column, label, color, style in channels:
            ax.plot(trace.intervalEnd_s, trace[column], label=label, color=color,
                    linestyle=style, linewidth=1.45)
        ax.set_title(title, loc="left", fontweight="bold", fontsize=10, pad=7)
        ax.legend(loc="lower left", bbox_to_anchor=(.20, 1.04), ncols=3,
                  borderaxespad=0, fontsize=8.5, handlelength=2.2, columnspacing=1.35)
        ax.grid(axis="y", color="#DCE2E4", linewidth=.55)
        ax.set_axisbelow(True)
    axes[-1].set_xlim(0, trace.intervalEnd_s.iloc[-1])
    axes[-1].set_xticks(range(0, int(trace.intervalEnd_s.iloc[-1]) + 1, 300))
    axes[-1].set_xlabel("CLTC-P 时间 / s")
    fig.supylabel("温度 / °C", x=.023, y=.46, fontsize=9)
    save(fig, "CLTC-P全循环温度预测")


def coupled_losses():
    trace = pd.read_csv(ROOT / "results/thermal_coupled/cycle_trace.csv")
    time = trace.intervalEnd_s
    teal, graphite = "#30796F", "#59626D"
    panels = [
        ("a  损耗计算输入", "温度 / °C", [
            (trace.windingLossInput_C, "等效绕组温度", blue, "-"),
            (trace.magnetLossInput_C, "永磁体温度", graphite, ":"),
            (trace.oilLossInput_C, "油池温度", teal, "--"),
        ]),
        ("b  电机损耗", "损耗功率 / kW", [
            (trace.copper_W/1000, "铜损", blue, "-"),
            ((trace.statorYoke_W+trace.statorTooth_W)/1000, "定子铁损", amber, "-"),
            ((trace.rotorYoke_W+trace.rotorPole_W)/1000, "转子铁损", teal, "--"),
            (trace.magnet_W/1000, "永磁体损耗", graphite, ":"),
        ]),
        ("c  减速器损耗", "损耗功率 / kW", [
            (trace.mesh1_W/1000, "一级啮合", blue, "-"),
            (trace.mesh2_W/1000, "二级啮合", amber, "-"),
            (trace.bearing_W/1000, "轴承合计", teal, "--"),
            (trace.churning_W/1000, "搅油合计", graphite, ":"),
        ]),
    ]
    fig, axes = plt.subplots(3, 1, figsize=(6.9, 6.7), sharex=True)
    fig.subplots_adjust(left=.13, right=.968, bottom=.10, top=.855, hspace=.49)
    fig.suptitle("CLTC-P 全循环温度反馈与损耗", y=.972, fontsize=14, fontweight="bold", color=ink)
    fig.text(.5, .925, "分级配齿折中方案  ·  25 °C 冷启动  ·  1 s 步长",
             ha="center", va="center", color="#465560")
    for ax, (title, unit, series) in zip(axes, panels):
        for values, label, color, style in series:
            ax.plot(time, values, label=label, color=color, linestyle=style, linewidth=1.13)
        ax.set_title(title, loc="left", fontweight="bold", fontsize=10, pad=7)
        ax.set_ylabel(unit)
        ax.legend(loc="lower left", bbox_to_anchor=(.26, 1.02), ncols=len(series),
                  borderaxespad=0, fontsize=8, handlelength=1.8, columnspacing=.9)
        ax.grid(axis="y", color="#DCE2E4", linewidth=.55)
        ax.set_axisbelow(True)
    axes[1].set_ylim(bottom=0)
    axes[2].set_ylim(bottom=0)
    axes[-1].set_xlim(0, time.iloc[-1])
    axes[-1].set_xticks(range(0, int(time.iloc[-1])+1, 300))
    axes[-1].set_xlabel("CLTC-P 时间 / s")
    save(fig, "CLTC-P全循环动态损耗")


def temperature_feedback_comparison():
    folder = ROOT / "results/thermal_coupled"
    dynamic = pd.read_csv(folder / "cycle_trace.csv")
    fixed = pd.read_csv(folder / "fixed_temperature_trace.csv")
    time = dynamic.intervalEnd_s.to_numpy()
    if not np.array_equal(time, fixed.intervalEnd_s.to_numpy()):
        raise ValueError("The dynamic and fixed temperature runs must cover the same intervals.")
    duration = np.diff(time, prepend=0)
    reference = fixed.oilLossInput_C.iloc[0]
    fig, axes = plt.subplots(3, 1, figsize=(6.9, 6.45), sharex=True)
    fig.subplots_adjust(left=.13, right=.968, bottom=.105, top=.855, hspace=.50)
    fig.suptitle("动态温度与固定温度的 CLTC-P 对比", y=.972,
                 fontsize=14, fontweight="bold", color=ink)
    fig.text(.5, .922, f"同一折中方案  ·  固定温度 {reference:g} °C  ·  差值为动态减固定",
             ha="center", va="center", color="#465560")

    for column, label, color in [
        ("windingLossInput_C", "等效绕组", blue),
        ("magnetLossInput_C", "永磁体", "#30796F"),
        ("oilLossInput_C", "油池", amber),
    ]:
        axes[0].plot(time-duration, dynamic[column], label=label, color=color, linewidth=1.4)
    axes[0].axhline(reference, color="#59626D", linestyle="--", linewidth=1,
                    label="三项固定温度")
    axes[1].plot(time, dynamic.motorLoss_W-fixed.motorLoss_W, color=blue, label="电机",
                 linewidth=1.1)
    axes[1].plot(time, dynamic.gearLoss_W-fixed.gearLoss_W, color=amber, label="减速器",
                 linewidth=1.15)
    terminal_difference = (dynamic.terminal_W-fixed.terminal_W).to_numpy()
    net_energy = np.cumsum(terminal_difference*duration)/3600
    axes[2].plot(np.r_[0, time], np.r_[0, net_energy], color=ink, linewidth=1.5)
    axes[2].plot(time[-1], net_energy[-1], marker="o", markersize=3, color=ink)
    for ax in axes[1:]:
        ax.axhline(0, color="#7D8892", linestyle=":", linewidth=.8)
    for ax, title, unit in zip(axes,
            ["a  损耗输入温度", "b  瞬时损耗差", "c  累计电机端电量差"],
            ["温度 / °C", "功率差 / W", "电量差 / Wh"]):
        ax.set_title(title, loc="left", fontweight="bold", fontsize=10, pad=7)
        ax.set_ylabel(unit)
        ax.grid(axis="y", color="#DCE2E4", linewidth=.55)
        ax.set_axisbelow(True)
    for ax, count in zip(axes[:2], [4, 2]):
        ax.legend(loc="lower left", bbox_to_anchor=(.27, 1.02), ncols=count,
                  borderaxespad=0, fontsize=8, handlelength=1.8, columnspacing=.9)
    axes[-1].set_xlim(0, time[-1])
    axes[-1].set_xticks(range(0, int(time[-1])+1, 300))
    axes[-1].set_xlabel("CLTC-P 时间 / s")
    save(fig, "CLTC-P动态与固定温度对比")


if __name__ == "__main__":
    tradeoffs()
    energy()
    thermal()
    staged_temperatures()
    if (ROOT / "results/thermal_coupled/cycle_trace.csv").is_file():
        coupled_losses()
    if (ROOT / "results/thermal_coupled/fixed_temperature_trace.csv").is_file():
        temperature_feedback_comparison()
