import json
import os

os.environ.setdefault("MPLCONFIGDIR", "/tmp/mpl")
import matplotlib.pyplot as plt

# 1. 读取 summarize_fig3.py 生成的配对统计数据
with open("results/full_1900/fig3_stats.json", encoding="utf-8") as f:
    stats = json.load(f)

meta = stats["metadata"]
per_scale = stats["per_scale"]
histograms = stats["histograms"]

xs = [row["num_agents"] for row in per_scale]

# 2. 创建“上排 3 张折线图 + 下排 2 张直方图”的 2x6 网格画布
fig = plt.figure(figsize=(15.5, 8.8))
gs = fig.add_gridspec(2, 6, hspace=0.38, wspace=0.65)

ax_succ = fig.add_subplot(gs[0, 0:2])
ax_cost = fig.add_subplot(gs[0, 2:4])
ax_time = fig.add_subplot(gs[0, 4:6])
ax_hcost = fig.add_subplot(gs[1, 0:3])
ax_htime = fig.add_subplot(gs[1, 3:6])

# 3. 上左：成功率（每档分母均为全部 100 个实例）
ax_succ.plot(xs, [r["cbs_ok"] for r in per_scale], marker="o", markersize=4, linewidth=1.8, label="CBS-TA")
ax_succ.plot(xs, [r["ta_ok"] for r in per_scale], marker="s", markersize=4, linewidth=1.8, linestyle="--", label="TA+CBS")
ax_succ.set_title("Success Rate (out of 100 instances)")
ax_succ.set_xlabel("Number of Agents")
ax_succ.set_ylabel("Success Rate (%)")
ax_succ.set_xticks([1, 5, 9, 13, 17, 19])
ax_succ.set_ylim(65, 103)
ax_succ.grid(True, alpha=0.3)
ax_succ.legend()

# 4. 上中：平均总路径代价（同一规模两种方法共同成功实例配对均值）
ax_cost.plot(xs, [r["avg_cost_cbs_ta"] for r in per_scale], marker="o", markersize=4, linewidth=1.8, label="CBS-TA")
ax_cost.plot(xs, [r["avg_cost_ta_plus_cbs"] for r in per_scale], marker="s", markersize=4, linewidth=1.8, linestyle="--", label="TA+CBS")
ax_cost.set_title("Average Sum-of-Costs (paired common success)")
ax_cost.set_xlabel("Number of Agents")
ax_cost.set_ylabel("Average Sum of Costs")
ax_cost.set_xticks([1, 5, 9, 13, 17, 19])
ax_cost.grid(True, alpha=0.3)
ax_cost.legend()

# 5. 上右：平均求解时间（同一批共同成功实例，使用 statistics.runtime）
ax_time.plot(xs, [r["avg_runtime_cbs_ta"] for r in per_scale], marker="o", markersize=4, linewidth=1.8, label="CBS-TA")
ax_time.plot(xs, [r["avg_runtime_ta_plus_cbs"] for r in per_scale], marker="s", markersize=4, linewidth=1.8, linestyle="--", label="TA+CBS")
ax_time.set_title("Average Solver Runtime (paired common success)")
ax_time.set_xlabel("Number of Agents")
ax_time.set_ylabel("Runtime (s)")
ax_time.set_xticks([1, 5, 9, 13, 17, 19])
ax_time.grid(True, alpha=0.3)
ax_time.legend()

# 6. 下左：5 / 9 / 19 车总路径代价节省直方图（TA+CBS - CBS-TA，相对频数）
groups = ["5", "9", "19"]
cost_lists = [histograms[g]["cost_savings"] for g in groups]
cost_weights = [[1.0 / len(v)] * len(v) for v in cost_lists]
hist_labels = [f"{g} agents (n={histograms[g]['num_common']})" for g in groups]

# 整数中心分箱 [-0.5, 0.5, ..., 16.5]，确保 100% 覆盖实测值 [0, 16]
cost_bins = [k - 0.5 for k in range(0, 18)]
for v in cost_lists:
    assert all(cost_bins[0] <= x <= cost_bins[-1] for x in v)

ax_hcost.hist(cost_lists, bins=cost_bins, weights=cost_weights, label=hist_labels)
ax_hcost.set_title("Cost Savings Distribution (TA+CBS minus CBS-TA)")
ax_hcost.set_xlabel("Sum-of-Costs Saved")
ax_hcost.set_ylabel("Relative Frequency")
ax_hcost.set_xticks(range(0, 17, 2))
ax_hcost.grid(True, axis="y", alpha=0.3)
ax_hcost.legend()

# 7. 下右：5 / 9 / 19 车求解时间节省直方图（TA+CBS - CBS-TA，秒，保留负值）
time_lists = [histograms[g]["runtime_savings"] for g in groups]
time_weights = [[1.0 / len(v)] * len(v) for v in time_lists]

# 每 1 秒一箱 [-12, -11, ..., 11, 12]，确保 100% 覆盖实测值 [-11.82s, +11.50s]
time_bins = list(range(-12, 13, 1))
for v in time_lists:
    assert all(time_bins[0] <= x <= time_bins[-1] for x in v)

ax_htime.hist(time_lists, bins=time_bins, weights=time_weights, label=hist_labels)
ax_htime.axvline(0.0, color="black", linestyle=":", linewidth=1.0)
ax_htime.set_title("Runtime Savings Distribution (TA+CBS minus CBS-TA)")
ax_htime.set_xlabel("Solver Runtime Saved (s)")
ax_htime.set_ylabel("Relative Frequency")
ax_htime.set_xticks(range(-12, 13, 2))
ax_htime.grid(True, axis="y", alpha=0.3)
ax_htime.legend()

# 8. 总标题与实验口径图注
fig.suptitle(
    "CBS-TA vs. TA+CBS Comparison in Figure 3 (Hönig et al., AAMAS 2018)",
    fontsize=13,
    fontweight="bold",
    y=0.98,
)
caption = (
    f"Benchmark: 8x8 grid, 12 obstacles (18.75%), 1-19 agents x 100 instances (total 1,900 pairs; optional ILP omitted). "
    f"Solver commit: {meta['solver_commit'][:10]} ({meta['build_type']}) on {meta['cpu']}. "
    f"Cutoff: {meta['timeout_seconds']}s process wall-clock; runtime plotted: statistics.runtime (cbs.search)."
)
fig.text(0.5, 0.01, caption, ha="center", fontsize=8.8)

png_path = "results/full_1900/fig3_reproduction.png"
pdf_path = "results/full_1900/fig3_reproduction.pdf"
fig.savefig(png_path, dpi=220, bbox_inches="tight")
fig.savefig(pdf_path, bbox_inches="tight")
print("已生成图表:", png_path, "和", pdf_path)
