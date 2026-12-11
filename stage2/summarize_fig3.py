"""pair 3800 runs -> compute per-scale success rate, common-success averages and savings"""

import json

with open("results/full_1900/summary.json", encoding="utf-8") as f:
    data = json.load(f)

records = data["records"]
pairs = {}

# group records by (num_agents, ex)
for r in records:
    key = (r["num_agents"], r["ex"])
    if key not in pairs:
        pairs[key] = {}
    pairs[key][r["method"]] = r

assert len(pairs) == 1900

per_scale = []
histograms = {}

# compute paired stats per agent count and 5/9/19 savings histograms
for n in range(1, 20):                           
    group = [pairs[(n, ex)] for ex in range(100)]  

    cbs_ta = sum(1 for p in group if p["cbs_ta"]["status"] == "SUCCESS")
    ta_plus_cbs = sum(1 for p in group if p["ta_plus_cbs"]["status"] == "SUCCESS")

    only_cbs_ta = sum(1 for p in group if p["cbs_ta"]["status"] == "SUCCESS" and p["ta_plus_cbs"]["status"] != "SUCCESS")
    only_ta_plus_cbs = sum(1 for p in group if p["cbs_ta"]["status"] != "SUCCESS" and p["ta_plus_cbs"]["status"] == "SUCCESS")

    both = [p for p in group if p["cbs_ta"]["status"] == "SUCCESS" and p["ta_plus_cbs"]["status"] == "SUCCESS"]

    avg_cost_cbs_ta = sum(p["cbs_ta"]["cost"] for p in both) / len(both)
    avg_cost_ta_plus_cbs = sum(p["ta_plus_cbs"]["cost"] for p in both) / len(both)
    avg_runtime_cbs_ta = sum(p["cbs_ta"]["solver_runtime"] for p in both) / len(both)
    avg_runtime_ta_plus_cbs = sum(p["ta_plus_cbs"]["solver_runtime"] for p in both) / len(both)

    per_scale.append({
        "num_agents": n,
        "cbs_ok": cbs_ta,
        "ta_ok": ta_plus_cbs,
        "only_cbs_ok": only_cbs_ta,
        "only_ta_ok": only_ta_plus_cbs,
        "num_common": len(both),
        "avg_cost_cbs_ta": avg_cost_cbs_ta,
        "avg_cost_ta_plus_cbs": avg_cost_ta_plus_cbs,
        "avg_runtime_cbs_ta": avg_runtime_cbs_ta,
        "avg_runtime_ta_plus_cbs": avg_runtime_ta_plus_cbs,
    })

    if n in [5, 9, 19]:
        cost_savings = [p["ta_plus_cbs"]["cost"] - p["cbs_ta"]["cost"] for p in both]
        runtime_savings = [p["ta_plus_cbs"]["solver_runtime"] - p["cbs_ta"]["solver_runtime"] for p in both]
        histograms[str(n)] = {
            "num_common": len(both),
            "cost_savings": cost_savings,
            "runtime_savings": runtime_savings,
        }

    print(n, cbs_ta, ta_plus_cbs, len(both), round(avg_cost_cbs_ta, 2), round(avg_cost_ta_plus_cbs, 2))

out_data = {
    "metadata": data["metadata"],
    "per_scale": per_scale,
    "histograms": histograms,
}
with open("results/full_1900/fig3_stats.json", "w", encoding="utf-8") as f:
    json.dump(out_data, f, ensure_ascii=False, indent=2)
