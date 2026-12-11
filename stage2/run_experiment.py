"""full 1900-pair (3800 runs) benchmark runner with jsonl checkpoint resume"""

import os, time, subprocess, yaml, json

tasks = []

for num_agents in range(1, 20):
    for ex in range(100):
        prepared_path = f"prepared_instances/map_8by8_obst12_agents{num_agents}_ex{ex}.yaml"
        tasks.append((num_agents, ex, prepared_path))

os.makedirs("results/full_1900/runs", exist_ok=True)
methods = [
    ("cbs_ta", []),
    ("ta_plus_cbs", ["--maxTaskAssignments", "0"]),
]

records = []
done = set()

# resume finished runs from records.jsonl if present
if os.path.exists("results/full_1900/records.jsonl"):
    with open("results/full_1900/records.jsonl", encoding="utf-8") as f:
        for record in f:
            if record.strip():
                rec = json.loads(record)
                records.append(rec)
                done.add((rec["instance"], rec["method"]))

# run remaining pairs with 30s wall-clock cutoff and trajectory check
for num_agents, ex, input_path in tasks:
    stem = os.path.splitext(os.path.basename(input_path))[0]
    for method, extra_args in methods:
        if (input_path,method) in done:
            continue
        out_yaml = f"results/full_1900/runs/{stem}__{method}.yaml"
        log_path = f"results/full_1900/runs/{stem}__{method}.log"
        if os.path.exists(out_yaml):
            os.remove(out_yaml)

        t0 = time.perf_counter()
        try:
            proc = subprocess.run(
                ["./build/cbs_ta", "-i", input_path, "-o", out_yaml] + extra_args,
                capture_output=True,
                text=True,
                timeout=30.0,
            )
            wall_time = time.perf_counter() - t0
            timed_out = False
            log_text = proc.stdout + proc.stderr
        except subprocess.TimeoutExpired:
            wall_time = time.perf_counter() - t0
            timed_out = True
            log_text = "TIMEOUT\n"

        with open(log_path, "w", encoding="utf-8") as f:
            f.write(log_text)

        solver_runtime = None
        num_task_assignments = None
        cost = None
        stay_cost = None
        verify_output = None

        if timed_out:
            status = "TIMEOUT"
        elif proc.returncode != 0:
            status = "PROCESS_ERROR"
        elif not os.path.exists(out_yaml):
            status = "SEARCH_FAILED"
        else:
            chk = subprocess.run(
                ["python3", "check_trajectory.py", input_path, out_yaml],
                capture_output=True,
                text=True,
            )
            verify_output = chk.stdout.strip()
            if chk.returncode != 0:
                status = "INVALID_OUTPUT"
            else:
                status = "SUCCESS"
                with open(out_yaml, encoding="utf-8") as f:
                    result = yaml.safe_load(f)
                stats = result["statistics"]
                cost = stats["cost"]
                stay_cost = int(verify_output.split("stay_cost=")[1])
                solver_runtime = stats["runtime"]
                num_task_assignments = stats["numTaskAssignments"]
                if method == "ta_plus_cbs":
                    assert num_task_assignments == 1

        rec = {
            "instance": input_path,
            "num_agents": num_agents,
            "ex": ex,
            "method": method,
            "extra_args": extra_args,
            "status": status,
            "wall_time": wall_time,
            "solver_runtime": solver_runtime,
            "num_task_assignments": num_task_assignments,
            "cost": cost,
            "stay_cost": stay_cost,
            "verify_output": verify_output,
            "output_yaml": out_yaml,
            "log_path": log_path,
        }
        records.append(rec)
        with open("results/full_1900/records.jsonl", "a", encoding="utf-8") as f:
            f.write(json.dumps(rec, ensure_ascii=False) + "\n")
        print(
            f"[{len(records)}/3800]",
            stem,
            method,
            status,
            "cost=",
            cost,
            "stay_cost=",
            stay_cost,
            "wall=",
            round(wall_time, 3),
        )

assert len(records) == 3800

summary = {
    "metadata": {
        "cpu": "Intel Core i7-14700KF",
        "solver_commit": "4c75fa20c435c440d8b6bd6dc81668ddc7296ba0",
        "build_type": "Release",
        "timeout_seconds": 30.0,
        "cutoff_clock": "process_wall_time (time.perf_counter)",
        "plot_runtime_field": "solver_runtime (statistics.runtime)",
    },
    "records": records,
}

with open("results/full_1900/summary.json", "w", encoding="utf-8") as f:
    json.dump(summary, f, ensure_ascii=False, indent=2)

print("已完成全部正式实验记录数:", len(records))
