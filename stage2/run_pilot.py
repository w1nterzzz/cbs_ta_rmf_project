"""pilot run on 30 instances (5, 9, 19 agents x 10) -> test timing and verifier flow"""

import os
import subprocess
import time
import yaml

os.makedirs("results/pilot_30", exist_ok=True)

manifest = []
tasks = []

# prepare 30 pilot instances
for num_agents in [5, 9, 19]:
    for ex in range(10):
        raw_path = f"libMultiRobotPlanning/benchmark/8x8_obst12/map_8by8_obst12_agents{num_agents}_ex{ex}.yaml"
        subprocess.run(
            ["python3", "prepare_instance.py", raw_path],
            check=True,
            capture_output=True,
            text=True,
        )
        prepared_path = f"prepared_instances/map_8by8_obst12_agents{num_agents}_ex{ex}.yaml"
        manifest.append(prepared_path)
        tasks.append((num_agents, prepared_path))

with open("results/pilot_30/manifest.yaml", "w", encoding="utf-8") as f:
    yaml.safe_dump(manifest, f, sort_keys=False)
print("已准备实例数:", len(manifest))

os.makedirs("results/pilot_30/runs", exist_ok=True)
methods = [
    ("cbs_ta", []),
    ("ta_plus_cbs", ["--maxTaskAssignments", "0"]),
]
records = []

# run cbs_ta and ta_plus_cbs on each pilot instance
for num_agents, input_path in tasks:
    stem = os.path.splitext(os.path.basename(input_path))[0]
    for method, extra_args in methods:
        out_yaml = f"results/pilot_30/runs/{stem}__{method}.yaml"
        log_path = f"results/pilot_30/runs/{stem}__{method}.log"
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

        records.append({
            "instance": input_path,
            "num_agents": num_agents,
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
        })
        print(
            f"[{len(records)}/60]",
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

assert len(records) == 60

# save pilot summary with timing metadata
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

with open("results/pilot_30/pilot_summary.yaml", "w", encoding="utf-8") as f:
    yaml.safe_dump(summary, f, sort_keys=False)

print("已完成全部试跑记录数:", len(records))
