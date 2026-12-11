"""run cbs_ta vs ta_plus_cbs on one instance -> verify trajectory and save pair record"""

import sys
import subprocess
import time
import os
import yaml

input_path = sys.argv[1]
stem = os.path.splitext(os.path.basename(input_path))[0]
os.makedirs("results/single_pair", exist_ok=True)

methods = [
    ("cbs_ta", []),
    ("ta_plus_cbs", ["--maxTaskAssignments", "0"]),
]

records = []

# run both solver modes with 30s wall-clock timeout
for method, extra_args in methods:
    out_yaml = f"results/single_pair/{stem}__{method}.yaml"
    log_path = f"results/single_pair/{stem}__{method}.log" 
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
    verify_output = None

    # classify exit status and verify output trajectory
    if timed_out:
        status = "TIMEOUT"
    elif proc.returncode != 0:
        status = "PROCESS_ERROR"
    elif not os.path.exists(out_yaml):
        status = "SEARCH_FAILED"
    else:
        chk = subprocess.run(["python3", "check_trajectory.py", input_path, out_yaml], capture_output=True, text=True)
        verify_output = chk.stdout.strip()
        if chk.returncode != 0:
            status = "INVALID_OUTPUT"
        else:
            status = "SUCCESS"
            with open(out_yaml, encoding="utf-8") as f:
                result = yaml.safe_load(f)
            stats = result["statistics"]
            cost = stats["cost"]
            solver_runtime = stats["runtime"]
            num_task_assignments = stats["numTaskAssignments"]
            if method == "ta_plus_cbs":
                assert num_task_assignments == 1

    records.append({
        "instance": input_path,
        "method": method,
        "extra_args": extra_args,
        "status": status,
        "wall_time": wall_time,
        "solver_runtime": solver_runtime,
        "num_task_assignments": num_task_assignments,
        "cost": cost,
        "verify_output": verify_output,
        "output_yaml": out_yaml,
        "log_path": log_path
    })
    print(method, status, "cost=", cost, "assignments=", num_task_assignments)

    print(method, round(wall_time, 4), "生成结果:", os.path.exists(out_yaml))

with open(f"results/single_pair/{stem}__records.yaml", "w", encoding="utf-8") as f:
    yaml.safe_dump(records, f, sort_keys=False)
