# CBS-TA Quantitative Reproduction & ROS 2 / Open-RMF Multi-Robot Demo

Quantitative reproduction of **Conflict-Based Search with Optimal Task Assignment (CBS-TA)** (Hönig et al., AAMAS 2018, Figure 3 comparison of CBS-TA vs. TA+CBS), paired with independent trajectory verification and upcoming ROS 2 RViz2 / Open-RMF multi-robot execution demos.

![CBS-TA vs. TA+CBS in Figure 3](stage2/results/full_1900/fig3_reproduction.png)

---

## Project Structure & Roadmap

| Directory | Module | Status |
|---|---|---|
| `stage1/` | Hand-traced 2-agent Conflict-Based Search (CBS) vertex & edge-swap conflict resolution | Completed |
| `stage2/` | CBS-TA vs. TA+CBS baseline, independent trajectory verifier, 1,900-pair (3,800-run) benchmark & Figure 3 reproduction | Completed |
| `stage3/` | ROS 2 Jazzy (`ament_python` + `RViz2`) synchronized replay of conflict & task reassignment | Completed |
| `stage4/` | Open-RMF Office dual-robot (`tinyRobot1`, `tinyRobot2`) goal mapping & task dispatch verification | Planned |

---

## Attribution: Upstream Solvers vs. Original Code

- **Upstream third-party solvers (cloned separately, not modified):**
  - Stage 1 reference CBS solver: [`atb033/multi_agent_path_planning`](https://github.com/atb033/multi_agent_path_planning) (commit `89f69e1`)
  - Stage 2 C++ solver & benchmark instances: [`whoenig/libMultiRobotPlanning`](https://github.com/whoenig/libMultiRobotPlanning) (commit `4c75fa20c435c440d8b6bd6dc81668ddc7296ba0`, `benchmark/8x8_obst12`)
- **Original code authored in this repository:**
  - `stage2/prepare_instance.py`, `stage2/prepare_all.py` — Anonymous-task instance converter (`potentialGoals`), duplicate-goal check, and 4-connected BFS static reachability verification across 1,900 instances.
  - `stage2/check_trajectory.py` — Independent trajectory verifier checking completeness, agent set matching, start/goal validity, unique goal assignment, grid bounds, obstacles, Manhattan step validity, vertex conflicts, edge swaps, solver cost consistency, and permanent-arrival step sum (`stay_cost`).
  - `stage2/run_pair.py`, `stage2/run_pilot.py`, `stage2/run_experiment.py` — Paired experimental runners with 30.0s wall-clock cutoff, status classification, automatic verification, and JSONL checkpoint/resume.
  - `stage2/summarize_fig3.py`, `stage2/plot_fig3.py` — Paired statistical aggregation and 5-panel reproduction plotting.
  - `stage3/cases/` & `stage3/src/cbs_ta_rviz/` — Tri-stage twin-robot evidence (`case_a_root_conflict.yaml`, `case_b_ta_plus_cbs.yaml`, `case_c_cbs_ta.yaml`) and ROS 2 Jazzy `ament_python` synchronized trajectory replay node + RViz2 launch configuration (`MarkerArray`, `nav_msgs/Path`, live conflict highlighting, and `pause_step` frame freeze).

---

## Stage 2 Key Findings (1–19 Agents × 100 Instances = 1,900 Pairs / 3,800 Runs)

- **Environment:** Ubuntu 24.04.5, Intel Core i7-14700KF (single-process sequential execution), CMake `Release` build, 8×8 4-connected grid with 12 obstacles (`18.75%`), 30.0s process wall-clock timeout (`time.perf_counter`), runtime plotted from `statistics.runtime` (`cbs.search`; optional ILP curve omitted).
- **Success rate & validity:** 0 process errors, 0 search errors, and **100% trajectory verification pass rate** across all generated solutions. CBS-TA solved **1,880 / 1,900 (98.95%)** within 30s vs. TA+CBS **1,755 / 1,900 (92.37%)**; at 19 agents, success rate is **98% vs. 72%**.
- **Paired sum-of-costs (`1,751` common-success pairs):** **0 instances** exhibited negative cost savings (`cost(CBS-TA) <= cost(TA+CBS)` holds universally). At 19 agents (`n=71`), average cost drops from **37.14 (TA+CBS)** to **28.37 (CBS-TA)**, saving **8.77 steps** on average (`1` to `16` steps saved on every paired instance).
- **Goal wait-and-leave (`stay_cost` vs. `cost`):** Across 1,880 successful CBS-TA runs, **0 instances** required an agent to step off an already-reached goal (`stay_cost == cost`); across 1,755 successful TA+CBS runs, **711 instances (40.5%)** had `stay_cost > cost` due to locked goal assignments forcing arrived agents to temporarily vacate their goals.

---

## Reproducing Stage 2 Results

### 1. Re-compute statistics & regenerate Figure 3 directly from archived 3,800-run summary
```bash
cd stage2
python3 summarize_fig3.py
python3 plot_fig3.py
```

### 2. Full reproduction from upstream solver (optional, ~1.5h sequential due to 30s timeouts)
```bash
cd stage2
git clone https://github.com/whoenig/libMultiRobotPlanning.git
git -C libMultiRobotPlanning checkout 4c75fa20c435c440d8b6bd6dc81668ddc7296ba0
cmake -B build -S libMultiRobotPlanning -DCMAKE_BUILD_TYPE=Release
cmake --build build --target cbs_ta -j

# Verify 2-agent regression suite (2 valid + 1 edge-swap counterexample)
python3 check_trajectory.py input.yaml cbs_ta.yaml
python3 check_trajectory.py input.yaml ta_plus_cbs.yaml
python3 check_trajectory.py input.yaml edge_swap.yaml   # expected: INVALID (exit code 1)

# Convert all 1,900 benchmark instances & run paired experiment
python3 prepare_all.py
python3 run_experiment.py
python3 summarize_fig3.py
python3 plot_fig3.py
```

---

## Reproducing Stage 3 (ROS 2 Jazzy + RViz2 Synchronized Replay)

`stage3/` replays the same 5×2 twin-robot instance (`cases/input.yaml`) across three stages from the pinned `4c75fa20c4` solver:
- **Case A (`case_a_root_conflict.yaml`)**: Initial root-node assignment (`agent0 -> (4,0)`, `agent1 -> (3,0)`, lower-bound cost `6`), automatically pausing on the first vertex conflict at `t = 3`, `(3, 0)`.
- **Case B (`case_b_ta_plus_cbs.yaml`)**: Locked initial assignment (`TA+CBS`, `--maxTaskAssignments 0`), detouring into alcove `(2, 1)` with conflict-free cost `8`.
- **Case C (`case_c_cbs_ta.yaml`)**: Joint task reassignment (`CBS-TA`, `agent0 -> (3,0)`, `agent1 -> (4,0)`), moving straight in parallel with optimal conflict-free cost `6`.

```bash
cd stage3
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

# 1. Default launch: replay Case A and auto-pause on conflict frame (step 3)
ros2 launch cbs_ta_rviz replay.launch.py

# 2. Replay Case B (TA+CBS detour, cost = 8)
ros2 launch cbs_ta_rviz replay.launch.py \
  trajectory_file:=$(pwd)/cases/case_b_ta_plus_cbs.yaml \
  pause_step:=-1 loop:=true

# 3. Replay Case C (CBS-TA goal swap, cost = 6)
ros2 launch cbs_ta_rviz replay.launch.py \
  trajectory_file:=$(pwd)/cases/case_c_cbs_ta.yaml \
  pause_step:=-1 loop:=true
```

