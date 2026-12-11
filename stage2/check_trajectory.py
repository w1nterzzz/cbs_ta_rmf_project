"""verify cbs_ta trajectory yaml -> check bounds, obstacles, goals, conflicts and stay_cost"""

import sys
import yaml

input_path = sys.argv[1]
result_path = sys.argv[2]

with open(input_path, encoding="utf-8") as f:
    data = yaml.safe_load(f)

with open(result_path, encoding="utf-8") as f:
    result = yaml.safe_load(f)

# check yaml structure and agent names

if (
    not isinstance(result, dict)
    or not isinstance(result.get("statistics"), dict)
    or "cost" not in result["statistics"]
    or not isinstance(result.get("schedule"), dict)
):
    print("INVALID", ["结果文件结构不完整"])
    sys.exit(1)

expected_agents = {a["name"] for a in data["agents"]}
if set(result["schedule"].keys()) != expected_agents:
    print("INVALID", ["车辆名单不匹配"])
    sys.exit(1)

if any(
    not isinstance(path, list)
    or not path
    or any(not isinstance(s, dict) or "x" not in s or "y" not in s for s in path)
    for path in result["schedule"].values()
):
    print("INVALID", ["存在空轨迹或状态缺少坐标"])
    sys.exit(1)

width, height = data["map"]["dimensions"]
obstacles = {(x, y) for x, y in (data["map"].get("obstacles") or [])}
used_goals = set()
total_cost = 0
stay_cost = 0
errors = []

# check each agent start, goal uniqueness, step validity and cost
for agent in data["agents"]:
    name = agent["name"]
    path = result["schedule"][name]
    start_pos = tuple(agent["start"])
    potential_goals = {tuple(g) for g in agent["potentialGoals"]}

    actual_start = (path[0]["x"], path[0]["y"])
    if actual_start != start_pos:
        errors.append((name, "起点不一致", actual_start))

    actual_goal = (path[-1]["x"], path[-1]["y"])
    if actual_goal in used_goals:
        errors.append((name, "终点重复", actual_goal))
    used_goals.add(actual_goal)

    if actual_goal not in potential_goals:
        errors.append((name, "终点不在候选目标中", actual_goal))

    cost = 0
    for step, state in enumerate(path):
        x, y = state["x"], state["y"]
        pos = (x, y)
        if not (0 <= x < width and 0 <= y < height):
            errors.append((name, step, "坐标越界"))
        if pos in obstacles:
            errors.append((name, step, "坐标在障碍物上"))
        if step > 0:
            prev_x, prev_y = path[step - 1]["x"], path[step - 1]["y"]
            distance = abs(x - prev_x) + abs(y - prev_y)
            if distance > 1:
                errors.append((name, step, "坐标跳跃超过1"))
            elif distance == 1 or pos != actual_goal:
                cost += 1
    stay_step = len(path) - 1
    while stay_step > 0 and (path[stay_step - 1]["x"], path[stay_step - 1]["y"]) == actual_goal:
        stay_step -= 1

    total_cost += cost
    stay_cost += stay_step 

# check vertex and edge-swap conflicts across all steps
num_steps = max(len(path) for path in result["schedule"].values())
for step in range(num_steps):
    occupied = set()
    moves = set()
    for name, path in result["schedule"].items():
        state = path[min(step, len(path) - 1)]
        end = (state["x"], state["y"])
        if end in occupied:
            errors.append((name, step, "顶点冲突"))
        occupied.add(end)
        if step > 0:
            prev_state = path[min(step - 1, len(path) - 1)]
            start = (prev_state["x"], prev_state["y"])
            if start != end and (end, start) in moves:
                errors.append((name, step, "对向换边"))
            moves.add((start, end))

# verify reported statistics.cost
reported_cost = result["statistics"]["cost"]
if total_cost != reported_cost:
    errors.append(("总代价不一致", total_cost, reported_cost))

if errors:
    print("INVALID", errors)
    sys.exit(1)

print(f"VALID cost={total_cost} stay_cost={stay_cost}")
