import os
import sys
from collections import deque
import yaml


def prepare_one(input_path):
    """check bfs reachability -> convert single goal to shared potentialGoals pool"""
    output_path = os.path.join("prepared_instances", os.path.basename(input_path))

    with open(input_path, encoding="utf-8") as f:
        data = yaml.safe_load(f)

    width, height = data["map"]["dimensions"]
    obstacles = {(x, y) for x, y in (data["map"].get("obstacles") or [])}
    goals = []

    # bfs check start -> goal reachability for each agent
    for agent in data["agents"]:
        start = tuple(agent["start"])
        target = tuple(agent["goal"])
        assert start not in obstacles and target not in obstacles

        visited = {start}
        queue = deque([start])

        while queue:
            x, y = queue.popleft()
            for nx, ny in [(x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)]:
                if (
                    0 <= nx < width
                    and 0 <= ny < height
                    and (nx, ny) not in obstacles
                    and (nx, ny) not in visited
                ):
                    visited.add((nx, ny))
                    queue.append((nx, ny))

        assert target in visited

        goal = agent["goal"]
        assert goal not in goals
        goals.append(goal)

    # assign shared anonymous goal pool to every agent
    for agent in data["agents"]:
        agent["potentialGoals"] = [[x, y] for x, y in goals]

    os.makedirs("prepared_instances", exist_ok=True)
    with open(output_path, "w", encoding="utf-8") as f:
        yaml.safe_dump(data, f, sort_keys=False)

    return output_path


if __name__ == "__main__":
    out = prepare_one(sys.argv[1])
    print("已生成:", out)
