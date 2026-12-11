"""batch convert all 1900 benchmark instances (1..19 agents x 100) and write manifest"""

import os
import yaml
from prepare_instance import prepare_one

manifest = []

for num_agents in range(1, 20):
    for ex in range(100):
        raw_path = f"libMultiRobotPlanning/benchmark/8x8_obst12/map_8by8_obst12_agents{num_agents}_ex{ex}.yaml"
        out_path = prepare_one(raw_path)
        manifest.append(out_path)

os.makedirs("results/full_1900", exist_ok=True)
with open("results/full_1900/manifest.yaml", "w", encoding="utf-8") as f:
    yaml.safe_dump(manifest, f, sort_keys=False)
print("已准备正式实例数:", len(manifest))
