import math
import subprocess
import tempfile
from pathlib import Path

import yaml


def resolve_repos_root(base_dir: Path) -> Path:
    """find repos/ root folder from standalone or main project dir"""
    if base_dir.parent.name == 'cbs_ta_rmf_project':
        return base_dir.parent.parent
    return base_dir.parent


class OfficeCorridorGrid:
    """build 4-connected corridor grid from rmf nav_graph"""

    def __init__(
        self,
        nav_graph_path: Path,
        level_name: str = 'L1',
        cell_size: float = 1.0,
    ):
        """load L1 vertices and lanes -> rasterize walkable cells and obstacles"""
        with open(nav_graph_path, 'r', encoding='utf-8') as f:
            level_data = yaml.safe_load(f)['levels'][level_name]
        vertices = level_data['vertices']
        lanes = level_data['lanes']

        self.cell_size = cell_size
        xs = [v[0] for v in vertices]
        ys = [v[1] for v in vertices]

        self.min_x = math.floor(min(xs)) - 1.0
        self.min_y = math.floor(min(ys)) - 1.0
        max_x = math.ceil(max(xs)) + 1.0
        max_y = math.ceil(max(ys)) + 1.0

        self.width = int(round((max_x - self.min_x) / cell_size)) + 1
        self.height = int(round((max_y - self.min_y) / cell_size)) + 1

        # rasterize nav_graph lanes into 4-connected free cells
        self.free_cells: set[tuple[int, int]] = set()
        for u_idx, v_idx, _ in lanes:
            x0, y0 = self.world_to_grid(
                vertices[u_idx][0], vertices[u_idx][1]
            )
            x1, y1 = self.world_to_grid(
                vertices[v_idx][0], vertices[v_idx][1]
            )
            steps = max(abs(x1 - x0), abs(y1 - y0), 1) * 4
            px, py = x0, y0
            self.free_cells.add((px, py))
            for s in range(1, steps + 1):
                cx = int(round(x0 + (x1 - x0) * s / steps))
                cy = int(round(y0 + (y1 - y0) * s / steps))
                while px != cx:
                    px += 1 if cx > px else -1
                    self.free_cells.add((px, py))
                while py != cy:
                    py += 1 if cy > py else -1
                    self.free_cells.add((px, py))

        self.obstacles = [
            [gx, gy]
            for gx in range(self.width)
            for gy in range(self.height)
            if (gx, gy) not in self.free_cells
        ]

        # map named waypoints to grid cells and world xy
        self.waypoint_cells: dict[str, tuple[int, int]] = {}
        self.waypoint_xy: dict[str, tuple[float, float]] = {}
        for vx, vy, props in vertices:
            wp_name = props.get('name', '')
            if wp_name:
                self.waypoint_cells[wp_name] = self.world_to_grid(vx, vy)
                self.waypoint_xy[wp_name] = (
                    round(float(vx), 4),
                    round(float(vy), 4),
                )

    def world_to_grid(self, x: float, y: float) -> tuple[int, int]:
        """world (x, y) -> grid cell (gx, gy)"""
        gx = int(round((x - self.min_x) / self.cell_size))
        gy = int(round((y - self.min_y) / self.cell_size))
        return gx, gy

    def snap_robots(
        self, robot_xy: dict[str, tuple[float, float]]
    ) -> dict[str, list[int]]:
        """snap each bot to nearest free corridor cell without overlap"""
        used: set[tuple[int, int]] = set()
        snapped: dict[str, list[int]] = {}
        for robot_name, (rx, ry) in robot_xy.items():
            best_cell = min(
                (c for c in self.free_cells if c not in used),
                key=lambda c: math.hypot(
                    (self.min_x + c[0] * self.cell_size) - rx,
                    (self.min_y + c[1] * self.cell_size) - ry,
                ),
            )
            used.add(best_cell)
            snapped[robot_name] = [best_cell[0], best_cell[1]]
        return snapped

    def solve_assignment(
        self,
        solver_bin: Path,
        robot_xy: dict[str, tuple[float, float]],
        goal_waypoints: list[str],
        locked_goals: dict[str, str] | None = None,
    ) -> tuple[int, dict[str, str]]:
        """run C++ cbs_ta on live bot positions -> return (cost, bot_to_goal)"""
        snapped_starts = self.snap_robots(robot_xy)
        robot_names = list(robot_xy.keys())
        cell_to_wp = {self.waypoint_cells[w]: w for w in goal_waypoints}
        shared_goals = [list(self.waypoint_cells[w]) for w in goal_waypoints]

        agents_cfg = []
        for r_name in robot_names:
            if locked_goals and r_name in locked_goals:
                p_goals = [list(self.waypoint_cells[locked_goals[r_name]])]
            else:
                p_goals = shared_goals
            agents_cfg.append({
                'name': r_name,
                'start': snapped_starts[r_name],
                'potentialGoals': p_goals,
            })

        instance = {
            'map': {
                'dimensions': [self.width, self.height],
                'obstacles': self.obstacles,
            },
            'agents': agents_cfg,
        }

        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp_path = Path(tmp_dir)
            in_yaml = tmp_path / 'dynamic_in.yaml'
            out_yaml = tmp_path / 'dynamic_out.yaml'
            with open(in_yaml, 'w', encoding='utf-8') as f:
                yaml.safe_dump(instance, f, sort_keys=False)

            subprocess.run(
                [str(solver_bin), '-i', str(in_yaml), '-o', str(out_yaml)],
                cwd=tmp_path,
                check=True,
                capture_output=True,
                text=True,
            )
            with open(out_yaml, 'r', encoding='utf-8') as f:
                result = yaml.safe_load(f)

        assignment: dict[str, str] = {}
        for idx, r_name in enumerate(robot_names):
            last_step = result['schedule'][f'agent{idx}'][-1]
            goal_cell = (last_step['x'], last_step['y'])
            assignment[r_name] = cell_to_wp[goal_cell]

        return int(result['statistics']['cost']), assignment


def main() -> None:
    """quick offline test for mid-corridor replan"""
    base_dir = Path(__file__).resolve().parent
    repos_root = resolve_repos_root(base_dir)
    nav_yaml = (
        repos_root
        / 'stage4'
        / 'rmf_demos_ws'
        / 'install'
        / 'rmf_demos_maps'
        / 'share'
        / 'rmf_demos_maps'
        / 'maps'
        / 'office'
        / 'nav_graphs'
        / '0.yaml'
    )
    solver_bin = (
        repos_root / 'cbs_ta_rmf_project' / 'stage2' / 'build' / 'cbs_ta'
    )

    grid = OfficeCorridorGrid(nav_yaml)
    print(
        f'Grid: {grid.width}x{grid.height}, free={len(grid.free_cells)}, '
        f'waypoints={len(grid.waypoint_cells)}'
    )

    live_xy = {'tinyRobot1': (12.5, -6.95), 'tinyRobot2': (20.4237, -5.3121)}
    active_goals = ['patrol_C', 'pantry']

    keep_cost, keep_map = grid.solve_assignment(
        solver_bin,
        live_xy,
        active_goals,
        locked_goals={'tinyRobot1': 'patrol_C', 'tinyRobot2': 'pantry'},
    )
    replan_cost, replan_map = grid.solve_assignment(
        solver_bin, live_xy, active_goals
    )

    print(f'[Keep old order] cost={keep_cost} -> {keep_map}')
    print(
        f'[CBS-TA replan ] cost={replan_cost} '
        f'(saved {keep_cost - replan_cost}) -> {replan_map}'
    )


if __name__ == '__main__':
    main()
