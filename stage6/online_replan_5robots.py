import argparse, itertools, json, math, sys, threading, time
from pathlib import Path

import rclpy
from rmf_fleet_msgs.msg import FleetState

_REPOS_ROOT = Path(__file__).resolve().parent.parent
if _REPOS_ROOT.name == 'cbs_ta_rmf_project':
    _REPOS_ROOT = _REPOS_ROOT.parent
for _sub in ('cbs_ta_rmf_project/stage4', 'cbs_ta_rmf_project/stage5', 'stage5'):
    _p = str(_REPOS_ROOT / _sub)
    if _p not in sys.path:
        sys.path.insert(0, _p)

from dispatch_cbs_ta import CbsTaDispatcher
from office_grid import OfficeCorridorGrid
from online_replan_2robots import cancel_active_task
from verify_execution import start_task_ws_server

def solve_best_subset(
        grid: OfficeCorridorGrid,
        solver_bin: Path,
        robot_xy: dict[str,tuple[float, float]],
        goals: list[str],
) -> tuple[int, dict[str, str]]:
    """pick best k-bot subset via C++ cbs_ta when goals < bots"""
    best_cost = None
    best_map: dict[str, str] = {}
    for sub_bots in itertools.combinations(robot_xy.keys(), len(goals)):
        sub_xy = {r: robot_xy[r] for r in sub_bots}
        cost, assign = grid.solve_assignment(solver_bin, sub_xy, goals)
        if best_cost is None or cost < best_cost:
            best_cost, best_map = cost, assign
    return int(best_cost), best_map

def main() -> None:
    """Wave 1: 2 tasks depart -> Wave 2: +3 tasks -> 5-bot CBS-TA replan & preempt -> arrive"""
    base_dir = Path(__file__).resolve().parent
    nav_yaml = (
        _REPOS_ROOT / 'stage4' / 'rmf_demos_ws' / 'install' / 'rmf_demos_maps'
        / 'share' / 'rmf_demos_maps' / 'maps' / 'office_5robots' / 'nav_graphs' / '0.yaml'
    )
    solver_bin = _REPOS_ROOT / 'cbs_ta_rmf_project' / 'stage2' / 'build' / 'cbs_ta'
    default_out = base_dir / 'results' / 'online_replan_5robots_evidence.json'

    parser = argparse.ArgumentParser(description='Multi-wave fleet online replan.')
    parser.add_argument('--trigger-dist', type=float, default=1.8)
    parser.add_argument('--tolerance', type=float, default=0.5)
    parser.add_argument('--ws-port', type=int, default=7878)
    parser.add_argument('--timeout', type=float, default=150.0)
    parser.add_argument('--output', type=Path, default=default_out)
    args = parser.parse_args()

    fleet_name = 'tinyRobot'
    all_robots = [f'tinyRobot{i}' for i in range(1, 6)]
    wave1_goals = ['pantry', 'patrol_C']
    wave2_new_goals = ['lounge', 'hardware_2', 'coe']
    all_goals = wave1_goals + wave2_new_goals

    grid = OfficeCorridorGrid(nav_yaml)
    latest_poses: dict[str, dict] = {}
    completed_records: dict[str, tuple[dict, dict]] = {}
    ws_connected = threading.Event()

    def on_fleet_state(msg: FleetState) -> None:
        """update latest bot poses from /fleet_states"""
        if msg.name != fleet_name:
            return
        for r in msg.robots:
            loc = r.location
            latest_poses[r.name] = {
                'sim_time_sec': round(loc.t.sec + loc.t.nanosec * 1e-9, 3),
                'level_name': loc.level_name,
                'x': round(float(loc.x), 4),
                'y': round(float(loc.y), 4),
                'yaw': round(float(loc.yaw), 4),
            }

    def on_task_completed(task_state: dict) -> None:
        """save arrival pose snapshot when task completes"""
        b_id = task_state.get('booking', {}).get('id')
        if not b_id or b_id in completed_records:
            return
        r_name = task_state.get('assigned_to', {}).get('name', '')
        snap = dict(latest_poses.get(r_name, {}))
        completed_records[b_id] = (task_state, snap)
        print(f'[COMPLETED] booking_id={b_id} robot={r_name} pose={snap}')

    start_task_ws_server('127.0.0.1', args.ws_port, ws_connected, on_task_completed)
    rclpy.init()
    node = CbsTaDispatcher(use_sim_time=True)
    node.create_subscription(FleetState, '/fleet_states', on_fleet_state, 10)

    try:
        node.wait_ready()
        prep_deadline = time.monotonic() +15.0
        while time.monotonic() < prep_deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if all(r in latest_poses for r in all_robots) and ws_connected.is_set():
                break
        if not ws_connected.is_set():
            raise RuntimeError(f'ws not connected: ws://127.0.0.1:{args.ws_port}')
        if not all(r in latest_poses for r in all_robots):
            raise RuntimeError(f'missing robots in /fleet_states: {set(all_robots) - set(latest_poses)}')

        # Wave 1: pick optimal 2 bots for initial 2 goals and dispatch
        w1_poses = {r: dict(latest_poses[r]) for r in all_robots}
        w1_xy = {r: (p['x'], p['y']) for r, p in w1_poses.items()}
        w1_cost, w1_map = solve_best_subset(grid, solver_bin, w1_xy, wave1_goals)

        w1_dispatches: dict[str, tuple[str, str, dict, str]] = {}
        for r_name, wp in w1_map.items():
            req_id, resp = node.send_directed_go_to_place(fleet_name, r_name, wp)
            b_id = resp['state']['booking']['id']
            w1_dispatches[r_name] = (wp, req_id, resp, b_id)
            print(f'[WAVE 1 DISPATCH] {r_name} -> {wp} (booking_id={b_id})')

        # wait until any Wave 1 bot moves trigger_dist
        move_deadline = time.monotonic() + 30.0
        max_moved_m = 0.0
        while time.monotonic() < move_deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            max_moved_m = max(
                math.hypot(
                    latest_poses[r]['x'] - w1_poses[r]['x'],
                    latest_poses[r]['y'] - w1_poses[r]['y'],
                )
                for r in w1_dispatches
            )
            if max_moved_m >= args.trigger_dist:
                break
        if max_moved_m < args.trigger_dist:
            raise TimeoutError(f'wave1 bots moved only {max_moved_m:.2f}m')

        # Wave 2: new tasks arrive -> 5-bot joint CBS-TA replan on live poses
        trigger_poses = {r: dict(latest_poses[r]) for r in all_robots}
        live_xy = {r: (p['x'], p['y']) for r, p in trigger_poses.items()}

        keep_cost, keep_map = grid.solve_assignment(
            solver_bin, live_xy, all_goals, locked_goals=w1_map
        )
        replan_cost, new_map = grid.solve_assignment(solver_bin, live_xy, all_goals)
        print(
            f'\n[WAVE 2 ARRIVED @ max_moved={max_moved_m:.2f}m] +{wave2_new_goals}\n'
            f'  keep W1 locked : grid_cost={keep_cost} -> {keep_map}\n'
            f'  CBS-TA 5-bot   : grid_cost={replan_cost} (saved {keep_cost - replan_cost}) -> {new_map}'
        )

        # preempt changed in-flight Wave 1 tasks, then dispatch all reassigned/idle bots
        preemptions = []
        for r_name, (old_wp, _, _, old_b_id) in w1_dispatches.items():
            if new_map[r_name] != old_wp:
                c_req_id, c_resp = cancel_active_task(node, old_b_id)
                preemptions.append({
                    'robot': r_name,
                    'old_waypoint': old_wp,
                    'new_waypoint': new_map[r_name],
                    'cancelled_booking_id': old_b_id,
                    'cancel_request_id': c_req_id,
                    'cancel_success': c_resp.get('success'),
                })
                print(f'[PREEMPTED] {r_name}: {old_wp} -> {new_map[r_name]} (cancelled {old_b_id})')

        if preemptions:
            for _ in range(5):
                rclpy.spin_once(node, timeout_sec=0.1)

        final_dispatches = []
        for r_name in all_robots:
            target_wp = new_map[r_name]
            if r_name in w1_dispatches and w1_dispatches[r_name][0] == target_wp:
                old_wp, req_id, resp, b_id = w1_dispatches[r_name]
                final_dispatches.append((r_name, old_wp, req_id, resp, b_id))
            else:
                req_id, resp = node.send_directed_go_to_place(fleet_name, r_name, target_wp)
                b_id = resp['state']['booking']['id']
                print(f'[DISPATCHED] {r_name} -> {target_wp} | booking_id={b_id}')
                final_dispatches.append((r_name, target_wp, req_id, resp, b_id))

        # wait for all active tasks to finish and check arrival tolerance
        needed = {b_id for _, _, _, _, b_id in final_dispatches}
        done_deadline = time.monotonic() + args.timeout
        while time.monotonic() < done_deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if needed.issubset(completed_records.keys()):
                break
        if not needed.issubset(completed_records.keys()):
            raise TimeoutError(f'timeout waiting for tasks: {needed - set(completed_records.keys())}')

        vehicles = []
        for r_name, wp, req_id, resp, b_id in final_dispatches:
            t_state, pose = completed_records[b_id]
            tx, ty = grid.waypoint_xy[wp]
            err_m = round(math.hypot(pose['x'] - tx, pose['y'] - ty), 4)
            assigned = t_state.get('assigned_to', {}).get('name')
            passed = (
                bool(resp.get('success'))
                and t_state.get('status') == 'completed'
                and assigned == r_name
                and pose.get('level_name') == 'L1'
                and err_m <= args.tolerance
            )
            vehicles.append({
                'expected_robot': r_name,
                'final_waypoint': wp,
                'target_xy': [tx, ty],
                'request_id': req_id,
                'booking_id': b_id,
                'final_status': t_state.get('status'),
                'assigned_robot': assigned,
                'arrival_pose': pose,
                'distance_error_m': err_m,
                'passed': passed,
            })

        evidence = {
            'wave1': {
                'goals': wave1_goals,
                'grid_cost': w1_cost,
                'initial_assignment': w1_map,
                'initial_booking_ids': {r: v[3] for r, v in w1_dispatches.items()},
                'initial_poses': w1_poses,
            },
            'wave2_replan': {
                'added_goals': wave2_new_goals,
                'all_active_goals': all_goals,
                'trigger_max_moved_m': round(max_moved_m, 4),
                'trigger_poses': trigger_poses,
                'keep_wave1_locked_grid_cost': keep_cost,
                'keep_wave1_locked_assignment': keep_map,
                'cbs_ta_5robots_grid_cost': replan_cost,
                'saved_grid_steps': keep_cost - replan_cost,
                'new_assignment': new_map,
                'preemptions': preemptions,
            },
            'all_passed': (
                len(preemptions) > 0
                and all(bool(p['cancel_success']) for p in preemptions)
                and replan_cost < keep_cost
                and len(vehicles) == len(all_robots)
                and all(v['passed'] for v in vehicles)
            ),
            'vehicles': vehicles,
        }
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with open(args.output, 'w', encoding='utf-8') as f:
            json.dump(evidence, f, indent=2, ensure_ascii=False)
        print(f"\nALL PASSED: {evidence['all_passed']} | saved -> {args.output}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
