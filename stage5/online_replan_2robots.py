import argparse
import json
import math
import sys
import threading
import time
import uuid
from pathlib import Path

import rclpy
from rmf_fleet_msgs.msg import FleetState
from rmf_task_msgs.msg import ApiRequest

from office_grid import OfficeCorridorGrid, resolve_repos_root

_STAGE4_DIR = (
    resolve_repos_root(Path(__file__).resolve().parent)
    / 'cbs_ta_rmf_project'
    / 'stage4'
)
if str(_STAGE4_DIR) not in sys.path:
    sys.path.insert(0, str(_STAGE4_DIR))
from dispatch_cbs_ta import CbsTaDispatcher
from verify_execution import start_task_ws_server


def cancel_active_task(node: CbsTaDispatcher, booking_id: str) -> tuple[str, dict]:
    """send cancel_task_request to rmf"""
    cancel_req_id = f'cancel_{uuid.uuid4().hex[:8]}'
    msg = ApiRequest()
    msg.request_id = cancel_req_id
    msg.json_msg = json.dumps({
        'type': 'cancel_task_request',
        'task_id': booking_id,
        'labels': ['cbs_ta_online_replan'],
    })
    node.req_pub.publish(msg)

    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if cancel_req_id in node.responses:
            return cancel_req_id, node.responses[cancel_req_id]
    raise TimeoutError(f'timeout: task_id={booking_id}')


def main() -> None:
    """Wave 1: one bot move -> Wave 2 happens in the middle -> trigger CBS-TA reorganize task -> arrive"""
    base_dir = Path(__file__).resolve().parent
    repos_root = resolve_repos_root(base_dir)
    nav_yaml = (
        repos_root / 'stage4' / 'rmf_demos_ws' / 'install' / 'rmf_demos_maps'
        / 'share' / 'rmf_demos_maps' / 'maps' / 'office' / 'nav_graphs' / '0.yaml'
    )
    solver_bin = repos_root / 'cbs_ta_rmf_project' / 'stage2' / 'build' / 'cbs_ta'
    default_out = base_dir / 'results' / 'online_replan_2robots_evidence.json'

    parser = argparse.ArgumentParser(description='2-robot staggered arrival online replan.')
    parser.add_argument('--trigger-dist', type=float, default=2.0)
    parser.add_argument('--tolerance', type=float, default=0.5)
    parser.add_argument('--ws-port', type=int, default=7878)
    parser.add_argument('--timeout', type=float, default=90.0)
    parser.add_argument('--output', type=Path, default=default_out)
    args = parser.parse_args()

    fleet_name = 'tinyRobot'
    robot_a, robot_b = 'tinyRobot1', 'tinyRobot2'     
    wave1_wp, wave2_wp = 'patrol_C', 'pantry'  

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
        prep_deadline = time.monotonic() + 10.0
        while time.monotonic() < prep_deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if robot_a in latest_poses and robot_b in latest_poses and ws_connected.is_set():
                break
        if not ws_connected.is_set():
            raise RuntimeError(f'ws not connected: ws://127.0.0.1:{args.ws_port}')

        # Wave 1: one goal, one bot
        start_pose_a = dict(latest_poses[robot_a])
        w1_req_id, w1_resp = node.send_directed_go_to_place(fleet_name, robot_a, wave1_wp)
        w1_booking_id = w1_resp['state']['booking']['id']
        print(
            f'[WAVE 1 DISPATCH] t={start_pose_a["sim_time_sec"]}s | '
            f'{robot_a} departed -> {wave1_wp} (booking_id={w1_booking_id})'
        )

        # wait for bot1 move trigger_dist
        move_deadline = time.monotonic() + 25.0
        moved_m = 0.0
        while time.monotonic() < move_deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            cur = latest_poses[robot_a]
            moved_m = math.hypot(cur['x'] - start_pose_a['x'], cur['y'] - start_pose_a['y'])
            if moved_m >= args.trigger_dist:
                break
        if moved_m < args.trigger_dist:
            raise TimeoutError(f'{robot_a} moved only {moved_m:.2f}m (< {args.trigger_dist}m)')

        # Wave 2: new goal, fetch real time position -> trigger C++ cbs_ta replanning
        trigger_poses = {
            robot_a: dict(latest_poses[robot_a]),
            robot_b: dict(latest_poses[robot_b]),
        }
        live_xy = {
            r: (p['x'], p['y']) for r, p in trigger_poses.items()
        }
        active_goals = [wave1_wp, wave2_wp]
        keep_map = {robot_a: wave1_wp, robot_b: wave2_wp}

        keep_cost, _ = grid.solve_assignment(
            solver_bin, live_xy, active_goals, locked_goals=keep_map
        )
        replan_cost, new_map = grid.solve_assignment(solver_bin, live_xy, active_goals)
        print(
            f'\n[WAVE 2 ARRIVED @ moved={moved_m:.2f}m] new task={wave2_wp}\n'
            f'  live poses : {live_xy}\n'
            f'  keep old   : grid_cost={keep_cost} -> {keep_map}\n'
            f'  CBS-TA new : grid_cost={replan_cost} (saved {keep_cost - replan_cost}) -> {new_map}'
        )

        # if bot1 goal changed, cancel old task and re-dispatch
        cancel_record = None
        final_dispatches = []
        if new_map[robot_a] != wave1_wp:
            c_req_id, c_resp = cancel_active_task(node, w1_booking_id)
            cancel_record = {
                'cancelled_booking_id': w1_booking_id,
                'cancel_request_id': c_req_id,
                'cancel_success': c_resp.get('success'),
            }
            print(f'[PREEMPTED] cancelled {w1_booking_id} -> success={c_resp.get("success")}')
            # wait 0.3s for fleet adapter to settle before new dispatch
            for _ in range(3):
                rclpy.spin_once(node, timeout_sec=0.1)

            for r_name in (robot_a, robot_b):
                wp = new_map[r_name]
                req_id, resp = node.send_directed_go_to_place(fleet_name, r_name, wp)
                b_id = resp['state']['booking']['id']
                print(f'[RE-DISPATCHED] {r_name} -> {wp} | booking_id={b_id}')
                final_dispatches.append((r_name, wp, req_id, resp, b_id))
        else:
            final_dispatches.append((robot_a, wave1_wp, w1_req_id, w1_resp, w1_booking_id))
            req_id, resp = node.send_directed_go_to_place(fleet_name, robot_b, new_map[robot_b])
            b_id = resp['state']['booking']['id']
            final_dispatches.append((robot_b, new_map[robot_b], req_id, resp, b_id))

        # wait for both tasks to complete and check tolerance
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
                'reassigned_waypoint': wp,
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
                'robot': robot_a,
                'initial_waypoint': wave1_wp,
                'initial_booking_id': w1_booking_id,
                'departure_pose': start_pose_a,
            },
            'wave2_replan': {
                'new_task_waypoint': wave2_wp,
                'trigger_moved_m': round(moved_m, 4),
                'trigger_poses': trigger_poses,
                'keep_old_grid_cost': keep_cost,
                'cbs_ta_replan_grid_cost': replan_cost,
                'saved_grid_steps': keep_cost - replan_cost,
                'new_assignment': new_map,
                'preemption': cancel_record,
            },
            'all_passed': (
                cancel_record is not None
                and bool(cancel_record['cancel_success'])
                and replan_cost < keep_cost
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
