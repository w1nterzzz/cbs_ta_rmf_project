import argparse
import asyncio
import json
import math
import subprocess
import tempfile
import threading
import time
from pathlib import Path

from dispatch_cbs_ta import (
    CbsTaDispatcher,
    load_dispatch_jobs,
    resolve_repo_dir,
)

import rclpy

from rmf_fleet_msgs.msg import FleetState

import websockets

import yaml


def run_live_solver_pair(
    solver_bin: Path, input_yaml: Path, mapping_yaml: Path
) -> dict[str, tuple[int, list[dict]]]:
    """run C++ solver in ta_plus_cbs vs cbs_ta modes -> compare cost and goals"""
    with tempfile.TemporaryDirectory() as tmp_dir:
        tmp_path = Path(tmp_dir)
        out_b = tmp_path / 'ta_plus_cbs.yaml'
        out_c = tmp_path / 'cbs_ta.yaml'

        subprocess.run(
            [
                str(solver_bin), '-i', str(input_yaml),
                '-o', str(out_b), '--maxTaskAssignments', '0',
            ],
            cwd=tmp_path,
            check=True,
            capture_output=True,
            text=True,
        )
        subprocess.run(
            [str(solver_bin), '-i', str(input_yaml), '-o', str(out_c)],
            cwd=tmp_path,
            check=True,
            capture_output=True,
            text=True,
        )

        with open(out_b, 'r', encoding='utf-8') as fb:
            cost_b = yaml.safe_load(fb)['statistics']['cost']
        with open(out_c, 'r', encoding='utf-8') as fc:
            cost_c = yaml.safe_load(fc)['statistics']['cost']

        jobs_b = load_dispatch_jobs(out_b, mapping_yaml)
        jobs_c = load_dispatch_jobs(out_c, mapping_yaml)

    b_by_agent = {j['cbs_agent']: j for j in jobs_b}
    print('Live C++ Solver Task Assignment Comparison')
    print(f'[Before: TA+CBS] grid_cost={cost_b}')
    for j in jobs_b:
        print(
            f"  {j['cbs_agent']} ({j['rmf_robot']}) -> "
            f"{j['cbs_goal']} ({j['waypoint']})"
        )
    print(
        f'[After : CBS-TA] grid_cost={cost_c} '
        f'(saved {cost_b - cost_c} steps)'
    )
    for j in jobs_c:
        old_wp = b_by_agent[j['cbs_agent']]['waypoint']
        print(
            f"  {j['cbs_agent']} ({j['rmf_robot']}): "
            f"{old_wp} -> {j['waypoint']} {j['cbs_goal']}"
        )
    return {'ta_plus_cbs': (cost_b, jobs_b), 'cbs_ta': (cost_c, jobs_c)}


def start_task_ws_server(
    host: str, port: int, connected_evt: threading.Event, on_completed
) -> None:
    """start background ws server to catch rmf task_state_update completed msgs"""

    async def _handle_ws(websocket, path=None):
        connected_evt.set()
        try:
            async for raw_msg in websocket:
                try:
                    envelope = json.loads(raw_msg)
                except Exception:
                    continue
                items = (
                    envelope if isinstance(envelope, list) else [envelope]
                )
                for item in items:
                    if (
                        isinstance(item, dict)
                        and item.get('type') == 'task_state_update'
                    ):
                        task_state = item.get('data', {})
                        if (
                            isinstance(task_state, dict)
                            and task_state.get('status') == 'completed'
                        ):
                            on_completed(task_state)
        except Exception:
            pass

    async def _serve():
        async with websockets.serve(
            _handle_ws, host, port, max_size=None, ping_interval=None
        ):
            await asyncio.Future()

    ws_thread = threading.Thread(
        target=lambda: asyncio.run(_serve()), daemon=True
    )
    ws_thread.start()


def main() -> None:
    """live C++ solve -> dispatch to rmf -> snapshot arrival poses and check tolerance"""
    base_dir = Path(__file__).resolve().parent
    repo_dir = resolve_repo_dir(base_dir)
    default_solver = repo_dir / 'stage2' / 'build' / 'cbs_ta'
    default_input = repo_dir / 'stage3' / 'cases' / 'input.yaml'
    default_cfg = base_dir / 'office_mapping.yaml'
    default_out = base_dir / 'results' / 'office_arrival_evidence.json'

    parser = argparse.ArgumentParser(
        description='Live solve, dispatch and verify RMF.'
    )
    parser.add_argument('--solver', type=Path, default=default_solver)
    parser.add_argument('--input', type=Path, default=default_input)
    parser.add_argument('--mapping', type=Path, default=default_cfg)
    parser.add_argument(
        '--mode', choices=['cbs_ta', 'ta_plus_cbs'], default='cbs_ta'
    )
    parser.add_argument('--output', type=Path, default=default_out)
    parser.add_argument('--ws-port', type=int, default=7878)
    parser.add_argument('--timeout', type=float, default=90.0)
    args = parser.parse_args()

    with open(args.mapping, 'r', encoding='utf-8') as f:
        map_cfg = yaml.safe_load(f)
    expected_level = map_cfg['level_name']
    tolerance_m = float(map_cfg['arrival_tolerance_m'])

    solved = run_live_solver_pair(args.solver, args.input, args.mapping)
    selected_cost, jobs = solved[args.mode]
    print(
        f'\n>>> Dispatching mode [{args.mode}] '
        f'(grid_cost={selected_cost}) to Open-RMF...'
    )

    latest_poses = {}
    completed_records = {}
    ws_connected = threading.Event()

    def on_fleet_state(msg: FleetState) -> None:
        """update latest bot poses from /fleet_states"""
        if msg.name != map_cfg['fleet_name']:
            return
        for robot in msg.robots:
            loc = robot.location
            sim_t = round(loc.t.sec + loc.t.nanosec * 1e-9, 3)
            latest_poses[robot.name] = {
                'sim_time_sec': sim_t,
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
        assigned_robot = task_state.get('assigned_to', {}).get('name', '')
        pose_snapshot = dict(latest_poses.get(assigned_robot, {}))
        completed_records[b_id] = (task_state, pose_snapshot)
        print(
            f'[COMPLETED] booking_id={b_id} robot={assigned_robot} '
            f'pose={pose_snapshot}'
        )

    start_task_ws_server(
        '127.0.0.1', args.ws_port, ws_connected, on_task_completed
    )
    rclpy.init()
    node = CbsTaDispatcher(use_sim_time=True)
    node.create_subscription(FleetState, '/fleet_states', on_fleet_state, 10)

    try:
        node.wait_ready()

        # wait for /fleet_states and ws connection
        prep_deadline = time.monotonic() + 10.0
        while time.monotonic() < prep_deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            all_seen = all(j['rmf_robot'] in latest_poses for j in jobs)
            if all_seen and ws_connected.is_set():
                break

        if not ws_connected.is_set():
            raise RuntimeError(
                f'No RMF WebSocket connection on ws://127.0.0.1:{args.ws_port}'
            )

        # dispatch selected solver jobs to rmf
        dispatched = []
        for job in jobs:
            req_id, resp = node.send_directed_go_to_place(
                fleet_name=job['fleet'],
                robot_name=job['rmf_robot'],
                waypoint=job['waypoint'],
            )
            b_id = resp.get('state', {}).get('booking', {}).get('id')
            print(
                f"[DISPATCHED] {job['cbs_agent']} -> {job['rmf_robot']} -> "
                f"{job['waypoint']} | request_id={req_id} | booking_id={b_id}"
            )
            dispatched.append((job, req_id, resp, b_id))

        # wait for all tasks to finish and check arrival tolerance
        needed_ids = {b_id for _, _, _, b_id in dispatched}
        wait_deadline = time.monotonic() + args.timeout
        while time.monotonic() < wait_deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if needed_ids.issubset(completed_records.keys()):
                break

        if not needed_ids.issubset(completed_records.keys()):
            missing = needed_ids - set(completed_records.keys())
            raise TimeoutError(f'Timed out waiting for booking_id: {missing}')

        evidence_list = []
        for job, req_id, resp, b_id in dispatched:
            t_state, pose = completed_records[b_id]
            assigned_robot = t_state.get('assigned_to', {}).get('name')
            tx, ty = job['target_xy']
            err_m = round(math.hypot(pose['x'] - tx, pose['y'] - ty), 4)
            passed = (
                bool(resp.get('success'))
                and t_state.get('status') == 'completed'
                and assigned_robot == job['rmf_robot']
                and pose.get('level_name') == expected_level
                and err_m <= tolerance_m
            )
            evidence_list.append({
                'cbs_agent': job['cbs_agent'],
                'cbs_goal': job['cbs_goal'],
                'mapped_fleet': job['fleet'],
                'expected_robot': job['rmf_robot'],
                'mapped_waypoint': job['waypoint'],
                'expected_level': expected_level,
                'target_xy': job['target_xy'],
                'tolerance_m': tolerance_m,
                'request_id': req_id,
                'response_success': resp.get('success'),
                'booking_id': b_id,
                'final_status': t_state.get('status'),
                'assigned_robot': assigned_robot,
                'unix_millis_finish_time': (
                    t_state.get('unix_millis_finish_time')
                ),
                'arrival_pose': pose,
                'distance_error_m': err_m,
                'passed': passed,
            })

        summary = {
            'mode': args.mode,
            'grid_cost': selected_cost,
            'all_passed': all(item['passed'] for item in evidence_list),
            'vehicles': evidence_list,
        }
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with open(args.output, 'w', encoding='utf-8') as f:
            json.dump(summary, f, indent=2, ensure_ascii=False)

        print(
            f"\nALL PASSED: {summary['all_passed']} | saved -> {args.output}"
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
