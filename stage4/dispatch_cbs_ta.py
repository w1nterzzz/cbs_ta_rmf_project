#!/usr/bin/env python3
"""Dispatch CBS-TA assigned goals to Open-RMF Office robots."""

import argparse
import json
import time
import uuid
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy as Durability
from rclpy.qos import QoSHistoryPolicy as History
from rclpy.qos import QoSProfile
from rclpy.qos import QoSReliabilityPolicy as Reliability

from rmf_task_msgs.msg import ApiRequest, ApiResponse

import yaml


def resolve_repo_dir(base_dir: Path) -> Path:
    """Resolve main project root from either standalone or archived stage4."""
    if (base_dir.parent / 'stage3').is_dir():
        return base_dir.parent
    return base_dir.parent / 'cbs_ta_rmf_project'


class CbsTaDispatcher(Node):
    """Send directed robot_task_request messages to Open-RMF."""

    def __init__(self, use_sim_time: bool = True):
        """Initialize dispatcher node and RMF task API topics."""
        super().__init__('cbs_ta_dispatcher')

        if use_sim_time:
            self.set_parameters([
                Parameter('use_sim_time', Parameter.Type.BOOL, True)
            ])

        self.responses = {}

        api_qos = QoSProfile(
            history=History.KEEP_LAST,
            depth=10,
            reliability=Reliability.RELIABLE,
            durability=Durability.TRANSIENT_LOCAL,
        )

        self.req_pub = self.create_publisher(
            ApiRequest, 'task_api_requests', api_qos
        )
        self.resp_sub = self.create_subscription(
            ApiResponse, 'task_api_responses', self._on_response, api_qos
        )

    def _on_response(self, msg: ApiResponse) -> None:
        self.responses[msg.request_id] = json.loads(msg.json_msg)

    def wait_ready(self, timeout_sec: float = 5.0) -> None:
        """Wait for task API subscriber discovery and non-zero sim clock."""
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            has_sub = self.req_pub.get_subscription_count() > 0
            has_clock = self.get_clock().now().nanoseconds > 0
            if has_sub and has_clock:
                return

    def send_directed_go_to_place(
        self, fleet_name: str, robot_name: str, waypoint: str
    ) -> tuple[str, dict]:
        """Dispatch a directed go_to_place request and return its response."""
        now_msg = self.get_clock().now().to_msg()
        now_ms = now_msg.sec * 1000 + round(now_msg.nanosec / 1e6)

        request_id = f'direct_{robot_name}_{uuid.uuid4().hex[:8]}'

        payload = {
            'type': 'robot_task_request',
            'fleet': fleet_name,
            'robot': robot_name,
            'request': {
                'category': 'compose',
                'description': {
                    'category': 'go_to_place',
                    'phases': [
                        {
                            'activity': {
                                'category': 'go_to_place',
                                'description': {
                                    'one_of': [{'waypoint': waypoint}],
                                },
                            }
                        }
                    ],
                },
                'unix_millis_request_time': now_ms,
                'unix_millis_earliest_start_time': now_ms,
                'requester': 'cbs_ta_stage4',
                'fleet_name': fleet_name,
            },
        }

        msg = ApiRequest()
        msg.request_id = request_id
        msg.json_msg = json.dumps(payload)
        self.req_pub.publish(msg)

        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if request_id in self.responses:
                return request_id, self.responses[request_id]

        raise TimeoutError(
            f'Timed out waiting for dispatch response of {robot_name} '
            f'(request_id={request_id})'
        )


def load_dispatch_jobs(
    trajectory_path: Path, mapping_path: Path
) -> list[dict]:
    """Read solver trajectory output and map final goals to RMF waypoints."""
    with open(trajectory_path, 'r', encoding='utf-8') as f:
        plan_data = yaml.safe_load(f)

    with open(mapping_path, 'r', encoding='utf-8') as f:
        map_cfg = yaml.safe_load(f)

    jobs = []
    for agent_name, schedule in plan_data['schedule'].items():
        final_step = schedule[-1]
        goal_key = f"{final_step['x']},{final_step['y']}"
        robot_info = map_cfg['robots'][agent_name]
        goal_info = map_cfg['goals'][goal_key]
        jobs.append({
            'cbs_agent': agent_name,
            'cbs_goal': [final_step['x'], final_step['y']],
            'fleet': map_cfg['fleet_name'],
            'rmf_robot': robot_info['rmf_robot'],
            'waypoint': goal_info['waypoint'],
            'target_xy': goal_info['target_xy'],
        })
    return jobs


def main() -> None:
    """Parse CLI arguments and dispatch mapped CBS-TA tasks."""
    base_dir = Path(__file__).resolve().parent
    repo_dir = resolve_repo_dir(base_dir)
    default_plan = repo_dir / 'stage3' / 'cases' / 'case_c_cbs_ta.yaml'
    default_cfg = base_dir / 'office_mapping.yaml'

    parser = argparse.ArgumentParser(
        description='Dispatch CBS-TA goals to Open-RMF.'
    )
    parser.add_argument('--trajectory', type=Path, default=default_plan)
    parser.add_argument('--mapping', type=Path, default=default_cfg)
    parser.add_argument('--no-sim-time', action='store_true')
    args = parser.parse_args()

    jobs = load_dispatch_jobs(args.trajectory, args.mapping)

    rclpy.init()
    node = CbsTaDispatcher(use_sim_time=not args.no_sim_time)
    try:
        node.wait_ready()
        for job in jobs:
            req_id, resp = node.send_directed_go_to_place(
                fleet_name=job['fleet'],
                robot_name=job['rmf_robot'],
                waypoint=job['waypoint'],
            )
            booking_id = resp.get('state', {}).get('booking', {}).get('id')
            print(
                f"[{job['cbs_agent']} -> {job['cbs_goal']}] "
                f"fleet={job['fleet']} robot={job['rmf_robot']} "
                f"waypoint={job['waypoint']} | request_id={req_id} | "
                f"success={resp.get('success')} | booking_id={booking_id}"
            )
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
