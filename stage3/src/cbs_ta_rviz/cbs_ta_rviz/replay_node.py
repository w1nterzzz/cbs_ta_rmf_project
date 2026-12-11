from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as RosPath
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
import yaml

AGENT_PALETTE = [
    (0.18, 0.55, 0.98),  # agent0: blue
    (0.98, 0.50, 0.12),  # agent1: orange
    (0.20, 0.78, 0.45),  # agent2: green
    (0.75, 0.35, 0.95),  # agent3: purple
    (0.95, 0.80, 0.15),  # agent4: yellow
]


def make_marker(frame_id, stamp, ns, marker_id, marker_type, pos, scale, rgba):
    """build rviz marker with position, scale and rgba"""
    m = Marker()
    m.header.frame_id = frame_id
    m.header.stamp = stamp
    m.ns = ns
    m.id = marker_id
    m.type = marker_type
    m.action = Marker.ADD
    m.pose.position.x = float(pos[0])
    m.pose.position.y = float(pos[1])
    m.pose.position.z = float(pos[2])
    m.pose.orientation.w = 1.0
    m.scale.x = float(scale[0])
    m.scale.y = float(scale[1])
    m.scale.z = float(scale[2])
    m.color.r = float(rgba[0])
    m.color.g = float(rgba[1])
    m.color.b = float(rgba[2])
    m.color.a = float(rgba[3])
    return m


def _default_cases_dir():
    """find stage3/cases dir from source tree or package share"""
    src_cases = Path(__file__).resolve().parents[3] / 'cases'
    if src_cases.is_dir():
        return src_cases
    return Path(get_package_share_directory('cbs_ta_rviz')).parents[3] / 'cases'


class ReplayNode(Node):
    """sync trajectory step replay in rviz2 with conflict highlight and pause_step"""

    def __init__(self):
        """load map/trajectory yaml -> init marker/path publishers and step timer"""
        super().__init__('cbs_ta_replay')

        cases_dir = _default_cases_dir()

        self.declare_parameter('input_file', str(cases_dir / 'input.yaml'))
        self.declare_parameter(
            'trajectory_file', str(cases_dir / 'case_a_root_conflict.yaml')
        )
        self.declare_parameter('pause_step', -1)
        self.declare_parameter('step_period', 1.0)
        self.declare_parameter('loop', False)

        input_path = Path(self.get_parameter('input_file').value)
        traj_path = Path(self.get_parameter('trajectory_file').value)
        self.pause_step = int(self.get_parameter('pause_step').value)
        self.step_period = float(self.get_parameter('step_period').value)
        self.loop = bool(self.get_parameter('loop').value)
        self.case_name = traj_path.stem

        with open(input_path, 'r', encoding='utf-8') as f:
            input_data = yaml.safe_load(f)

        with open(traj_path, 'r', encoding='utf-8') as f:
            traj_data = yaml.safe_load(f)

        self.map_data = input_data['map']
        self.agents = input_data['agents']
        self.stats = traj_data['statistics']
        self.schedule = traj_data['schedule']

        self.marker_pub = self.create_publisher(MarkerArray, '/cbs_ta/markers', 10)
        self.path_pubs = {}
        for agent in self.agents:
            name = agent['name']
            self.path_pubs[name] = self.create_publisher(
                RosPath, f'/cbs_ta/{name}/path', 10
            )

        self.num_steps = max(len(path) for path in self.schedule.values())
        self.current_step = 0
        self._last_logged_step = None
        self.get_logger().info(
            f'Loaded {traj_path.name} (cost={self.stats["cost"]}, '
            f'steps={self.num_steps}, pause_step={self.pause_step}, loop={self.loop})'
        )
        self.timer = self.create_timer(self.step_period, self.on_timer)

    def on_timer(self):
        """publish grid, bots, paths, conflict box and top hud for current step"""
        now = self.get_clock().now().to_msg()
        arr = MarkerArray()
        summary = []

        width, height = self.map_data['dimensions']

        # draw grid floor and obstacle blocks
        tile_id = 0
        for gx in range(width):
            for gy in range(height):
                arr.markers.append(
                    make_marker(
                        'map', now, 'grid', tile_id, Marker.CUBE,
                        (gx, gy, -0.02), (0.94, 0.94, 0.02),
                        (0.82, 0.84, 0.88, 0.35),
                    )
                )
                tile_id += 1

        for obs_id, (ox, oy) in enumerate(self.map_data.get('obstacles') or []):
            arr.markers.append(
                make_marker(
                    'map', now, 'obstacles', obs_id, Marker.CUBE,
                    (ox, oy, 0.16), (0.86, 0.86, 0.32),
                    (0.28, 0.30, 0.34, 1.0),
                )
            )

        # update each bot pose, check vertex/edge conflicts and publish path trail
        occupied = {}
        moves = {}
        conflicts = []
        for idx, agent in enumerate(self.agents):
            name = agent['name']
            path = self.schedule[name]
            r, g, b = AGENT_PALETTE[idx % len(AGENT_PALETTE)]

            state = path[min(self.current_step, len(path) - 1)]
            pos = (state['x'], state['y'])
            summary.append(f'{name}={pos}')

            if pos in occupied:
                conflicts.append((pos, f'CONFLICT {occupied[pos]}&{name} at {pos}!'))
            else:
                occupied[pos] = name

            if self.current_step > 0:
                prev_s = path[min(self.current_step - 1, len(path) - 1)]
                prev_pos = (prev_s['x'], prev_s['y'])
                if prev_pos != pos and (pos, prev_pos) in moves:
                    other = moves[(pos, prev_pos)]
                    mid = ((prev_pos[0] + pos[0]) / 2.0, (prev_pos[1] + pos[1]) / 2.0)
                    conflicts.append((mid, f'EDGE SWAP {other}&{name} at {pos}!'))
                moves[(prev_pos, pos)] = name

            goal_state = path[-1]
            arr.markers.append(
                make_marker(
                    'map', now, 'goals', idx, Marker.CUBE,
                    (goal_state['x'], goal_state['y'], 0.03),
                    (0.68, 0.68, 0.06), (r, g, b, 0.60),
                )
            )

            arr.markers.append(
                make_marker(
                    'map', now, 'agents', idx, Marker.SPHERE,
                    (pos[0], pos[1], 0.24),
                    (0.46, 0.46, 0.46), (r, g, b, 1.0),
                )
            )

            tag = make_marker(
                'map', now, 'agent_labels', idx, Marker.TEXT_VIEW_FACING,
                (pos[0], pos[1], 0.62 + 0.22 * idx),
                (0.0, 0.0, 0.24), (r, g, b, 1.0),
            )
            tag.text = f"{name}->({goal_state['x']},{goal_state['y']})"
            arr.markers.append(tag)

            trail = RosPath()
            trail.header.frame_id = 'map'
            trail.header.stamp = now
            last_idx = min(self.current_step, len(path) - 1)
            for s in path[:last_idx + 1]:
                ps = PoseStamped()
                ps.header = trail.header
                ps.pose.position.x = float(s['x'])
                ps.pose.position.y = float(s['y'])
                ps.pose.position.z = 0.06
                ps.pose.orientation.w = 1.0
                trail.poses.append(ps)
            self.path_pubs[name].publish(trail)

        # highlight conflict cell and top hud text
        conflict_box = make_marker(
            'map', now, 'conflict', 0, Marker.CUBE,
            (0.0, 0.0, 0.25), (0.92, 0.92, 0.50), (1.0, 0.15, 0.15, 0.50),
        )
        if conflicts:
            c_pos, c_msg = conflicts[0]
            conflict_box.pose.position.x = float(c_pos[0])
            conflict_box.pose.position.y = float(c_pos[1])
            hud_color = (1.0, 0.25, 0.25, 1.0)
            hud_extra = f' | {c_msg}'
        else:
            conflict_box.action = Marker.DELETE
            hud_color = (1.0, 1.0, 1.0, 1.0)
            hud_extra = ''
        arr.markers.append(conflict_box)

        is_paused = (
            self.pause_step >= 0 and self.current_step >= self.pause_step
        )
        pause_tag = ' [PAUSED]' if is_paused else ''

        label = make_marker(
            'map', now, 'hud', 0, Marker.TEXT_VIEW_FACING,
            ((width - 1) / 2.0, float(height) + 0.35, 0.40),
            (0.0, 0.0, 0.34), hud_color,
        )
        label.text = (
            f'[{self.case_name}] Step: {self.current_step}/{self.num_steps - 1} | '
            f"Cost: {self.stats['cost']}{hud_extra}{pause_tag}"
        )
        arr.markers.append(label)

        self.marker_pub.publish(arr)
        if self.current_step != self._last_logged_step:
            self.get_logger().info(
                f'step={self.current_step} | '
                + ', '.join(summary)
                + hud_extra
                + pause_tag
            )
            self._last_logged_step = self.current_step

        if not is_paused:
            if self.current_step < self.num_steps - 1:
                self.current_step += 1
            elif self.loop:
                self.current_step = 0


def main(args=None):
    """start cbs_ta_replay node"""
    rclpy.init(args=args)
    node = ReplayNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
