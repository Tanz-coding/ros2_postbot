import math
from typing import Optional

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, PoseStamped, Quaternion
from nav2_msgs.action import NavigateThroughPoses
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros

from .risk_aware_astar import Cell, PlanResult, PlannerWeights, RiskAwareAStar


class CampusDeliveryPlanner(Node):
    """Plan campus delivery routes and let Nav2 execute the selected waypoints."""

    _LANDMARKS = (
        ('PARCEL STATION', -5.7, -2.2, (1.0, 0.58, 0.08)),
        ('TEACHING DELIVERY', -5.7, 2.2, (0.95, 0.78, 0.15)),
        ('DORM A LOCKER', 5.6, 2.2, (0.12, 0.73, 0.80)),
        ('DORM B LOCKER', 5.6, -2.2, (0.12, 0.48, 0.92)),
        ('CAMPUS CROSSROADS', 0.0, 0.0, (0.45, 0.78, 0.35)),
    )

    def __init__(self) -> None:
        super().__init__('campus_delivery_planner')

        self.goal_topic = self.declare_parameter(
            'goal_topic', '/campus_delivery/goal'
        ).value
        self.clicked_point_topic = self.declare_parameter(
            'clicked_point_topic', '/clicked_point'
        ).value
        self.path_topic = self.declare_parameter(
            'path_topic', '/campus_delivery/risk_path'
        ).value
        self.baseline_path_topic = self.declare_parameter(
            'baseline_path_topic', '/campus_delivery/baseline_path'
        ).value
        self.execute_route = bool(
            self.declare_parameter('execute_route', True).value
        )
        self.replan_enabled = bool(
            self.declare_parameter('replan_enabled', True).value
        )
        self.replan_cooldown_sec = float(
            self.declare_parameter('replan_cooldown_sec', 2.0).value
        )
        self.waypoint_spacing_m = float(
            self.declare_parameter('waypoint_spacing_m', 0.45).value
        )
        self.obstacle_weight = float(
            self.declare_parameter('obstacle_proximity_weight', 2.5).value
        )
        self.turn_weight = float(
            self.declare_parameter('turn_weight', 0.35).value
        )
        self.dynamic_weight = float(
            self.declare_parameter('dynamic_risk_weight', 6.0).value
        )
        self.obstacle_influence_m = float(
            self.declare_parameter('obstacle_influence_m', 0.35).value
        )
        self.dynamic_influence_m = float(
            self.declare_parameter('dynamic_influence_m', 0.5).value
        )
        self.dynamic_block_radius_m = float(
            self.declare_parameter('dynamic_block_radius_m', 0.15).value
        )

        map_qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(OccupancyGrid, '/map', self._map_cb, map_qos)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, 10)
        self.create_subscription(PoseStamped, self.goal_topic, self._goal_cb, 10)
        self.create_subscription(
            PointStamped, self.clicked_point_topic, self._clicked_point_cb, 10
        )
        self.risk_path_pub = self.create_publisher(Path, self.path_topic, 10)
        self.baseline_path_pub = self.create_publisher(
            Path, self.baseline_path_topic, 10
        )
        marker_qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )
        self.landmark_pub = self.create_publisher(
            MarkerArray, '/campus_delivery/landmarks', marker_qos
        )
        self.create_timer(1.0, self._publish_landmarks)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(
            self, NavigateThroughPoses, '/navigate_through_poses'
        )

        self.latest_map: Optional[OccupancyGrid] = None
        self.latest_scan: Optional[LaserScan] = None
        self.active_goal: Optional[PoseStamped] = None
        self.active_path_cells: list[Cell] = []
        self.latest_dynamic_cells: set[Cell] = set()
        self.last_plan_time_sec = float('-inf')
        self.route_generation = 0

        self.get_logger().info(
            'Campus delivery planner ready. Publish a PoseStamped to '
            f'{self.goal_topic} or click a destination on {self.clicked_point_topic}.'
        )

    def _publish_landmarks(self) -> None:
        markers = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for index, (name, x, y, color) in enumerate(self._LANDMARKS):
            zone = Marker()
            zone.header.frame_id = 'map'
            zone.header.stamp = stamp
            zone.ns = 'delivery_zones'
            zone.id = index
            zone.type = Marker.CYLINDER
            zone.action = Marker.ADD
            zone.pose.position.x = x
            zone.pose.position.y = y
            zone.pose.position.z = 0.02
            zone.pose.orientation.w = 1.0
            zone.scale.x = 0.55
            zone.scale.y = 0.55
            zone.scale.z = 0.04
            zone.color.r, zone.color.g, zone.color.b = color
            zone.color.a = 0.75
            markers.markers.append(zone)

            label = Marker()
            label.header.frame_id = 'map'
            label.header.stamp = stamp
            label.ns = 'delivery_labels'
            label.id = index
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = x
            label.pose.position.y = y + 0.42
            label.pose.position.z = 0.12
            label.pose.orientation.w = 1.0
            label.scale.z = 0.20
            label.color.r = 0.10
            label.color.g = 0.12
            label.color.b = 0.15
            label.color.a = 1.0
            label.text = name
            markers.markers.append(label)
        self.landmark_pub.publish(markers)

    def _map_cb(self, msg: OccupancyGrid) -> None:
        self.latest_map = msg

    def _goal_cb(self, msg: PoseStamped) -> None:
        if msg.header.frame_id and msg.header.frame_id != 'map':
            self.get_logger().warn('Delivery goals must use the map frame')
            return
        msg.header.frame_id = 'map'
        self.active_goal = msg
        self._plan_and_optionally_execute('new delivery goal')

    def _clicked_point_cb(self, msg: PointStamped) -> None:
        pose = PoseStamped()
        pose.header = msg.header
        pose.pose.position = msg.point
        pose.pose.orientation.w = 1.0
        self._goal_cb(pose)

    def _scan_cb(self, msg: LaserScan) -> None:
        self.latest_scan = msg
        self.latest_dynamic_cells = self._laser_dynamic_cells(msg)
        if (
            not self.replan_enabled
            or self.active_goal is None
            or not self.active_path_cells
            or not self.latest_dynamic_cells
        ):
            return

        now_sec = self.get_clock().now().nanoseconds / 1e9
        if now_sec - self.last_plan_time_sec < self.replan_cooldown_sec:
            return
        if self._dynamic_obstacle_intersects_route():
            self.get_logger().warn(
                '[CD-RA*] Temporary obstacle detected on route; replanning.'
            )
            self._plan_and_optionally_execute('temporary obstacle')

    def _plan_and_optionally_execute(self, reason: str) -> None:
        grid = self.latest_map
        goal = self.active_goal
        if grid is None or goal is None:
            self.get_logger().warn('Cannot plan before both map and goal are available')
            return

        robot_pose = self._robot_pose()
        if robot_pose is None:
            return

        start = self._world_to_grid(robot_pose.pose.position.x, robot_pose.pose.position.y)
        target = self._world_to_grid(goal.pose.position.x, goal.pose.position.y)
        if start is None or target is None:
            self.get_logger().warn('Start or goal lies outside the map')
            return

        resolution = float(grid.info.resolution)
        planner = RiskAwareAStar(
            PlannerWeights(
                obstacle_proximity=self.obstacle_weight,
                turn=self.turn_weight,
                dynamic_risk=self.dynamic_weight,
                obstacle_influence_cells=max(
                    1, int(math.ceil(self.obstacle_influence_m / resolution))
                ),
                dynamic_influence_cells=max(
                    1, int(math.ceil(self.dynamic_influence_m / resolution))
                ),
                dynamic_block_radius_cells=max(
                    1, int(math.ceil(self.dynamic_block_radius_m / resolution))
                ),
            )
        )
        risk_path = planner.plan(
            grid.data,
            grid.info.width,
            grid.info.height,
            resolution,
            start,
            target,
            self.latest_dynamic_cells,
            risk_aware=True,
        )
        baseline_path = planner.plan(
            grid.data,
            grid.info.width,
            grid.info.height,
            resolution,
            start,
            target,
            risk_aware=False,
        )
        if risk_path is None:
            self.get_logger().error('[CD-RA*] No safe delivery route found')
            return

        self.active_path_cells = risk_path.cells
        self.last_plan_time_sec = self.get_clock().now().nanoseconds / 1e9
        self.risk_path_pub.publish(self._as_path(risk_path.cells))
        if baseline_path is not None:
            self.baseline_path_pub.publish(self._as_path(baseline_path.cells))
        self._log_comparison(reason, baseline_path, risk_path)

        if self.execute_route:
            self._execute_path(risk_path.cells, goal.pose.orientation)

    def _execute_path(self, cells: list[Cell], final_orientation: Quaternion) -> None:
        poses = self._route_waypoints(cells, final_orientation)
        if not poses:
            self.get_logger().warn('No route waypoints to execute')
            return
        if not self.nav_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn(
                'NavigateThroughPoses server is unavailable; route is visualized only'
            )
            return

        action_goal = NavigateThroughPoses.Goal()
        action_goal.poses = poses
        self.route_generation += 1
        generation = self.route_generation
        send_future = self.nav_client.send_goal_async(action_goal)
        send_future.add_done_callback(
            lambda future: self._goal_response_cb(future, generation)
        )

    def _goal_response_cb(self, future, generation: int) -> None:
        if generation != self.route_generation:
            return
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error('Nav2 rejected the campus delivery route')
            return
        self.get_logger().info('Nav2 accepted the campus delivery route')
        result_future = handle.get_result_async()
        result_future.add_done_callback(
            lambda future: self._navigation_result_cb(future, generation)
        )

    def _navigation_result_cb(self, future, generation: int) -> None:
        if generation != self.route_generation:
            return
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('[CD-RA*] Campus delivery route completed')
            self.active_goal = None
            self.active_path_cells = []
        else:
            self.get_logger().warn(f'Campus delivery route finished with status {status}')

    def _robot_pose(self) -> Optional[PoseStamped]:
        try:
            transform = self.tf_buffer.lookup_transform(
                'map', 'base_footprint', rclpy.time.Time()
            )
        except Exception as exc:
            self.get_logger().warn(f'Cannot get robot position for planning: {exc}')
            return None
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = transform.header.stamp
        pose.pose.position.x = transform.transform.translation.x
        pose.pose.position.y = transform.transform.translation.y
        pose.pose.orientation = transform.transform.rotation
        return pose

    def _laser_dynamic_cells(self, scan: LaserScan) -> set[Cell]:
        grid = self.latest_map
        robot_pose = self._robot_pose()
        if grid is None or robot_pose is None:
            return set()
        yaw = self._yaw(robot_pose.pose.orientation)
        result: set[Cell] = set()
        for index, distance in enumerate(scan.ranges):
            if not math.isfinite(distance):
                continue
            if distance < scan.range_min or distance > scan.range_max:
                continue
            angle = yaw + scan.angle_min + index * scan.angle_increment
            cell = self._world_to_grid(
                robot_pose.pose.position.x + distance * math.cos(angle),
                robot_pose.pose.position.y + distance * math.sin(angle),
            )
            if cell is not None and self._is_new_dynamic_obstacle(cell):
                result.add(cell)
        return result

    def _dynamic_obstacle_intersects_route(self) -> bool:
        grid = self.latest_map
        if grid is None:
            return False
        radius = max(
            1, int(math.ceil(self.dynamic_influence_m / grid.info.resolution))
        )
        route = self.active_path_cells[3:]
        return any(
            math.hypot(px - ox, py - oy) <= radius
            for px, py in route
            for ox, oy in self.latest_dynamic_cells
        )

    def _route_waypoints(
        self, cells: list[Cell], final_orientation: Quaternion
    ) -> list[PoseStamped]:
        if len(cells) < 2:
            return []
        grid = self.latest_map
        if grid is None:
            return []
        spacing_cells = max(
            1, int(math.ceil(self.waypoint_spacing_m / grid.info.resolution))
        )
        selected = [cells[0]]
        previous_direction: Optional[Cell] = None
        for index in range(1, len(cells) - 1):
            a = cells[index - 1]
            b = cells[index]
            direction = (b[0] - a[0], b[1] - a[1])
            distance = math.hypot(b[0] - selected[-1][0], b[1] - selected[-1][1])
            if (
                previous_direction is not None and direction != previous_direction
            ) or distance >= spacing_cells:
                selected.append(b)
            previous_direction = direction
        selected.append(cells[-1])

        poses: list[PoseStamped] = []
        for index, cell in enumerate(selected[1:]):
            pose = self._cell_pose(cell)
            if index + 2 < len(selected):
                following = selected[index + 2]
                yaw = math.atan2(following[1] - cell[1], following[0] - cell[0])
                pose.pose.orientation = self._quaternion(yaw)
            else:
                pose.pose.orientation = final_orientation
            poses.append(pose)
        return poses

    def _as_path(self, cells: list[Cell]) -> Path:
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        path.poses = [self._cell_pose(cell) for cell in cells]
        return path

    def _cell_pose(self, cell: Cell) -> PoseStamped:
        x, y = self._grid_to_world(cell)
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.w = 1.0
        return pose

    def _world_to_grid(self, x: float, y: float) -> Optional[Cell]:
        grid = self.latest_map
        if grid is None:
            return None
        origin = grid.info.origin
        theta = self._yaw(origin.orientation)
        dx = x - origin.position.x
        dy = y - origin.position.y
        local_x = math.cos(theta) * dx + math.sin(theta) * dy
        local_y = -math.sin(theta) * dx + math.cos(theta) * dy
        cell = (
            int(math.floor(local_x / grid.info.resolution)),
            int(math.floor(local_y / grid.info.resolution)),
        )
        if not (
            0 <= cell[0] < grid.info.width and 0 <= cell[1] < grid.info.height
        ):
            return None
        return cell

    def _grid_to_world(self, cell: Cell) -> tuple[float, float]:
        grid = self.latest_map
        assert grid is not None
        theta = self._yaw(grid.info.origin.orientation)
        local_x = (cell[0] + 0.5) * grid.info.resolution
        local_y = (cell[1] + 0.5) * grid.info.resolution
        return (
            grid.info.origin.position.x
            + math.cos(theta) * local_x
            - math.sin(theta) * local_y,
            grid.info.origin.position.y
            + math.sin(theta) * local_x
            + math.cos(theta) * local_y,
        )

    def _is_new_dynamic_obstacle(self, cell: Cell) -> bool:
        grid = self.latest_map
        assert grid is not None
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                x = cell[0] + dx
                y = cell[1] + dy
                if not (0 <= x < grid.info.width and 0 <= y < grid.info.height):
                    return False
                value = grid.data[y * grid.info.width + x]
                if value < 0 or value >= 65:
                    return False
        return True

    def _log_comparison(
        self, reason: str, baseline: Optional[PlanResult], risk: PlanResult
    ) -> None:
        if baseline is None:
            baseline_text = 'baseline=unavailable'
        else:
            baseline_text = (
                f'baseline length={baseline.path_length_m:.2f}m '
                f'turns={baseline.turns} clearance={baseline.min_clearance_m:.2f}m'
            )
        self.get_logger().info(
            f'[CD-RA*] {reason}: {baseline_text}; '
            f'improved length={risk.path_length_m:.2f}m turns={risk.turns} '
            f'clearance={risk.min_clearance_m:.2f}m cost={risk.total_cost:.2f}'
        )

    @staticmethod
    def _yaw(q: Quaternion) -> float:
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def _quaternion(yaw: float) -> Quaternion:
        q = Quaternion()
        q.z = math.sin(yaw / 2.0)
        q.w = math.cos(yaw / 2.0)
        return q


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CampusDeliveryPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
