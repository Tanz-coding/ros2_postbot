import math
import shlex
import shutil
import subprocess
import binascii
import struct
import zlib
from datetime import datetime
from pathlib import Path
from typing import Optional

import rclpy
from action_msgs.msg import GoalStatusArray, GoalStatus
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from visualization_msgs.msg import Marker

import tf2_ros


# Minimal 5×7 bitmap font for legend labels (bit4..bit0 = columns left→right)
_FONT_5X7 = {
    ' ': [0, 0, 0, 0, 0, 0, 0],
    '/': [0x01, 0x02, 0x02, 0x04, 0x08, 0x08, 0x10],
    'A': [0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
    'B': [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E],
    'C': [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E],
    'D': [0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E],
    'E': [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
    'F': [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
    'G': [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0E],
    'H': [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
    'I': [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E],
    'K': [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11],
    'L': [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F],
    'M': [0x11, 0x1B, 0x15, 0x11, 0x11, 0x11, 0x11],
    'N': [0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11],
    'O': [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
    'P': [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
    'R': [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
    'S': [0x0E, 0x11, 0x10, 0x0E, 0x01, 0x11, 0x0E],
    'T': [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
    'U': [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
    'W': [0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11],
    'Y': [0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04],
    '0': [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
    '1': [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
    '2': [0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F],
    '3': [0x1F, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0E],
    '4': [0x08, 0x0C, 0x0A, 0x11, 0x1F, 0x01, 0x01],
    '5': [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
    '6': [0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E],
    '7': [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
    '8': [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
    '9': [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x11, 0x0E],
    '.': [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C],
    ':': [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00],
    '%': [0x18, 0x19, 0x02, 0x04, 0x08, 0x13, 0x03],
    '-': [0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00],
}


class MissionSupervisor(Node):
    def __init__(self) -> None:
        super().__init__('mission_supervisor')

        self.scan_topic = self.declare_parameter('scan_topic', '/scan').value
        self.map_topic = self.declare_parameter('map_topic', '/map').value
        self.marker_topic = self.declare_parameter('marker_topic', '/mission_markers').value
        self.danger_distance = float(self.declare_parameter('danger_distance', 0.35).value)
        self.warn_distance = float(self.declare_parameter('warn_distance', 0.6).value)
        self.front_angle_deg = float(self.declare_parameter('front_angle_deg', 30.0).value)
        self.speech_enabled = bool(self.declare_parameter('speech_enabled', True).value)
        self.speech_cmd = self.declare_parameter('speech_cmd', 'espeak-ng').value
        self.speech_cooldown_sec = float(self.declare_parameter('speech_cooldown_sec', 8.0).value)
        self.local_snapshot_size_m = float(
            self.declare_parameter('local_snapshot_size_m', 6.0).value
        )
        self.snapshot_rotation_deg = int(
            self.declare_parameter('snapshot_rotation_deg', 90).value
        ) % 360
        if self.snapshot_rotation_deg not in (0, 90, 180, 270):
            self.get_logger().warn(
                'snapshot_rotation_deg must be one of 0, 90, 180, or 270; using 0'
            )
            self.snapshot_rotation_deg = 0
        nav_status_topic = self.declare_parameter(
            'nav_status_topic', '/navigate_to_pose/_action/status'
        ).value
        route_nav_status_topic = self.declare_parameter(
            'route_nav_status_topic', '/navigate_through_poses/_action/status'
        ).value

        default_photos_dir = str(Path.home() / 'ros2_ws' / 'src' / 'slam_nav2_demo' / 'photos')
        self.photos_dir = Path(self.declare_parameter('photos_dir', default_photos_dir).value)
        self.photos_dir.mkdir(parents=True, exist_ok=True)

        # TF buffer — used to get robot position when navigation succeeds
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # /map uses transient_local QoS — must match or we never receive it
        map_qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )

        self.marker_pub = self.create_publisher(Marker, self.marker_topic, 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(LaserScan, self.scan_topic, self._scan_cb, 10)
        self.create_subscription(OccupancyGrid, self.map_topic, self._map_cb, map_qos)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)

        # Monitor Nav2 NavigateToPose action status
        self.create_subscription(
            GoalStatusArray, nav_status_topic, self._nav_status_cb, 10
        )
        self.create_subscription(
            GoalStatusArray, route_nav_status_topic, self._nav_status_cb, 10
        )

        # Periodic status log
        self.create_timer(5.0, self._status_log)

        self.latest_map: Optional[OccupancyGrid] = None
        self.latest_scan: Optional[LaserScan] = None
        self.last_scan_state = 'UNKNOWN'
        self.last_front_min = float('inf')
        self.last_warn_time = 0.0
        self._is_pausing = False
        self._pause_end_time = 0.0
        
        self.total_distance = 0.0
        self.last_odom_pose = None
        self.battery_level = 100.0  # Virtual battery

        self.last_speech_time = None
        self._handled_goal_ids: set = set()
        self._nav_succeeded_count = 0

        # Parse speech command (supports arguments, e.g. "espeak-ng -v en")
        self._speech_cmd_tokens = shlex.split(self.speech_cmd) if self.speech_cmd else []
        if self.speech_enabled:
            if not self._speech_cmd_tokens:
                self.get_logger().warn('speech_cmd is empty — speech disabled')
            elif shutil.which(self._speech_cmd_tokens[0]) is None:
                self.get_logger().warn(
                    f'Speech command not found: {self._speech_cmd_tokens[0]}'
                )
            else:
                self.get_logger().info(
                    f'Speech command ready: {" ".join(self._speech_cmd_tokens)} <text>'
                )

        self.get_logger().info(
            'mission_supervisor started. Monitoring Nav2 action status on: '
            f'{nav_status_topic}, {route_nav_status_topic}'
        )

    # ── /map ──
    def _map_cb(self, msg: OccupancyGrid) -> None:
        self.latest_map = msg

    # ── /odom ──
    def _odom_cb(self, msg: Odometry) -> None:
        pos = msg.pose.pose.position
        if self.last_odom_pose is not None:
            dx = pos.x - self.last_odom_pose.x
            dy = pos.y - self.last_odom_pose.y
            dist = math.hypot(dx, dy)
            self.total_distance += dist
            # Battery drops a bit for every meter (virtual logic)
            self.battery_level = max(0.0, 100.0 - (self.total_distance / 0.5))
        self.last_odom_pose = pos

    # ── /scan — obstacle warning ──
    def _scan_cb(self, msg: LaserScan) -> None:
        self.latest_scan = msg
        ranges = msg.ranges
        if not ranges:
            return

        angle_min = msg.angle_min
        angle_increment = msg.angle_increment
        half_angle = math.radians(self.front_angle_deg)

        valid_distances = []
        for i, distance in enumerate(ranges):
            angle = angle_min + i * angle_increment
            if -half_angle <= angle <= half_angle and math.isfinite(distance):
                valid_distances.append(distance)

        if not valid_distances:
            return

        self.last_front_min = min(valid_distances)

        # Enforce pause by sending zero velocity
        now_sec = self.get_clock().now().nanoseconds / 1e9
        if self._is_pausing:
            if now_sec < self._pause_end_time:
                stop_msg = Twist()
                stop_msg.linear.x = 0.0
                stop_msg.angular.z = 0.0
                self.cmd_vel_pub.publish(stop_msg)
                return  # Skip further logic when pausing to ensure full stop
            else:
                self._is_pausing = False
                self.get_logger().info("[SAFETY] 1 second passed. Resuming navigation.")

        if self.last_front_min <= self.danger_distance:
            state = 'DANGER'
            color = (1.0, 0.1, 0.1)

            # Warning & Pause Feature (Idea 1)
            if now_sec - self.last_warn_time > 10.0:  # Warning cooldown
                self.last_warn_time = now_sec
                self.get_logger().warn("[SAFETY] Obstacle too close! Emitting warning and pausing for 1s...")
                self._speak("Warning, please give way")
                self._is_pausing = True
                self._pause_end_time = now_sec + 1.0

        elif self.last_front_min <= self.warn_distance:
            state = 'WARN'
            color = (1.0, 0.8, 0.1)
        else:
            state = 'SAFE'
            color = (0.2, 0.9, 0.2)

        self.last_scan_state = state
        self._publish_marker(state, self.last_front_min, color)

    def _publish_marker(self, state: str, front_min: float, color: tuple) -> None:
        marker = Marker()
        marker.header.frame_id = 'base_footprint'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'mission_supervisor'
        marker.id = 1
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.pose.position.x = 0.0
        marker.pose.position.y = 0.0
        marker.pose.position.z = 1.0
        marker.scale.z = 0.2
        marker.color.a = 1.0
        marker.color.r = float(color[0])
        marker.color.g = float(color[1])
        marker.color.b = float(color[2])
        marker.text = f'{state} | front_min={front_min:.2f}m'
        self.marker_pub.publish(marker)

    # ── Nav2 action status — detect navigation success ──
    def _nav_status_cb(self, msg: GoalStatusArray) -> None:
        for status_info in msg.status_list:
            goal_id = bytes(status_info.goal_info.goal_id.uuid)
            if goal_id in self._handled_goal_ids:
                continue
            if status_info.status == GoalStatus.STATUS_SUCCEEDED:
                self._handled_goal_ids.add(goal_id)
                self._nav_succeeded_count += 1
                self.get_logger().info('Nav2 navigation SUCCEEDED — triggering snapshot & speech')
                self._on_navigation_succeeded()

    def _on_navigation_succeeded(self) -> None:
        # Try to get the robot's current (= goal) position via TF
        label = f'goal_{datetime.now().strftime("%H%M%S")}'
        robot_x = None
        robot_y = None
        robot_yaw = None
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            robot_x = t.transform.translation.x
            robot_y = t.transform.translation.y
            robot_yaw = self._quat_to_yaw(
                t.transform.rotation.x,
                t.transform.rotation.y,
                t.transform.rotation.z,
                t.transform.rotation.w,
            )
            label = f'goal_{robot_x:.2f}_{robot_y:.2f}'
            self.get_logger().info(f'Robot position at arrival: x={robot_x:.2f}, y={robot_y:.2f}')
        except Exception as e:
            self.get_logger().warn(f'TF lookup at arrival failed: {e}')

        snapshot_path = self._save_map_snapshot(label, robot_x, robot_y, robot_yaw)

        if snapshot_path:
            text = (
                f'Arrived at destination. '
                f'Obstacle state is {self.last_scan_state}. '
                f'Colored scene snapshot saved.'
            )
        else:
            text = (
                f'Arrived at destination. '
                f'Obstacle state is {self.last_scan_state}. '
                f'No scene snapshot available.'
            )

        self._speak(text)

    # ── Periodic status ──
    def _status_log(self) -> None:
        self.get_logger().info(
            f'[STATUS] nav_succeeded={self._nav_succeeded_count} '
            f'map_received={self.latest_map is not None} '
            f'scan_state={self.last_scan_state}'
        )

    # ── Map snapshot ──
    def _save_map_snapshot(
        self,
        label: str,
        robot_x: Optional[float] = None,
        robot_y: Optional[float] = None,
        robot_yaw: Optional[float] = None,
    ) -> Optional[Path]:
        if self.latest_map is None:
            self.get_logger().warn('No /map received yet, cannot save snapshot')
            return None

        grid = self.latest_map
        width = grid.info.width
        height = grid.info.height
        resolution = float(grid.info.resolution)
        if width == 0 or height == 0:
            return None

        origin_x = grid.info.origin.position.x
        origin_y = grid.info.origin.position.y
        crop_cells = max(1, int((self.local_snapshot_size_m / 2.0) / resolution))

        center_x = width // 2
        center_y = height // 2
        if robot_x is not None and robot_y is not None:
            center_x = int((robot_x - origin_x) / resolution)
            center_y = int((robot_y - origin_y) / resolution)

        x_min = max(0, center_x - crop_cells)
        x_max = min(width - 1, center_x + crop_cells)
        y_min = max(0, center_y - crop_cells)
        y_max = min(height - 1, center_y + crop_cells)

        out_w = x_max - x_min + 1
        out_h = y_max - y_min + 1
        if out_w <= 0 or out_h <= 0:
            return None

        if self.snapshot_rotation_deg in (90, 270):
            img_w = out_h
            map_h = out_w
        else:
            img_w = out_w
            map_h = out_h

        legend_h = 50
        total_h = map_h + legend_h

        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        file_path = self.photos_dir / f'{stamp}_{label}_scene_snapshot.png'

        def occ_to_rgb(value: int) -> tuple[int, int, int]:
            if value < 0:
                return (130, 130, 130)
            if value >= 65:
                return (230, 60, 60)
            return (245, 245, 245)

        def set_pixel(buf: bytearray, px: int, py: int, color: tuple[int, int, int]) -> None:
            if not (0 <= px < img_w and 0 <= py < total_h):
                return
            idx = (py * img_w + px) * 3
            buf[idx] = color[0]
            buf[idx + 1] = color[1]
            buf[idx + 2] = color[2]

        def grid_to_pixel(gx: int, gy: int) -> tuple[int, int]:
            px0 = gx - x_min
            py0 = y_max - gy

            if self.snapshot_rotation_deg == 90:
                return py0, out_w - 1 - px0
            if self.snapshot_rotation_deg == 180:
                return out_w - 1 - px0, out_h - 1 - py0
            if self.snapshot_rotation_deg == 270:
                return out_h - 1 - py0, px0
            return px0, py0

        try:
            rgb = bytearray(img_w * total_h * 3)

            for gy in range(y_min, y_max + 1):
                for gx in range(x_min, x_max + 1):
                    occ = grid.data[gy * width + gx]
                    px, py = grid_to_pixel(gx, gy)
                    set_pixel(rgb, px, py, occ_to_rgb(occ))

            if robot_x is not None and robot_y is not None:
                robot_gx = int((robot_x - origin_x) / resolution)
                robot_gy = int((robot_y - origin_y) / resolution)
                robot_px, robot_py = grid_to_pixel(robot_gx, robot_gy)
                for dy in range(-2, 3):
                    for dx in range(-2, 3):
                        set_pixel(rgb, robot_px + dx, robot_py + dy, (30, 144, 255))

            if (
                self.latest_scan is not None
                and robot_x is not None
                and robot_y is not None
                and robot_yaw is not None
            ):
                scan = self.latest_scan
                for i, distance in enumerate(scan.ranges):
                    if not math.isfinite(distance):
                        continue
                    if distance < scan.range_min or distance > scan.range_max:
                        continue

                    beam_angle = scan.angle_min + i * scan.angle_increment
                    world_angle = robot_yaw + beam_angle
                    hit_x = robot_x + distance * math.cos(world_angle)
                    hit_y = robot_y + distance * math.sin(world_angle)

                    hit_gx = int((hit_x - origin_x) / resolution)
                    hit_gy = int((hit_y - origin_y) / resolution)
                    hit_px, hit_py = grid_to_pixel(hit_gx, hit_gy)

                    if distance <= self.danger_distance:
                        color = (255, 0, 0)
                    elif distance <= self.warn_distance:
                        color = (255, 215, 0)
                    else:
                        color = (0, 200, 0)
                    set_pixel(rgb, hit_px, hit_py, color)

            # Draw colour legend at bottom of image
            self._draw_legend(rgb, img_w, map_h, total_h, set_pixel, self.total_distance, self.battery_level)

            self._write_png(file_path, img_w, total_h, rgb)
            self.get_logger().info(f'Colored scene snapshot saved: {file_path}')
            return file_path
        except Exception as exc:
            self.get_logger().error(f'Failed to save map snapshot: {exc}')
            return None

    @staticmethod
    def _write_png(path: Path, width: int, height: int, rgb: bytes) -> None:
        """Write RGB bytes as a PNG image without external dependencies."""
        if len(rgb) != width * height * 3:
            raise ValueError('RGB buffer size does not match image dimensions')

        def chunk(chunk_type: bytes, data: bytes) -> bytes:
            payload = chunk_type + data
            crc = binascii.crc32(payload) & 0xFFFFFFFF
            return struct.pack('>I', len(data)) + payload + struct.pack('>I', crc)

        scanlines = bytearray()
        row_size = width * 3
        for y in range(height):
            scanlines.append(0)
            start = y * row_size
            scanlines.extend(rgb[start:start + row_size])

        ihdr = struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0)
        with open(path, 'wb') as f:
            f.write(b'\x89PNG\r\n\x1a\n')
            f.write(chunk(b'IHDR', ihdr))
            f.write(chunk(b'IDAT', zlib.compress(bytes(scanlines))))
            f.write(chunk(b'IEND', b''))

    @staticmethod
    def _quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    # ── Legend drawing ──
    @staticmethod
    def _draw_legend(
        buf: bytearray, img_w: int, map_h: int, total_h: int, set_pixel,
        dist: float, batt: float
    ) -> None:
        """Draw minimal colour legend in the area below the map."""
        # Dark background for legend area
        for py in range(map_h, total_h):
            for px in range(img_w):
                set_pixel(buf, px, py, (30, 30, 30))

        y0 = map_h + 8
        x0 = 10
        
        # 1. Robot Info
        for dy in range(7):
            for dx in range(7):
                set_pixel(buf, x0 + dx, y0 + dy, (30, 144, 255))
        MissionSupervisor._draw_text(
            buf, img_w, total_h, x0 + 12, y0, 'ROBOT', (220, 220, 220)
        )
        
        # 2. Odom and Battery
        batt_color = (255, 0, 0) if batt < 20.0 else (0, 255, 0)
        
        MissionSupervisor._draw_text(
            buf, img_w, total_h, x0, y0 + 15, f'DIST: {dist:.1f} M', (255, 255, 255)
        )
        MissionSupervisor._draw_text(
            buf, img_w, total_h, x0, y0 + 30, f'BATT: {batt:.1f}%', batt_color
        )

    @staticmethod
    def _draw_text(
        buf: bytearray, img_w: int, img_h: int,
        x0: int, y0: int, text: str, color: tuple,
    ) -> None:
        """Render *text* using the tiny 5×7 bitmap font."""
        cx = x0
        for ch in text.upper():
            glyph = _FONT_5X7.get(ch)
            if glyph is None:
                cx += 6
                continue
            for row_i, row_bits in enumerate(glyph):
                for col in range(5):
                    if row_bits & (0x10 >> col):
                        px, py = cx + col, y0 + row_i
                        if 0 <= px < img_w and 0 <= py < img_h:
                            idx = (py * img_w + px) * 3
                            buf[idx] = color[0]
                            buf[idx + 1] = color[1]
                            buf[idx + 2] = color[2]
            cx += 6

    # ── Speech ──
    def _speak(self, text: str) -> None:
        """ The most stable and non-blocking TTS using subprocess """
        if not self.speech_enabled or not self._speech_cmd_tokens:
            return

        now = self.get_clock().now()
        if self.last_speech_time is not None:
            elapsed = (now - self.last_speech_time).nanoseconds / 1e9
            if elapsed < self.speech_cooldown_sec:
                return

        self.last_speech_time = now
        self.get_logger().info(f"[TTS] {text}")
        try:
            import subprocess
            # Use the configured command (e.g. espeak-ng) instead of hardcoding espeak
            cmd = self._speech_cmd_tokens + [text]
            subprocess.Popen(
                cmd,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL
            )
        except Exception as e:
            self.get_logger().error(f"TTS Error: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = MissionSupervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
