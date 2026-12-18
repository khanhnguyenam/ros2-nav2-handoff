#!/usr/bin/env python3

import heapq
import math
import sys
import threading

import rclpy
import yaml
from geometry_msgs.msg import Pose, PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateThroughPoses
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformException, TransformListener


class RowWaypointMission(Node):
    def __init__(self):
        super().__init__('row_waypoint_mission')
        self.declare_parameter('waypoint_file', '')
        waypoint_file = self.get_parameter('waypoint_file').value
        if not waypoint_file:
            raise RuntimeError('The waypoint_file parameter is required')

        with open(waypoint_file, 'r', encoding='utf-8') as stream:
            data = yaml.safe_load(stream)

        self.frame_id = data.get('frame_id', 'map')
        self.points = {int(p['id']): p for p in data['waypoints']}
        self.graph = {point_id: [] for point_id in self.points}
        for first, second in data['connections']:
            distance = self._distance(self.points[first], self.points[second])
            self.graph[first].append((second, distance))
            self.graph[second].append((first, distance))

        self.current_pose = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pending_target = None
        self.goal_active = False
        self.lock = threading.Lock()
        self.navigator = ActionClient(
            self, NavigateThroughPoses, 'navigate_through_poses'
        )
        marker_qos = QoSProfile(depth=1)
        marker_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        marker_qos.reliability = ReliabilityPolicy.RELIABLE
        self.marker_publisher = self.create_publisher(
            MarkerArray, '/waypoints', marker_qos
        )
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._pose_callback, 10
        )
        self.create_timer(0.2, self._dispatch_pending_target)
        self.create_timer(1.0, self._publish_markers)

        self.get_logger().info(
            'Loaded 42 GH02 waypoints. Enter a destination ID from 1 to 42.'
        )
        threading.Thread(target=self._keyboard_loop, daemon=True).start()

    def _publish_markers(self):
        markers = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for point_id, point in sorted(self.points.items()):
            dot = Marker()
            dot.header.frame_id = self.frame_id
            dot.header.stamp = stamp
            dot.ns = 'row_waypoint_dots'
            dot.id = point_id
            dot.type = Marker.SPHERE
            dot.action = Marker.ADD
            dot.pose.position.x = float(point['x'])
            dot.pose.position.y = float(point['y'])
            dot.pose.position.z = 0.10
            dot.pose.orientation.w = 1.0
            dot.scale.x = 0.24
            dot.scale.y = 0.24
            dot.scale.z = 0.24
            dot.color.r = 0.05
            dot.color.g = 0.25
            dot.color.b = 1.0
            dot.color.a = 1.0
            markers.markers.append(dot)

            label = Marker()
            label.header.frame_id = self.frame_id
            label.header.stamp = stamp
            label.ns = 'row_waypoint_labels'
            label.id = point_id
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = float(point['x'])
            label.pose.position.y = float(point['y'])
            label.pose.position.z = 0.48
            label.pose.orientation.w = 1.0
            label.scale.z = 0.32
            label.color.r = 0.10
            label.color.g = 0.45
            label.color.b = 1.0
            label.color.a = 1.0
            label.text = str(point_id)
            markers.markers.append(label)

        self.marker_publisher.publish(markers)

    @staticmethod
    def _distance(first, second):
        return math.hypot(first['x'] - second['x'], first['y'] - second['y'])

    def _pose_callback(self, message):
        self.current_pose = message.pose.pose

    def _keyboard_loop(self):
        try:
            terminal = open('/dev/tty', 'r', encoding='utf-8')
        except OSError as error:
            self.get_logger().error(f'Cannot open keyboard terminal: {error}')
            return

        while rclpy.ok():
            sys.stdout.write('\nDestination waypoint [1-42], q to quit: ')
            sys.stdout.flush()
            raw_value = terminal.readline()
            if not raw_value:
                return
            if raw_value.strip().lower() in ('q', 'quit', 'exit'):
                rclpy.shutdown()
                return
            try:
                target = int(raw_value)
            except ValueError:
                self.get_logger().warning('Please enter an integer from 1 to 42.')
                continue
            if target not in self.points:
                self.get_logger().warning('Waypoint ID must be from 1 to 42.')
                continue
            with self.lock:
                self.pending_target = target

    def _nearest_waypoint(self):
        return min(
            self.points,
            key=lambda point_id: math.hypot(
                self.current_pose.position.x - self.points[point_id]['x'],
                self.current_pose.position.y - self.points[point_id]['y'],
            ),
        )

    def _refresh_pose_from_tf(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.frame_id, 'rear_axle', rclpy.time.Time()
            )
        except TransformException:
            return False
        self.current_pose = Pose()
        self.current_pose.position.x = transform.transform.translation.x
        self.current_pose.position.y = transform.transform.translation.y
        self.current_pose.orientation = transform.transform.rotation
        return True

    def _shortest_path(self, start, goal):
        distances = {start: 0.0}
        previous = {}
        queue = [(0.0, start)]
        while queue:
            distance, node = heapq.heappop(queue)
            if node == goal:
                break
            if distance != distances[node]:
                continue
            for neighbour, edge_cost in self.graph[node]:
                candidate = distance + edge_cost
                if candidate < distances.get(neighbour, math.inf):
                    distances[neighbour] = candidate
                    previous[neighbour] = node
                    heapq.heappush(queue, (candidate, neighbour))

        path = [goal]
        while path[-1] != start:
            path.append(previous[path[-1]])
        path.reverse()
        return path

    @staticmethod
    def _quaternion_from_yaw(yaw):
        return math.sin(yaw / 2.0), math.cos(yaw / 2.0)

    def _make_poses(self, path):
        poses = []
        for index, point_id in enumerate(path):
            point = self.points[point_id]
            if index + 1 < len(path):
                next_point = self.points[path[index + 1]]
                yaw = math.atan2(
                    next_point['y'] - point['y'],
                    next_point['x'] - point['x'],
                )
            elif index > 0:
                previous_point = self.points[path[index - 1]]
                yaw = math.atan2(
                    point['y'] - previous_point['y'],
                    point['x'] - previous_point['x'],
                )
            else:
                yaw = float(point['yaw'])
            pose = PoseStamped()
            pose.header.frame_id = self.frame_id
            # A zero stamp asks TF/Nav2 for the latest transform. Stamping the
            # whole mission here makes later poses expire from the TF buffer.
            pose.header.stamp.sec = 0
            pose.header.stamp.nanosec = 0
            pose.pose.position.x = float(point['x'])
            pose.pose.position.y = float(point['y'])
            pose.pose.orientation.z, pose.pose.orientation.w = (
                self._quaternion_from_yaw(yaw)
            )
            poses.append(pose)
        return poses

    def _dispatch_pending_target(self):
        with self.lock:
            target = self.pending_target
            if target is not None and not self.goal_active:
                self.pending_target = None
                self.goal_active = True
            else:
                return

        if self.current_pose is None and not self._refresh_pose_from_tf():
            self.get_logger().warning('Waiting for AMCL pose; set 2D Pose Estimate.')
            self._retry_target(target)
            return
        if not self.navigator.wait_for_server(timeout_sec=0.1):
            self.get_logger().warning('NavigateThroughPoses server is not active yet.')
            self._retry_target(target)
            return

        start = self._nearest_waypoint()
        path = self._shortest_path(start, target)
        self.get_logger().info(
            f'Nearest waypoint: {start}; shortest graph path: {path}'
        )
        if len(path) == 1:
            self.get_logger().info(
                f'Robot is already nearest to destination waypoint {target}.'
            )
            self.goal_active = False
            return

        # Compute headings with the complete graph path, then omit the nearest
        # start node. Nav2 should plan from the robot's real pose rather than
        # first forcing it back onto the centre of that waypoint.
        route_poses = self._make_poses(path)
        goal = NavigateThroughPoses.Goal()
        goal.poses = route_poses[1:]
        future = self.navigator.send_goal_async(goal)
        future.add_done_callback(self._goal_response_callback)

    def _retry_target(self, target):
        with self.lock:
            self.pending_target = target
            self.goal_active = False

    def _goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('NavigateThroughPoses goal was rejected.')
            self.goal_active = False
            return
        self.get_logger().info('Waypoint route accepted by Nav2.')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result_callback)

    def _result_callback(self, future):
        status = future.result().status
        self.get_logger().info(f'Waypoint route finished with status {status}.')
        self.goal_active = False


def main(args=None):
    rclpy.init(args=args)
    node = RowWaypointMission()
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
