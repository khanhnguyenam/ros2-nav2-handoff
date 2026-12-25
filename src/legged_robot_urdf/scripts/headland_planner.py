#!/usr/bin/env python3
"""Map-relative forward and three-point turns between nearly opposing travel directions."""
import ast
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionServer
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from scipy.ndimage import distance_transform_edt
from tf2_ros import Buffer, TransformListener, TransformException


def line(start, end, angle):
    n = int(np.ceil(np.linalg.norm(end - start) / 0.05))
    return np.column_stack((np.linspace(start, end, n, endpoint=False), np.full(n, angle)))


def transition(pose, shift, direction, radius, run=4.):
    """Quintic lateral shift with zero curvature at both ends."""
    length = max(run, math.sqrt(6 * abs(shift) * radius))
    t = np.linspace(0., 1., math.ceil(length / .04) + 1)
    angle = pose[2]
    u = np.array([np.cos(angle), np.sin(angle)])
    lateral = shift * t**3 * (10 - 15*t + 6*t**2)
    slope = shift * 30*t**2*(1-t)**2 / (length * direction)
    xy = pose[:2] + np.outer(direction*length*t, u) + np.outer(lateral, [-u[1], u[0]])
    return np.column_stack((xy, angle + np.arctan(slope)))


def wide_turn(start, goal, radius, clearance):
    """Join two equal bends with a straight crossing on a wide headland."""
    a, b = start[2], goal[2]
    u = np.array([math.cos(a), math.sin(a)])
    v = np.array([math.cos(b), math.sin(b)])
    delta = goal[:2] - start[:2]
    lateral = u[0]*delta[1] - u[1]*delta[0]
    if u @ v > -.94 or abs(lateral) < 2*radius + 1.0:
        return None
    side = np.sign(lateral)
    angle = side*((side*(b-a)) % (2*np.pi))/2
    across = np.array([math.cos(a+angle), math.sin(a+angle)])
    solve = np.linalg.inv(np.column_stack((across, v)))
    best, cost = None, np.inf
    for scale in (1.45, 1.55, 1.30, 1.12, 1.02):
        r = radius*scale
        n = math.ceil(r*abs(angle)/.04)
        yaw = np.linspace(a, a+angle, n+1)
        def arc(h):
            xy = side*r*np.c_[np.sin(h), -np.cos(h)]
            return xy - xy[0]
        first, second = arc(yaw), arc(yaw+angle)
        base = delta-first[-1]-second[-1]
        # Increasing lead increases total length. Discard blocked candidates
        # cheaply, then check every sample before accepting any path.
        for lead in np.arange(max(0., delta @ u - 2.), clearance.extent, .10):
            crossing, tail = solve @ (base-lead*u)
            if crossing < .1 or tail < 1.5:
                continue
            seconds = (lead+crossing+tail)/.60 + 2*r*abs(angle)/min(.60, math.sqrt(.075*r))
            if seconds >= cost:
                break
            origin = start[:2]+lead*u
            end1 = origin+first[-1]
            origin2 = end1+crossing*across
            bends = np.vstack((np.c_[origin+first, yaw], np.c_[origin2+second, yaw+angle]))
            if clearance(bends[::8]) < 0.:
                continue
            middle = line(end1, origin2, a+angle)
            curve = np.vstack((bends[:n], middle, bends[n+1:]))
            gap = clearance(curve)
            if gap < 0.:
                continue
            path = np.vstack((line(start[:2], origin, a), curve[:-1],
                              line(curve[-1, :2], goal[:2], b), goal))
            if clearance(path) < 0.:
                continue
            # Reserve steering authority to correct entry errors on tight bends.
            score = seconds + 15.*max(.12-gap, 0.) + 12.*max(1.45-scale, 0.)
            if score < cost:
                cost, best = score, path
    return best


def turn(start, goal, radius, clearance):
    path = wide_turn(start, goal, radius, clearance)
    if path is not None:
        return path
    path = fit_turn(start, goal, radius, clearance)
    if path is not None or math.cos(start[2]-goal[2]) > -.94:
        return path
    # Finish aligned with the destination ray. Prefer a substantial reverse
    # stroke, then try a shorter one if the headland is constrained.
    for distance in (1.0, .85, 1.2, .75):
        fraction = distance / (radius * abs(math.remainder(goal[2]-start[2], 2*math.pi)))
        path = fit_turn(start, goal, radius, clearance, fraction)
        if path is not None:
            return path
    # A displaced start or goal can point straight into a bed. Try gently
    # offsetting the two tangents, preserving the requested endpoint poses.
    for shift in (.2, -.2):
        entry = transition(start, shift, 1, radius)
        exit_path = transition(goal, shift, -1, radius)
        if min(clearance(entry), clearance(exit_path)) < 0:
            continue
        middle = fit_turn(entry[-1], exit_path[-1], radius, clearance)
        if middle is not None:
            return np.vstack((entry[:-1], middle, exit_path[-2::-1]))
    return None


def fit_turn(start, goal, radius, clearance, reverse=0.):
    """Fit a ramp–arc–ramp between two rays, scaling it to the measured separation."""
    a, b = start[2], goal[2]
    u = np.array([np.cos(a), np.sin(a)])
    v = np.array([np.cos(b), np.sin(b)])
    delta = goal[:2] - start[:2]
    side = np.sign(u[0]*delta[1] - u[1]*delta[0])
    if not side or u @ v > -0.94:
        return None
    angle = side * ((side * (b - a)) % (2 * np.pi))
    if reverse:
        # Integrate the signed tangent exactly. Include each cusp just once.
        first = (1-reverse)/2
        knots = (0., first, 1-first, 1.)
        t = np.concatenate([np.linspace(lo, hi, math.ceil(320*(hi-lo)), endpoint=False)
                            for lo, hi in zip(knots, knots[1:])] + [np.array([1.])])
        yaw = a + angle*t
        tangent = np.c_[np.sin(yaw), -np.cos(yaw)]
        sign = np.where((t[:-1] >= first) & (t[:-1] < 1-first), -1., 1.)
        # Solve only for the forward radius. Fix the reverse arc at the
        # steering limit, independently of the spacing between rows.
        unit = np.diff(tangent, axis=0)/angle
        steps = unit * (sign[:, None] > 0)
        back = -unit * (sign[:, None] < 0) * abs(angle) * radius
        offset = np.vstack(([0., 0.], np.cumsum(back, axis=0)))
        ramp = 0.
    else:
        offset = np.zeros((321, 2))
        ramp = 0.08
        t = np.linspace(0, 1, 321)
        profile = (t - ramp/2 + np.maximum(ramp-t, 0)**2/(2*ramp)
                   - np.maximum(t-1+ramp, 0)**2/(2*ramp)) / (1-ramp)
        yaw = a + angle * profile
        mid = (yaw[1:] + yaw[:-1]) / 2
        steps = np.c_[np.cos(mid), np.sin(mid)]/len(mid)
    curve = np.vstack(([0., 0.], np.cumsum(steps, axis=0)))
    # For each entry distance solve for curve length and final straight length.
    fit = np.linalg.inv(np.column_stack((curve[-1], v)))
    best, score, first_clear = None, -np.inf, None
    for lead in np.arange(max(0., delta @ u - 2.), clearance.extent, 0.10):
        origin = start[:2] + lead*u
        length, tail = fit @ (delta - lead*u - offset[-1])
        if tail < 0 or length*(1-ramp) < radius*abs(angle) or length > 16:
            continue
        if reverse and (tail < 1.5 or not .74 <= abs(angle)*radius*reverse <= 1.45):
            continue
        arc = np.column_stack((origin + length*curve + offset, yaw))
        # Reject blocked turns before checking both approach corridors.
        gap = clearance(arc)
        if gap < 0.05:
            continue
        entry = line(start[:2], origin, a)
        exit_path = line(arc[-1, :2], goal[:2], b)
        path = np.vstack((entry, arc[:-1], exit_path, goal))
        margin = clearance(path)
        value = min(gap, .45) + min(margin, .3) - .012*(lead + length + tail)
        # Reserve another metre past the earliest feasible bend when possible.
        if margin >= 0 and first_clear is None:
            first_clear = lead
        if margin >= 0:
            value += .15 * min(lead - first_clear, 1.)
        if margin >= 0 and value > score:
            best, score = path, value
        if margin < 0 and len(entry) and clearance(entry) < 0:
            break
    return best


class Clearance:
    """Cover the padded rectangle by overlapping disks, including between samples."""
    def __init__(self, grid, resolution, origin, footprint, padding):
        self.origin = np.asarray(origin)
        self.res = resolution
        self.extent = np.linalg.norm(grid.shape)*resolution
        self.field = distance_transform_edt(np.pad((grid >= 0) & (grid < 100), 1))[1:-1, 1:-1]*resolution
        low, high = footprint.min(0)-padding, footprint.max(0)+padding
        step = (high-low)/[8, 6]
        self.x, self.y = np.mgrid[0:8, 0:6].reshape(2, -1)
        self.x = low[0]+(self.x+.5)*step[0]
        self.y = low[1]+(self.y+.5)*step[1]
        # Cell quantization at both ends and motion to the nearest sampled pose.
        self.bound = np.linalg.norm(step)/2 + math.sqrt(2)*resolution + .06

    def __call__(self, path):
        x, y, yaw = path.T[:, :, None]
        c, s = np.cos(yaw), np.sin(yaw)
        i = np.floor((x + c*self.x - s*self.y - self.origin[0])/self.res).astype(int)
        j = np.floor((y + s*self.x + c*self.y - self.origin[1])/self.res).astype(int)
        if i.min() < 0 or j.min() < 0 or i.max() >= self.field.shape[1] or j.max() >= self.field.shape[0]:
            return -1.
        return self.field[j, i].min()-self.bound


def vector(point, q):
    return np.array([point.x, point.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))])


def remaining_index(path, pose, cursor):
    # Distinguish overlapping forward/reverse arcs by heading and progress.
    delta = path[cursor:] - pose
    yaw = np.arctan2(np.sin(delta[:, 2]), np.cos(delta[:, 2]))
    dist = np.linalg.norm(delta[:, :2], axis=1)
    i = np.argmin(dist**2 + yaw**2)
    if dist[i] > .25 or abs(yaw[i]) > .20:
        return None
    return cursor + int(i)


class Headland(Node):
    def __init__(self):
        super().__init__('headland_planner')
        self.footprint = np.array(ast.literal_eval(self.declare_parameter('footprint', '[]').value))
        if self.footprint.ndim != 2 or self.footprint.shape[1] != 2:
            raise ValueError('Set the padded body model via navigation.launch.py')
        self.padding = self.declare_parameter('padding', 0.).value
        self.radius = self.declare_parameter('radius', 1.).value
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.grid = None
        self.active = None
        self.field = None
        self.preview = self.create_publisher(Path, "plan", 1)
        self.create_subscription(OccupancyGrid, 'global_costmap/costmap', self.update, 1)
        self.server = ActionServer(self, ComputePathToPose, 'headland_path', self.plan)

    def update(self, msg):
        self.grid = msg
        self.field = None
        self.received = self.get_clock().now()

    def clearance(self):
        if self.field is None:
            info = self.grid.info
            origin = info.origin.position
            self.field = Clearance(
                np.frombuffer(self.grid.data, dtype=np.int8).reshape(info.height, info.width),
                info.resolution, (origin.x, origin.y), self.footprint, self.padding)
        return self.field

    def plan(self, handle):
        result = ComputePathToPose.Result()
        req, grid = handle.request, self.grid
        goal = vector(req.goal.pose.position, req.goal.pose.orientation)
        try:
            if not grid or grid.header.frame_id != req.goal.header.frame_id:
                raise ValueError
            if (self.get_clock().now() - self.received).nanoseconds > 2_500_000_000:
                raise ValueError
            if req.use_start:
                if req.start.header.frame_id != grid.header.frame_id:
                    raise ValueError
                start = vector(req.start.pose.position, req.start.pose.orientation)
            else:
                tf = self.tf.lookup_transform(grid.header.frame_id, 'rear_axle', rclpy.time.Time()).transform
                start = vector(tf.translation, tf.rotation)
            info = grid.info
            now = self.get_clock().now()
            active, self.active = self.active, None
            if abs(info.origin.orientation.z) > 1e-6:
                raise ValueError
            if active and not req.use_start:
                previous, path, cursor, message, stamp = active
                if (np.allclose(previous, goal, atol=1e-5, rtol=0.) and
                        message.header.frame_id == grid.header.frame_id and
                        0 <= (now - stamp).nanoseconds < 950_000_000):
                    index = remaining_index(path, start, cursor)
                    if index is not None and self.clearance()(path[index:]) >= 0:
                        # Identical action result keeps FollowPath on its current
                        # segment. Only the RViz preview is trimmed and restamped.
                        self.active = previous, path, index, message, now
                        result.path = message
                        preview = Path()
                        preview.header.frame_id = grid.header.frame_id
                        preview.header.stamp = now.to_msg()
                        preview.poses = message.poses[index:]
                        self.preview.publish(preview)
                        handle.succeed()
                        return result
            if math.cos(goal[2]-start[2]) > -.94:
                raise ValueError
            field = self.clearance()
            path = turn(start, goal, self.radius, field)
            if path is None:
                raise ValueError
        except (TransformException, ValueError, np.linalg.LinAlgError):
            handle.abort()
            return result
        result.path.header.frame_id = grid.header.frame_id
        result.path.header.stamp = self.get_clock().now().to_msg()
        for x, y, yaw in path:
            pose = PoseStamped()
            pose.header = result.path.header
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            result.path.poses.append(pose)
        self.get_logger().info(f'Headland turn, conservative clearance {field(path):.3f} m')
        if not req.use_start:
            self.active = goal, path, 0, result.path, self.get_clock().now()
        self.preview.publish(result.path)
        handle.succeed()
        return result


if __name__ == '__main__':
    rclpy.init()
    node = Headland()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
