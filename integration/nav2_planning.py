"""Nav2 implementation behind the existing frontier/camera patrol policy.

Go2GlobalPlanner continues to select targets. This mixin replaces only its
cost layers, _plan_to and _publish_path; no local A*, inflation or smoothing is
executed by the integration stack. Reachability requests and FollowPath use different servers,
so repeated exploration planning never preempts a NavigateToPose BT request.
The bridge's epoch barrier prevents both navigation modes running together.
"""
from copy import deepcopy
import json
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, SmoothPath
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from std_msgs.msg import Bool, String

from integration_common import exploration_bounds, latched_qos
from nav2_geometry import grid_centers, info_origin, keepout_mask, sample_costmap
from nav2_runtime import ActionPool, Gate, worker_status


class NavigationPending(RuntimeError):
    """Infrastructure is unavailable/canceled; do not blacklist a frontier."""


class Nav2Planning:
    def setup_nav2(self):
        self._nav_pool = ActionPool()
        self._nav_gate = None
        self._nav_tick_running = False
        self._nav_tick_epoch = None
        self._nav_costmap = None
        self._nav_inputs = (False, -float("inf"))
        self._nav_bounds_ready = False
        self._nav_paused_at = None
        self._nav_bounds_margin = float(self.declare_parameter("bounds_margin", 0.45).value)
        self._nav_costmap_time = -float("inf")
        self._last_nav_path = None
        self._nav_published_stamp = 0
        self._nav_state_pub = self.create_publisher(String, "/robot1/explore_state", latched_qos())
        self._reset_policy = False
        self._nav_timeout = float(self.declare_parameter("nav2_request_timeout", 3.0).value)
        self._nav_costmap_timeout = float(self.declare_parameter("nav2_costmap_timeout", 3.0).value)
        self._nav_group = ReentrantCallbackGroup()
        self._nav_compute = ActionClient(self, ComputePathToPose, "/robot1/compute_path_to_pose", callback_group=self._nav_group)
        self._nav_smooth = ActionClient(self, SmoothPath, "/robot1/smooth_path", callback_group=self._nav_group)
        self.create_subscription(OccupancyGrid, "/robot1/global_costmap/costmap", self._receive_costmap, latched_qos(), callback_group=self._nav_group)
        self.create_subscription(Bool, "/robot1/nav2_inputs_ready",
                                 lambda m: setattr(self, "_nav_inputs", (m.data, time.monotonic())), 5,
                                 callback_group=self._nav_group)
        self._nav_status = self.create_publisher(String, "/robot1/explore_planner_status", 5)
        self.create_timer(0.1, self._report_nav_status, callback_group=self._nav_group)

    def _receive_costmap(self, msg):
        if msg.header.frame_id == "map" and msg.info.width*msg.info.height == len(msg.data):
            try:
                expected = keepout_mask(msg.info.width, msg.info.height, msg.info.resolution,
                                        info_origin(msg.info), exploration_bounds(), self._nav_bounds_margin)
                costs = np.asarray(msg.data, np.int16).reshape(expected.shape)
                self._nav_bounds_ready = bool(np.all(costs[expected == 100] >= 99))
            except ValueError:
                self._nav_bounds_ready = False
            self._nav_costmap = msg
            self._nav_costmap_time = self._now_sec()

    def _receive_gate(self, msg):
        try:
            gate = Gate.decode(msg.data)
        except (ValueError, TypeError):
            self.get_logger().error("Invalid exploration gate")
            return
        old = self._nav_gate
        if old and old.session == gate.session and gate.epoch <= old.epoch:
            return
        self.enabled = False
        self._nav_pool.cancel_all()
        self._nav_gate = gate
        self._reset_policy = True
        self.enabled = gate.enabled
        self._report_nav_status()

    def _report_nav_status(self):
        self._nav_pool.check_timeouts()
        self._nav_pool.take_events()  # planning uses the ticket directly
        self._nav_status.publish(String(data=worker_status(
            self._nav_gate, idle=self._nav_pool.idle and not self._nav_tick_running,
            healthy=not bool(self._nav_pool.fault) and (not self.enabled or self._nav_inputs_ok()))))

    def _nav_inputs_ok(self):
        return self._nav_inputs[0] and time.monotonic()-self._nav_inputs[1] < 1.0

    def nav2_ready(self):
        return (self.enabled and self._nav_gate is not None and not self._nav_pool.fault
                and self._nav_pool.idle and self._nav_costmap is not None
                and self._nav_bounds_ready and self._nav_inputs_ok()
                and 0 <= self._now_sec()-self._nav_costmap_time < self._nav_costmap_timeout
                and self._nav_compute.server_is_ready() and self._nav_smooth.server_is_ready())

    def _same_tick(self):
        return (self.enabled and self._nav_gate is not None
                and self._nav_tick_epoch == self._nav_gate.key and not self._nav_pool.fault
                and self._nav_inputs_ok())

    def _request(self, client, goal):
        if not self._same_tick() or not client.server_is_ready():
            raise NavigationPending("Nav2 not ready or exploration paused")
        ticket = self._nav_pool.send(client, goal, self._nav_tick_epoch)
        deadline = time.monotonic()+self._nav_timeout
        while not ticket.done:
            if not rclpy.ok() or not self._same_tick() or time.monotonic() >= deadline:
                self._nav_pool.cancel(ticket)
                raise NavigationPending("Nav2 request canceled/timed out")
            # Executor's other thread services the action; never nested-spin this node.
            time.sleep(0.01)
        if not self._same_tick():
            raise NavigationPending("late result from previous exploration epoch")
        if not ticket.accepted:
            raise NavigationPending(ticket.error or "Nav2 rejected request")
        return ticket

    def _plan_to(self, blocked, soft_cost, ox, oy, res, rx, ry, tx, ty):
        """Compatibility seam for the unchanged target-selection policy.

        blocked/soft_cost describe candidate selection only. Nav2 owns the
        actual navigation grid, start pose, collision costs and path search.
        """
        goal = ComputePathToPose.Goal()
        goal.goal = PoseStamped()
        goal.goal.header.frame_id = "map"
        goal.goal.header.stamp = self.get_clock().now().to_msg()
        goal.goal.pose.position.x, goal.goal.pose.position.y = float(tx), float(ty)
        goal.goal.pose.orientation.w = 1.0
        goal.planner_id, goal.use_start = "GridBased", False
        response = self._request(self._nav_compute, goal)
        if response.status != 4 or response.result.error_code != 0:
            # No-path/occupied-goal is policy information; TF/start/server issues aren't.
            if response.result.error_code in (204, 206, 208):
                return None
            raise NavigationPending(f"Planner infrastructure error {response.result.error_code}")
        path = response.result.path
        if path.header.frame_id != "map" or len(path.poses) < 2:
            return None
        smooth = SmoothPath.Goal()
        smooth.path, smooth.smoother_id = path, "simple_smoother"
        smooth.max_smoothing_duration = Duration(seconds=0.1).to_msg()
        smooth.check_for_collisions = True
        response = self._request(self._nav_smooth, smooth)
        # A failed smoother may fall back ONLY to the Nav2-computed path.
        # Never fall back to the old unverified averaging algorithm.
        if response.status == 4 and response.result.error_code == 0 and response.result.was_completed:
            candidate = response.result.path
            if candidate.header.frame_id == "map" and len(candidate.poses) >= 2:
                path = candidate
        self._last_nav_path = deepcopy(path)
        return [(float(p.pose.position.x), float(p.pose.position.y)) for p in path.poses]

    def _publish_path(self):
        if not self._same_tick():
            return
        if not self._path_world:
            msg = Path()
            msg.header.frame_id = "map"
        elif self._last_nav_path is not None:
            msg = deepcopy(self._last_nav_path)
        else:
            return
        msg.header.stamp = self.get_clock().now().to_msg()
        for pose in msg.poses:
            pose.header = deepcopy(msg.header)
        self._nav_published_stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        self._path_pub.publish(msg)

    def _publish_state(self, state):
        if not self._same_tick():
            return
        super()._publish_state(state)
        self._nav_state_pub.publish(String(data=json.dumps({
            "session": self._nav_gate.session, "epoch": self._nav_gate.epoch,
            "state": state, "path_stamp": self._nav_published_stamp,
        })))

    def _build_cropped_cost_layers(self, m, rx, ry, now_sim):
        """Use Nav2's inflated grid, aligned to the mapper's cells for frontier policy."""
        cm = self._nav_costmap
        if cm is None or not 0 <= now_sim-self._nav_costmap_time < self._nav_costmap_timeout:
            raise NavigationPending("global costmap is absent or stale")
        i = m.info
        origin = info_origin(i)
        # Existing camera/patrol policy assumes an axis-aligned mapper grid.
        if abs(origin[2]) > 1e-6:
            raise NavigationPending("version1 exploration policy requires zero map origin yaw")
        grid = np.asarray(m.data, np.int8).reshape(i.height, i.width)
        known = grid != -1
        if not np.any(known):
            return None
        ys, xs = np.nonzero(known)
        pad = int(1.2/i.resolution)
        rcx, rcy = int((rx-origin[0])/i.resolution), int((ry-origin[1])/i.resolution)
        x0 = max(0, min(int(xs.min()), rcx)-pad)
        x1 = min(i.width, max(int(xs.max()), rcx)+pad+1)
        y0 = max(0, min(int(ys.min()), rcy)-pad)
        y1 = min(i.height, max(int(ys.max()), rcy)+pad+1)
        if x0 >= x1 or y0 >= y1:
            return None
        grid = grid[y0:y1, x0:x1]
        ox, oy = origin[0]+x0*i.resolution, origin[1]+y0*i.resolution
        x, y = grid_centers(grid.shape[1], grid.shape[0], i.resolution, (ox, oy, 0))
        costs = sample_costmap(np.asarray(cm.data, np.int16).reshape(cm.info.height, cm.info.width),
                               cm.info.resolution, info_origin(cm.info), x, y)
        blocked = (costs < 0) | (costs >= 99) | (grid >= 90)
        soft = np.maximum(costs, 0).astype(np.float32)/100.0
        # Geometric wall-proximity is a frontier preference, NOT a second costmap.
        hard = (grid >= 90).astype(np.uint8)
        wall_near = (cv2.distanceTransform(1-hard, cv2.DIST_L2, 5)*i.resolution <= 1.85) & ~blocked
        self._costmap_pub.publish(cm)
        return grid, blocked, soft, wall_near, ox, oy, i.resolution
