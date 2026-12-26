#!/usr/bin/env python3
"""Autonomous exploration, started and stopped on request.

A frontier is a free map cell next to an unknown cell, the edge of what the robot has
seen. Exploring until no reachable frontier is left maps the whole reachable area.

The node is idle until started:
    ros2 service call /explore/start    std_srvs/srv/Trigger
    ros2 service call /explore/stop     std_srvs/srv/Trigger
    ros2 service call /explore/save_map std_srvs/srv/Trigger   (save the map now)

Two strategies, chosen with the 'strategy' parameter:

nbv (next-best-view, the default)
  Once per cycle it
    1. finds frontiers in /map and drops clusters shorter than min_frontier_size,
    2. picks candidate viewpoints: free spots with room for the robot, on a grid,
       within viewpoint_max_distance of a frontier (the robot only has to *see* the
       unknown area, not drive onto its edge),
    3. estimates each viewpoint's information gain by casting LiDAR-like rays over the
       map and counting the unknown cells they would reveal (rays stop at walls),
    4. computes the real driving distance to every viewpoint with one Dijkstra
       wavefront from the robot over the map (walls in the way make a spot far away),
    5. scores them:
         utility = gain * exp(-distance_decay * path_length)
                        * heading factor  (prefer spots ahead of the robot)
                        * region factor   (prefer spots in the robot's current room),
    6. sends the best one to Nav2, and while driving re-scores every cycle:
       if the goal's area has already been seen, or another viewpoint beats it by
       switch_ratio, it sends the new goal straight away (Nav2 replaces the old one,
       so the robot keeps moving instead of stopping between goals).
  Rooms are found by morphological segmentation: shrinking the free space by half a door
  width cuts it apart at doorways, and each remaining piece is one region. Preferring the
  current region makes the robot finish a room before leaving it, like a robot vacuum.

nearest (the original strategy, kept for comparison)
  Scores frontier clusters by cost = distance_weight * straight-line distance
  - size_weight * size and drives onto the cheapest one.

Both strategies blacklist goals Nav2 can't reach or that make no progress. When nothing
is left to explore the node logs a summary (time, distance driven, mapped area), saves
the map if save_map_path is set, and optionally drives back to where it started.

Map saving (to save_map_path) happens
  1. when exploration completes,
  2. when /explore/stop is called,
  3. every autosave_period seconds while exploring, so the pose graph (which the next
     session continues from) is never far behind,
  4. on Ctrl+C / shutdown while exploration is still running, so progress is not lost,
  5. whenever /explore/save_map is called.
It writes two sets of files next to each other:
  <path>.pgm + <path>.yaml          occupancy grid for Nav2's map_server (+ AMCL), written
                                    by this node from the latest /map
  <path>.posegraph + <path>.data    slam_toolbox's pose graph (for slam_toolbox's
                                    localization mode), via slam_toolbox/serialize_map.
                                    Skipped on shutdown: slam_toolbox is stopping too.

Topics
  sub  /map                    nav_msgs/OccupancyGrid
  pub  /explore/frontiers      visualization_msgs/MarkerArray
                               (frontiers, viewpoints coloured by utility, goal, blacklist)
  pub  /explore/status         std_msgs/String (idle, exploring, returning, complete, stopped)
Services
  /explore/start, /explore/stop, /explore/save_map   std_srvs/Trigger
Action client
  /navigate_to_pose            nav2_msgs/NavigateToPose
"""
import math
from types import SimpleNamespace

import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

import os

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
import tf2_ros

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from slam_toolbox.srv import SerializePoseGraph
from std_msgs.msg import ColorRGBA, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

IDLE, EXPLORING, RETURNING = 'idle', 'exploring', 'returning'
NEAREST, NBV = 'nearest', 'nbv'

# Why the current goal was cancelled, so the result callback knows whether to blacklist it.
CANCEL_EXPLORED, CANCEL_FAILED, CANCEL_STOP = 'explored', 'failed', 'stop'

OCCUPIED_THRESHOLD = 50     # occupancy >= this is an obstacle (slam_toolbox uses 0/100/-1)
NEAR_ROBOT_RADIUS = 0.6     # m, cells this close to the robot count as drivable even if unknown
                            # (the LiDAR can't see the floor right around the robot's body)
GAIN_CHUNK = 50             # viewpoints ray-cast per batch, to bound memory use


# map_server conventions (trinary mode): cells at or above occupied_thresh are walls,
# at or below free_thresh are free, anything else (and -1) is unknown.
OCCUPIED_THRESH = 0.65
FREE_THRESH = 0.25


def write_map_files(grid_msg, path):
    """Write an OccupancyGrid as <path>.pgm + <path>.yaml in the format of Nav2's map_saver.

    Done here instead of through slam_toolbox so it also works on shutdown, when
    slam_toolbox is stopping as well. Each file is written to a temporary name first and
    then renamed, so an interrupted save never leaves a broken map behind.
    """
    info = grid_msg.info
    data = np.asarray(grid_msg.data, dtype=np.int16).reshape(info.height, info.width)
    image = np.full(data.shape, 205, dtype=np.uint8)                 # unknown: grey
    image[(data >= 0) & (data <= FREE_THRESH * 100)] = 254           # free: white
    image[data >= OCCUPIED_THRESH * 100] = 0                         # occupied: black
    image = np.flipud(image)                    # the image's first row is the map's top (max y)

    header = f'P5\n# CREATOR: frontier_explorer.py {info.resolution:.3f} m/pix\n' \
             f'{info.width} {info.height}\n255\n'
    write_atomically(path + '.pgm', header.encode('ascii') + image.tobytes())

    q = info.origin.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    yaml_text = (f'image: {os.path.basename(path)}.pgm\n'
                 f'mode: trinary\n'
                 f'resolution: {info.resolution}\n'
                 f'origin: [{info.origin.position.x}, {info.origin.position.y}, {yaw}]\n'
                 f'negate: 0\n'
                 f'occupied_thresh: {OCCUPIED_THRESH}\n'
                 f'free_thresh: {FREE_THRESH}\n')
    write_atomically(path + '.yaml', yaml_text.encode('ascii'))


def write_atomically(filename, content):
    temporary = filename + '.tmp'
    with open(temporary, 'wb') as file:
        file.write(content)
    os.replace(temporary, filename)


class GridMap:
    """The /map occupancy grid as numpy masks, with world <-> cell conversion.

    slam_toolbox publishes an unrotated map, so the origin's yaw is ignored.
    """

    def __init__(self, msg):
        info = msg.info
        self.res = info.resolution
        self.width, self.height = info.width, info.height
        self.ox, self.oy = info.origin.position.x, info.origin.position.y
        self.data = np.asarray(msg.data, dtype=np.int16).reshape(self.height, self.width)
        self.unknown = self.data < 0
        self.occupied = self.data >= OCCUPIED_THRESHOLD
        self.free = ~self.unknown & ~self.occupied

    def to_cell(self, x, y):
        return (math.floor((y - self.oy) / self.res), math.floor((x - self.ox) / self.res))

    def to_world(self, rows, cols):
        return self.ox + (cols + 0.5) * self.res, self.oy + (rows + 0.5) * self.res

    def inside(self, row, col):
        return 0 <= row < self.height and 0 <= col < self.width


class Frontier:
    def __init__(self, x, y, size_m, rows, cols, cells_xy):
        self.x, self.y = x, y        # goal point (the frontier cell nearest the cluster centre)
        self.size_m = size_m          # length of the frontier in metres
        self.rows, self.cols = rows, cols  # map cells of the cluster
        self.cells_xy = cells_xy      # all cell centres, for visualization
        self.cost = 0.0               # nearest strategy only


class FrontierExplorer(Node):
    def __init__(self):
        super().__init__('frontier_explorer')

        p = self.declare_parameter
        self.global_frame = p('global_frame', 'map').value
        self.base_frame = p('robot_base_frame', 'base_link').value
        self.planner_period = 1.0 / p('planner_frequency', 1.0).value
        self.strategy = p('strategy', NBV).value
        if self.strategy not in (NEAREST, NBV):
            self.get_logger().warn(f"Unknown strategy '{self.strategy}', using '{NBV}'")
            self.strategy = NBV

        # Shared
        self.min_frontier_size = p('min_frontier_size', 0.3).value        # m
        self.min_goal_distance = p('min_goal_distance', 0.6).value        # m
        self.blacklist_radius = p('blacklist_radius', 0.5).value          # m
        self.max_exploration_radius = p('max_exploration_radius', 0.0).value  # m, 0 = unlimited
        self.progress_timeout = p('progress_timeout', 30.0).value         # s (sim time)
        self.progress_distance = p('progress_distance', 0.1).value        # m
        self.goal_timeout = p('goal_timeout', 120.0).value                # s (sim time)
        self.return_to_start = p('return_to_start', True).value
        self.return_skip_distance = p('return_skip_distance', 0.3).value  # m
        self.save_map_path = p('save_map_path', '').value                 # '' = don't save
        self.autosave_period = p('autosave_period', 60.0).value           # s, 0 = off
        self.last_save_time = None

        # nearest strategy
        self.distance_weight = p('distance_weight', 1.0).value
        self.size_weight = p('size_weight', 0.5).value
        self.explored_radius = p('explored_radius', 0.4).value            # m

        # nbv strategy
        self.robot_radius = p('robot_radius', 0.25).value                 # m
        self.viewpoint_clearance = p('viewpoint_clearance', 0.35).value   # m
        self.viewpoint_spacing = p('viewpoint_spacing', 0.3).value        # m
        self.viewpoint_max_distance = p('viewpoint_max_distance', 2.0).value  # m
        self.max_viewpoints = p('max_viewpoints', 200).value
        self.gain_range = p('gain_range', 4.0).value                      # m
        self.gain_rays = p('gain_rays', 72).value
        self.min_gain = p('min_gain', 0.5).value                          # m^2
        self.distance_decay = p('distance_decay', 0.3).value              # 1/m
        self.heading_weight = p('heading_weight', 0.3).value
        self.region_bonus = p('region_bonus', 2.0).value
        self.region_door_width = p('region_door_width', 1.0).value        # m
        self.min_region_area = p('min_region_area', 1.0).value            # m^2
        self.switch_ratio = p('switch_ratio', 1.3).value
        self.reached_settle_time = p('reached_settle_time', 6.0).value    # s (sim time)

        self.state = IDLE
        self.map = None
        self.start_xy = None
        self.blacklist = []
        self.reached = []             # nbv: [((x, y), time)] viewpoints reached, awaiting a map update
        self.goal = None              # (x, y) of the goal in flight
        self.goal_handle = None
        self.replaced_handles = []    # goals replaced by a newer one; their results are ignored
        self.goal_pending = False     # sent, not yet accepted or rejected
        self.goal_sent_time = None
        self.best_goal_distance = math.inf
        self.last_progress_time = None
        self.cancel_reason = None

        # Run statistics, logged when exploration completes
        self.start_time = None
        self.distance_driven = 0.0
        self.last_xy = None
        self.goals_sent = 0

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, map_qos)

        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, 'explore/status', status_qos)
        self.marker_pub = self.create_publisher(MarkerArray, 'explore/frontiers', 1)

        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        # /explore/save_map waits (await) for slam_toolbox's reply. A waiting callback keeps
        # its callback group locked, so the service and the reply each get their own group;
        # in the default group they would block each other and the planning timer (deadlock).
        self.serialize_client = self.create_client(
            SerializePoseGraph, 'slam_toolbox/serialize_map',
            callback_group=MutuallyExclusiveCallbackGroup())

        self.create_service(Trigger, 'explore/start', self.on_start)
        self.create_service(Trigger, 'explore/stop', self.on_stop)
        self.create_service(Trigger, 'explore/save_map', self.on_save_map,
                            callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(self.planner_period, self.tick)

        self.set_state(IDLE)
        self.get_logger().info(f"Explorer ready (idle, strategy '{self.strategy}'). "
                               'Call /explore/start to begin.')

    # ------------------------------------------------------------------ services

    def on_start(self, _request, response):
        if self.state != IDLE:
            response.success, response.message = False, f'already {self.state}'
            return response
        if self.map is None:
            response.success, response.message = False, 'no /map yet (is SLAM running?)'
            return response
        robot = self.robot_xy()
        if robot is None:
            response.success = False
            response.message = f'no {self.global_frame} -> {self.base_frame} transform yet'
            return response
        if not self.nav_client.server_is_ready():
            response.success, response.message = False, 'Nav2 navigate_to_pose is not available'
            return response

        self.start_xy = robot
        self.blacklist = []
        self.reached = []
        self.replaced_handles = []
        self.start_time = self.now_s()
        self.distance_driven = 0.0
        self.last_xy = robot
        self.goals_sent = 0
        self.last_save_time = self.start_time
        self.set_state(EXPLORING)
        response.success, response.message = True, f'exploration started ({self.strategy})'
        self.get_logger().info(f'Exploration started at ({robot[0]:.2f}, {robot[1]:.2f}), '
                               f"strategy '{self.strategy}'")
        return response

    def on_stop(self, _request, response):
        if self.state == IDLE:
            response.success, response.message = False, 'not running'
            return response
        self.cancel_goal(CANCEL_STOP)
        self.set_state(IDLE, 'stopped')
        self.get_logger().info('Exploration stopped on request')
        saved, message = self.save_map('stopped')
        response.success = True
        response.message = 'exploration stopped' + (f'; {message}' if saved else '')
        return response

    async def on_save_map(self, _request, response):
        """Save the map now. Waits for slam_toolbox's pose graph result before answering
        (an async callback, so the rest of the node keeps running meanwhile)."""
        saved, message, pose_graph = self.save_map('requested', return_future=True)
        if pose_graph is not None:
            try:
                result = await pose_graph
                if result.result == SerializePoseGraph.Response.RESULT_SUCCESS:
                    message += '; pose graph saved'
                else:
                    message += f'; pose graph FAILED (result code {result.result})'
            except Exception as error:  # noqa: BLE001 - report any failure to the caller
                message += f'; pose graph FAILED ({error})'
        response.success, response.message = saved, message
        return response

    # ------------------------------------------------------------------ main loop

    def on_map(self, msg):
        self.map = msg

    def tick(self):
        if self.state == IDLE or self.map is None:
            return
        pose = self.robot_pose()
        if pose is None:
            self.get_logger().warn('No robot pose; waiting', throttle_duration_sec=5.0)
            return
        robot = pose[:2]
        if self.last_xy is not None:
            self.distance_driven += math.hypot(robot[0] - self.last_xy[0],
                                               robot[1] - self.last_xy[1])
        self.last_xy = robot

        if (self.state == EXPLORING and self.autosave_period > 0.0 and
                self.last_save_time is not None and
                self.now_s() - self.last_save_time >= self.autosave_period):
            # Count the attempt even if it fails, so a broken path doesn't retry every cycle
            self.last_save_time = self.now_s()
            self.save_map('autosave')

        grid = GridMap(self.map)
        frontiers = self.find_frontiers(grid, robot)
        plan = self.plan_viewpoints(grid, pose, frontiers) if self.strategy == NBV else None
        self.publish_markers(frontiers, plan)

        if self.state == RETURNING:
            return  # the result callback finishes the run

        if plan is not None:
            self.check_reached_viewpoints(plan)

        if self.goal is not None or self.goal_pending:
            if self.strategy == NBV:
                self.monitor_goal_nbv(robot, plan)
            else:
                self.monitor_goal_nearest(robot, frontiers)
            return

        if self.strategy == NBV:
            if plan.best is None and self.reached:
                # Viewpoints near a just-reached goal are held back until the map updates;
                # wait for that before deciding there is nothing left.
                self.get_logger().info('Waiting for the map to update',
                                       throttle_duration_sec=5.0)
                return
            if plan.best is None:
                self.finish_exploration()
                return
            i = plan.best
            self.log_viewpoint('New goal', plan, i)
            self.send_goal(plan.xs[i], plan.ys[i], robot)
            return

        # nearest: frontiers right next to the robot are usually the LiDAR's blind zone
        # around its own body; driving there reveals nothing. Filter them only here, when
        # picking a new goal, because monitor_goal_nearest still needs them to see the
        # current goal's frontier while the robot is close to it.
        candidates = [f for f in frontiers
                      if math.hypot(f.x - robot[0], f.y - robot[1]) >= self.min_goal_distance]
        if not candidates:
            self.finish_exploration()
            return
        best = min(candidates, key=lambda f: f.cost)
        self.send_goal(best.x, best.y, robot)

    def check_progress(self, robot):
        """Blacklist and cancel the current goal if it is stuck or too old."""
        now = self.now_s()
        gx, gy = self.goal
        distance = math.hypot(gx - robot[0], gy - robot[1])
        if distance < self.best_goal_distance - self.progress_distance:
            self.best_goal_distance = distance
            self.last_progress_time = now
        if now - self.last_progress_time > self.progress_timeout:
            self.get_logger().warn(f'No progress towards ({gx:.2f}, {gy:.2f}), blacklisting')
            self.blacklist.append(self.goal)
            self.cancel_goal(CANCEL_FAILED)
        elif now - self.goal_sent_time > self.goal_timeout:
            self.get_logger().warn(f'Goal ({gx:.2f}, {gy:.2f}) timed out, blacklisting')
            self.blacklist.append(self.goal)
            self.cancel_goal(CANCEL_FAILED)

    def monitor_goal_nearest(self, robot, frontiers):
        if self.goal is None or self.goal_pending or self.cancel_reason is not None:
            return  # waiting for Nav2 to accept the goal, or to confirm a cancel
        gx, gy = self.goal

        # Frontier already explored (seen from a distance)? Move on without blacklisting.
        if not any(math.hypot(f.x - gx, f.y - gy) < self.explored_radius or
                   self.near_any_cell(gx, gy, f) for f in frontiers):
            self.get_logger().info(f'Frontier at ({gx:.2f}, {gy:.2f}) explored, next one')
            self.cancel_goal(CANCEL_EXPLORED)
            return
        self.check_progress(robot)

    def monitor_goal_nbv(self, robot, plan):
        if self.goal is None or self.goal_pending or self.cancel_reason is not None:
            return  # waiting for Nav2 to accept the goal, or to confirm a cancel
        gx, gy = self.goal
        goal_gain, goal_utility = self.score_point(plan, gx, gy)
        best = plan.best

        # The goal's area has been seen already (on the way there): go on to the next
        # viewpoint without stopping, or wind down if there is none.
        if goal_gain < self.min_gain:
            if best is None:
                self.get_logger().info(f'Area around ({gx:.2f}, {gy:.2f}) seen, '
                                       'no viewpoints left')
                self.cancel_goal(CANCEL_EXPLORED)
            else:
                self.log_viewpoint('Goal area seen, switching to', plan, best)
                self.switch_goal(plan.xs[best], plan.ys[best], robot)
            return

        # A clearly better viewpoint has appeared. The margin (switch_ratio) stops the
        # robot flip-flopping between two similar goals.
        if (best is not None and
                math.hypot(plan.xs[best] - gx, plan.ys[best] - gy) > self.blacklist_radius and
                plan.utility[best] > self.switch_ratio * goal_utility):
            self.log_viewpoint(f'Better viewpoint (utility {plan.utility[best]:.2f} vs '
                               f'{goal_utility:.2f}), switching to', plan, best)
            self.switch_goal(plan.xs[best], plan.ys[best], robot)
            return

        self.check_progress(robot)

    def check_reached_viewpoints(self, plan):
        """Blacklist reached viewpoints whose area is still unseen once the map has updated.

        slam_toolbox only publishes a new map every few seconds, so a viewpoint is judged
        reached_settle_time after the robot got there, not immediately.
        """
        now = self.now_s()
        still_waiting = []
        for xy, reached_time in self.reached:
            if now - reached_time < self.reached_settle_time:
                still_waiting.append((xy, reached_time))
                continue
            gain, _ = self.score_point(plan, xy[0], xy[1])
            if gain >= self.min_gain:
                self.get_logger().info(f'Viewpoint ({xy[0]:.2f}, {xy[1]:.2f}) reached but its '
                                       f'area is still unseen ({gain:.1f} m^2), blacklisting')
                self.blacklist.append(xy)
        self.reached = still_waiting

    def near_any_cell(self, x, y, frontier):
        cells = frontier.cells_xy
        d2 = (cells[:, 0] - x) ** 2 + (cells[:, 1] - y) ** 2
        return bool(np.any(d2 < self.explored_radius ** 2))

    def finish_exploration(self):
        elapsed = self.now_s() - self.start_time if self.start_time is not None else 0.0
        mapped_area = float(GridMap(self.map).free.sum()) * self.map.info.resolution ** 2
        self.get_logger().info(
            f'EXPLORATION COMPLETE ({self.strategy}): {elapsed:.0f} s, '
            f'drove {self.distance_driven:.1f} m, mapped {mapped_area:.1f} m^2 of free space, '
            f'{self.goals_sent} goals, {len(self.blacklist)} blacklisted')
        self.save_map('exploration complete')

        robot = self.robot_xy()
        if not self.return_to_start or self.start_xy is None:
            self.set_state(IDLE, 'complete')
        elif robot is not None and math.hypot(robot[0] - self.start_xy[0],
                                              robot[1] - self.start_xy[1]) < \
                self.return_skip_distance:
            self.get_logger().info('Already at the start, not returning')
            self.set_state(IDLE, 'complete')
        else:
            self.set_state(RETURNING)
            self.send_goal(self.start_xy[0], self.start_xy[1], robot)

    # ------------------------------------------------------------------ frontiers

    def find_frontiers(self, grid, robot):
        # A free cell with an unknown 4-neighbour is a frontier cell.
        padded = np.pad(grid.unknown, 1, constant_values=False)
        unknown_neighbour = (padded[:-2, 1:-1] | padded[2:, 1:-1] |
                             padded[1:-1, :-2] | padded[1:-1, 2:])
        frontier_mask = grid.free & unknown_neighbour

        # Group touching frontier cells (8-connected) into clusters.
        labels, count = ndimage.label(frontier_mask, structure=np.ones((3, 3), dtype=int))
        if count == 0:
            return []

        frontiers = []
        for index, region in enumerate(ndimage.find_objects(labels), start=1):
            rows, cols = np.nonzero(labels[region] == index)
            rows = rows + region[0].start
            cols = cols + region[1].start
            size_m = len(rows) * grid.res
            if size_m < self.min_frontier_size:
                continue

            xs, ys = grid.to_world(rows, cols)
            # The centroid can fall in unknown space or an obstacle, so use the
            # frontier cell nearest to it as the goal.
            cx, cy = xs.mean(), ys.mean()
            nearest = np.argmin((xs - cx) ** 2 + (ys - cy) ** 2)
            gx, gy = float(xs[nearest]), float(ys[nearest])

            # nbv blacklists viewpoints, not frontiers, so it filters them in plan_viewpoints.
            if self.strategy == NEAREST and self.is_blacklisted(gx, gy):
                continue
            if not self.within_exploration_radius(gx, gy):
                continue

            f = Frontier(gx, gy, size_m, rows, cols, np.column_stack((xs, ys)))
            distance = math.hypot(gx - robot[0], gy - robot[1])
            f.cost = self.distance_weight * distance - self.size_weight * size_m
            frontiers.append(f)
        return frontiers

    def is_blacklisted(self, x, y):
        return any(math.hypot(x - bx, y - by) < self.blacklist_radius
                   for bx, by in self.blacklist)

    def within_exploration_radius(self, x, y):
        if self.max_exploration_radius <= 0.0 or self.start_xy is None:
            return True
        return math.hypot(x - self.start_xy[0], y - self.start_xy[1]) <= \
            self.max_exploration_radius

    # ------------------------------------------------------------------ next-best-view

    def plan_viewpoints(self, grid, pose, frontiers):
        """Score candidate viewpoints for this cycle. Returns a plan; plan.best is None
        when there is nothing worth visiting."""
        rx, ry, yaw = pose
        res = grid.res
        plan = SimpleNamespace(grid=grid, pose=pose, best=None,
                               xs=np.zeros(0), ys=np.zeros(0), gain=np.zeros(0),
                               path=np.zeros(0), utility=np.zeros(0),
                               path_map=None, region_map=None, robot_region=0)

        robot_cell = grid.to_cell(rx, ry)
        if not grid.inside(*robot_cell):
            self.get_logger().warn('Robot is outside the map', throttle_duration_sec=5.0)
            return plan

        # Where the robot fits: known free (or the blind zone around the robot) and at
        # least robot_radius from any obstacle.
        clearance = ndimage.distance_transform_edt(~grid.occupied) * res
        rows_idx, cols_idx = np.ogrid[:grid.height, :grid.width]
        near_robot = ((rows_idx - robot_cell[0]) ** 2 + (cols_idx - robot_cell[1]) ** 2 <=
                      (NEAR_ROBOT_RADIUS / res) ** 2)
        drivable = (grid.free | (grid.unknown & near_robot)) & (clearance >= self.robot_radius)

        plan.path_map = self.path_lengths(drivable, robot_cell, res)
        if plan.path_map is None:
            self.get_logger().warn('Robot is not on drivable space in the map',
                                   throttle_duration_sec=5.0)
            return plan
        plan.region_map = self.segment_regions(grid)
        if plan.region_map is not None:
            plan.robot_region = int(plan.region_map[robot_cell])

        if not frontiers:
            return plan

        # Candidate viewpoints: a grid of drivable, reachable spots with some room around
        # them, close enough to a frontier to see past it.
        frontier_mask = np.zeros_like(grid.free)
        for f in frontiers:
            frontier_mask[f.rows, f.cols] = True
        frontier_distance = ndimage.distance_transform_edt(~frontier_mask) * res
        step = max(1, round(self.viewpoint_spacing / res))
        lattice = np.zeros_like(grid.free)
        lattice[::step, ::step] = True
        mask = (lattice & drivable & np.isfinite(plan.path_map) &
                (clearance >= self.viewpoint_clearance) &
                (frontier_distance <= self.viewpoint_max_distance))
        rows, cols = np.nonzero(mask)
        xs, ys = grid.to_world(rows, cols)

        keep = np.hypot(xs - rx, ys - ry) >= self.min_goal_distance
        excluded = self.blacklist + [xy for xy, _ in self.reached]
        for bx, by in excluded:
            keep &= np.hypot(xs - bx, ys - by) >= self.blacklist_radius
        if self.max_exploration_radius > 0.0:
            keep &= (np.hypot(xs - self.start_xy[0], ys - self.start_xy[1]) <=
                     self.max_exploration_radius)
        rows, cols, xs, ys = rows[keep], cols[keep], xs[keep], ys[keep]

        path = plan.path_map[rows, cols]
        if len(rows) > self.max_viewpoints:
            nearest = np.argsort(path)[:self.max_viewpoints]
            rows, cols, xs, ys, path = rows[nearest], cols[nearest], xs[nearest], \
                ys[nearest], path[nearest]

        gain = self.information_gain(grid, rows, cols)
        plan.xs, plan.ys, plan.gain, plan.path = xs, ys, gain, path
        plan.utility = self.utility(plan, xs, ys, rows, cols, gain, path)
        plan.utility[gain < self.min_gain] = 0.0
        if len(xs) and plan.utility.max() > 0.0:
            plan.best = int(np.argmax(plan.utility))
        return plan

    def utility(self, plan, xs, ys, rows, cols, gain, path):
        rx, ry, yaw = plan.pose
        heading_error = np.abs(np.angle(np.exp(1j * (np.arctan2(ys - ry, xs - rx) - yaw))))
        heading_factor = 1.0 - self.heading_weight * heading_error / math.pi
        region_factor = np.ones(len(xs))
        if plan.region_map is not None and plan.robot_region > 0:
            same_region = plan.region_map[rows, cols] == plan.robot_region
            region_factor[same_region] += self.region_bonus
        return gain * np.exp(-self.distance_decay * path) * heading_factor * region_factor

    def score_point(self, plan, x, y):
        """Gain and utility of an arbitrary point (the current goal or a reached viewpoint)."""
        grid = plan.grid
        row, col = grid.to_cell(x, y)
        if plan.path_map is None or not grid.inside(row, col):
            return 0.0, 0.0
        rows, cols = np.array([row]), np.array([col])
        gain = self.information_gain(grid, rows, cols)
        path = plan.path_map[row, col]
        if not np.isfinite(path):
            # Not drivable in our own model (for example a new obstacle nearby); Nav2 may
            # still get there, so fall back to the straight-line distance.
            path = math.hypot(x - plan.pose[0], y - plan.pose[1])
        utility = self.utility(plan, np.array([x]), np.array([y]), rows, cols, gain,
                               np.array([path]))
        return float(gain[0]), float(utility[0])

    def information_gain(self, grid, rows, cols):
        """Unknown area (m^2) a 360 degree scan from each cell would reveal.

        Casts gain_rays rays out to gain_range. A ray stops at the first obstacle or at the
        map edge; the unknown cells it passes before that are counted once per viewpoint.
        """
        n = len(rows)
        gain = np.zeros(n)
        if n == 0:
            return gain
        h, w = grid.height, grid.width
        angles = np.linspace(0.0, 2.0 * math.pi, self.gain_rays, endpoint=False)
        steps = np.arange(1, int(self.gain_range / grid.res) + 1)
        sin_steps = np.sin(angles)[:, None] * steps[None, :]     # (rays, steps)
        cos_steps = np.cos(angles)[:, None] * steps[None, :]

        for start in range(0, n, GAIN_CHUNK):
            r0 = rows[start:start + GAIN_CHUNK, None, None] + 0.5
            c0 = cols[start:start + GAIN_CHUNK, None, None] + 0.5
            ray_rows = np.floor(r0 + sin_steps).astype(np.int64)   # (chunk, rays, steps)
            ray_cols = np.floor(c0 + cos_steps).astype(np.int64)
            inside = (ray_rows >= 0) & (ray_rows < h) & (ray_cols >= 0) & (ray_cols < w)
            ray_rows = np.clip(ray_rows, 0, h - 1)
            ray_cols = np.clip(ray_cols, 0, w - 1)
            values = grid.data[ray_rows, ray_cols]
            blocked = np.logical_or.accumulate((values >= OCCUPIED_THRESHOLD) | ~inside, axis=2)
            seen_unknown = (values < 0) & ~blocked

            # Count each unknown cell once per viewpoint (nearby cells are hit by many rays).
            chunk = len(r0)
            viewpoint = np.broadcast_to(np.arange(chunk)[:, None, None], values.shape)
            keys = viewpoint[seen_unknown] * (h * w) + (ray_rows * w + ray_cols)[seen_unknown]
            counts = np.bincount(np.unique(keys) // (h * w), minlength=chunk)
            gain[start:start + chunk] = counts * grid.res ** 2
        return gain

    def path_lengths(self, drivable, robot_cell, res):
        """Driving distance (m) from the robot to every drivable cell, inf if unreachable.

        One Dijkstra run over the 8-connected grid of drivable cells, so walls between the
        robot and a spot make it far away even if the straight line is short.
        """
        h, w = drivable.shape
        start = robot_cell
        if not drivable.any():
            return None
        if not drivable[start]:
            # The robot's own cell can be marked undrivable (for example close to a wall);
            # start from the nearest drivable cell instead, if there is one close by.
            distance, (near_rows, near_cols) = ndimage.distance_transform_edt(
                ~drivable, return_indices=True)
            if distance[start] * res > NEAR_ROBOT_RADIUS:
                return None
            start = (near_rows[start], near_cols[start])

        index = np.full((h, w), -1, dtype=np.int64)
        count = int(drivable.sum())
        index[drivable] = np.arange(count)

        sources, targets, weights = [], [], []
        for dr, dc, length in ((0, 1, 1.0), (1, 0, 1.0), (1, 1, math.sqrt(2.0)),
                               (1, -1, math.sqrt(2.0))):
            c0, c1 = (0, w - dc) if dc >= 0 else (-dc, w)
            src = index[0:h - dr, c0:c1]
            dst = index[dr:h, c0 + dc:c1 + dc]
            linked = (src >= 0) & (dst >= 0)
            sources.append(src[linked])
            targets.append(dst[linked])
            weights.append(np.full(int(linked.sum()), length * res))
        graph = coo_matrix((np.concatenate(weights),
                            (np.concatenate(sources), np.concatenate(targets))),
                           shape=(count, count)).tocsr()
        distances = dijkstra(graph, directed=False, indices=int(index[start]))

        path_map = np.full((h, w), np.inf)
        path_map[drivable] = distances
        return path_map

    def segment_regions(self, grid):
        """Split the known free space into rooms. Returns a label per cell (0 = none).

        Shrinking the free space by half a door width removes doorways, so each remaining
        connected piece is one room (morphological room segmentation). Every cell then
        takes the label of the nearest room core.
        """
        res = grid.res
        wall_distance = ndimage.distance_transform_edt(grid.free) * res
        core = wall_distance > self.region_door_width / 2.0 + res
        labels, count = ndimage.label(core, structure=np.ones((3, 3), dtype=int))
        if count == 0:
            return None
        sizes = ndimage.sum(core, labels, index=np.arange(1, count + 1)) * res ** 2
        small = np.nonzero(sizes < self.min_region_area)[0] + 1
        labels[np.isin(labels, small)] = 0
        if not labels.any():
            return None
        _, (near_rows, near_cols) = ndimage.distance_transform_edt(
            labels == 0, return_indices=True)
        return labels[near_rows, near_cols]

    def log_viewpoint(self, prefix, plan, i):
        same_room = (plan.region_map is not None and plan.robot_region > 0 and
                     plan.region_map[plan.grid.to_cell(plan.xs[i], plan.ys[i])] ==
                     plan.robot_region)
        self.get_logger().info(
            f'{prefix} ({plan.xs[i]:.2f}, {plan.ys[i]:.2f}): gain {plan.gain[i]:.1f} m^2, '
            f'path {plan.path[i]:.1f} m, utility {plan.utility[i]:.2f}'
            f'{", same room" if same_room else ""}')

    # ------------------------------------------------------------------ Nav2 goals

    def send_goal(self, x, y, robot):
        x, y = float(x), float(y)
        pose = PoseStamped()
        pose.header.frame_id = self.global_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = x, y
        # Face along the direction of travel, so the robot doesn't turn on the spot at the
        # end (the LiDAR sees 360 degrees, so the final heading doesn't matter for mapping).
        yaw = math.atan2(y - robot[1], x - robot[0]) if robot else 0.0
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)

        goal = NavigateToPose.Goal()
        goal.pose = pose
        self.goal_pending = True
        self.cancel_reason = None
        if self.state == EXPLORING:
            self.goals_sent += 1
        self.get_logger().info(f'{self.state}: goal ({x:.2f}, {y:.2f})')
        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(lambda fut: self.on_goal_response(fut, (x, y)))

    def switch_goal(self, x, y, robot):
        """Replace the active goal without cancelling it first. Nav2 preempts the old goal
        when it accepts the new one, so the robot keeps driving."""
        if self.goal_handle is not None:
            self.replaced_handles.append(self.goal_handle)
        self.send_goal(x, y, robot)

    def on_goal_response(self, future, xy):
        self.goal_pending = False
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn(f'Nav2 rejected goal ({xy[0]:.2f}, {xy[1]:.2f})')
            # If this was meant to replace a goal, that goal is still running: keep it.
            self.forget_replaced(self.goal_handle)
            if self.state == EXPLORING:
                self.blacklist.append(xy)
            elif self.state == RETURNING:
                self.set_state(IDLE, 'complete')
            return
        if self.state == IDLE:     # stopped while the goal was being sent
            handle.cancel_goal_async()
            return
        self.goal_handle = handle
        self.goal = xy
        self.goal_sent_time = self.now_s()
        self.last_progress_time = self.goal_sent_time
        self.best_goal_distance = math.inf
        handle.get_result_async().add_done_callback(
            lambda fut: self.on_goal_result(fut, handle, xy))

    def forget_replaced(self, handle):
        """Remove a handle from replaced_handles. Returns True if it was there.

        Compared by identity, so this doesn't depend on how ClientGoalHandle implements
        equality or hashing.
        """
        before = len(self.replaced_handles)
        self.replaced_handles = [h for h in self.replaced_handles if h is not handle]
        return len(self.replaced_handles) != before

    def on_goal_result(self, future, handle, xy):
        if self.forget_replaced(handle):
            return  # preempted by a newer goal on purpose, not a failure
        if handle is not self.goal_handle:
            return  # result of an older goal (for example one cancelled by /explore/stop)
        status = future.result().status
        reason = self.cancel_reason
        self.goal = None
        self.goal_handle = None
        self.cancel_reason = None

        if self.state == RETURNING:
            ok = status == GoalStatus.STATUS_SUCCEEDED
            self.get_logger().info('Back at the start' if ok else 'Could not return to start')
            self.set_state(IDLE, 'complete')
            return
        if self.state != EXPLORING:
            return

        if status == GoalStatus.STATUS_SUCCEEDED:
            if self.strategy == NBV:
                # Judged once the map has caught up, in check_reached_viewpoints.
                self.reached.append((xy, self.now_s()))
                return
            # Reached, but if the frontier is still there the robot can't see past it from
            # here (for example a gap too narrow to enter). Blacklist so it isn't retried.
            robot = self.robot_xy()
            if robot is not None and any(
                    math.hypot(f.x - xy[0], f.y - xy[1]) < self.explored_radius
                    for f in self.find_frontiers(GridMap(self.map), robot)):
                self.get_logger().info(f'Frontier at ({xy[0]:.2f}, {xy[1]:.2f}) persists, '
                                       'blacklisting')
                self.blacklist.append(xy)
        elif status == GoalStatus.STATUS_ABORTED:
            self.get_logger().warn(f'Nav2 could not reach ({xy[0]:.2f}, {xy[1]:.2f}), '
                                   'blacklisting')
            self.blacklist.append(xy)
        elif status == GoalStatus.STATUS_CANCELED and reason is None:
            # Cancelled by someone else (for example a new goal from RViz).
            self.blacklist.append(xy)

    def cancel_goal(self, reason):
        self.cancel_reason = reason
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        if reason == CANCEL_STOP:
            self.goal = None
            self.goal_handle = None
        # Otherwise the result callback clears the goal once Nav2 confirms the cancel.

    # ------------------------------------------------------------------ helpers

    def save_map(self, reason, return_future=False, with_pose_graph=True):
        """Write the latest /map as <path>.pgm/.yaml and ask slam_toolbox for its pose graph.

        Returns (saved, message), or (saved, message, pose_graph_future) if return_future.
        The pose graph result is logged when slam_toolbox answers.
        """
        def done(saved, message, future=None):
            return (saved, message, future) if return_future else (saved, message)

        if not self.save_map_path:
            return done(False, 'map saving is disabled (save_map_path is empty)')
        if self.map is None:
            self.get_logger().warn('No /map received yet, nothing to save')
            return done(False, 'no /map received yet')
        path = os.path.abspath(os.path.expanduser(self.save_map_path))
        try:
            # Missing folders are created; slam_toolbox doesn't do that for the pose graph
            os.makedirs(os.path.dirname(path), exist_ok=True)
            write_map_files(self.map, path)
        except OSError as error:
            self.get_logger().error(f'Saving the map to {path}.pgm/.yaml failed: {error}')
            return done(False, f'saving the map failed: {error}')
        self.last_save_time = self.now_s()
        self.get_logger().info(f'Map saved ({reason}) to {path}.pgm/.yaml')
        message = f'map saved to {path}.pgm/.yaml'

        future = None
        if with_pose_graph:
            if self.serialize_client.service_is_ready():
                request = SerializePoseGraph.Request()
                request.filename = path
                future = self.serialize_client.call_async(request)
                future.add_done_callback(lambda f: self.log_pose_graph_result(f, path))
            else:
                self.get_logger().warn('slam_toolbox/serialize_map not available, pose graph '
                                       'not saved')
                message += '; pose graph not saved (slam_toolbox not available)'
        return done(True, message, future)

    def log_pose_graph_result(self, future, path):
        try:
            response = future.result()
        except Exception as error:  # noqa: BLE001 - any failure of the call is just logged
            self.get_logger().error(f'Saving the pose graph to {path}.posegraph failed: {error}')
            return
        if response.result == SerializePoseGraph.Response.RESULT_SUCCESS:
            self.get_logger().info(f'Pose graph saved to {path}.posegraph/.data')
        else:
            self.get_logger().error(f'Saving the pose graph to {path}.posegraph failed '
                                    f'(slam_toolbox result code {response.result})')

    def save_map_on_shutdown(self):
        """On Ctrl+C: save only if exploration was interrupted mid-run.

        After a completed or stopped exploration the map was already saved, and saving
        every shutdown would overwrite a good map with whatever a later session saw.
        slam_toolbox is shutting down at the same time, so only the .pgm/.yaml is written.
        """
        if self.state != EXPLORING:
            return
        self.save_map('shutdown during exploration', with_pose_graph=False)

    def robot_pose(self):
        """(x, y, yaw) of the robot in the global frame, or None."""
        try:
            t = self.tf_buffer.lookup_transform(self.global_frame, self.base_frame, Time())
        except tf2_ros.TransformException:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return (t.transform.translation.x, t.transform.translation.y, yaw)

    def robot_xy(self):
        pose = self.robot_pose()
        return pose[:2] if pose is not None else None

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_state(self, state, label=None):
        self.state = state
        self.status_pub.publish(String(data=label or state))

    def publish_markers(self, frontiers, plan):
        stamp = self.get_clock().now().to_msg()
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        def marker(ns, mid, mtype, scale, rgba):
            m = Marker()
            m.header.frame_id = self.global_frame
            m.header.stamp = stamp
            m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = scale
            m.color = ColorRGBA(r=rgba[0], g=rgba[1], b=rgba[2], a=rgba[3])
            return m

        cells = marker('frontier_cells', 0, Marker.POINTS, 0.05, (1.0, 0.8, 0.0, 1.0))
        for f in frontiers:
            cells.points.extend(Point(x=float(x), y=float(y)) for x, y in f.cells_xy)
        markers.markers.append(cells)

        if plan is None:
            goals = marker('frontier_goals', 1, Marker.SPHERE_LIST, 0.15, (1.0, 0.5, 0.0, 1.0))
            goals.points = [Point(x=f.x, y=f.y) for f in frontiers]
            markers.markers.append(goals)
        elif len(plan.xs):
            # Viewpoints: dark blue = low utility, cyan = high, grey = not worth visiting.
            views = marker('viewpoints', 1, Marker.SPHERE_LIST, 0.1, (1.0, 1.0, 1.0, 1.0))
            top = plan.utility.max() if plan.utility.max() > 0.0 else 1.0
            for x, y, u in zip(plan.xs, plan.ys, plan.utility):
                views.points.append(Point(x=float(x), y=float(y)))
                if u <= 0.0:
                    views.colors.append(ColorRGBA(r=0.5, g=0.5, b=0.5, a=0.5))
                else:
                    level = float(u / top)
                    views.colors.append(ColorRGBA(r=0.0, g=level, b=1.0, a=0.9))
            markers.markers.append(views)

        if self.goal is not None:
            current = marker('current_goal', 2, Marker.SPHERE, 0.3, (0.0, 0.9, 0.2, 1.0))
            current.pose.position.x, current.pose.position.y = self.goal
            markers.markers.append(current)
        if self.blacklist:
            black = marker('blacklist', 3, Marker.SPHERE_LIST, 0.2, (0.9, 0.1, 0.1, 1.0))
            black.points = [Point(x=float(x), y=float(y)) for x, y in self.blacklist]
            markers.markers.append(black)
        self.marker_pub.publish(markers)


def main():
    rclpy.init()
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ctrl+C (or ros2 launch shutting down): keep the progress of an unfinished run
        node.save_map_on_shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
