"""Deterministic localization inputs for P1-11's real navigation and safety checks."""

import copy
import math

from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from aether_task_executor.msg import MapBinding, Readiness


class StableLocalization:
    def __init__(self, node, rig, vehicle):
        self.node, self.rig = node, rig
        timestamp = node.get_clock().now()
        self.binding = MapBinding(
            kind=MapBinding.LOCALIZATION_SESSION, localization_session_id=f'{vehicle}-stable',
            coordinate_epoch=timestamp.nanoseconds)
        self.navigation_ready = False
        self.odom = None
        transient = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.session_pub = node.create_publisher(Readiness, '/localization/session_readiness', 1)
        self.grid_pub = node.create_publisher(OccupancyGrid, '/map', transient)
        self.cloud_pub = node.create_publisher(
            PointCloud2, '/lidar_odometry/deskewed_scan_points', qos_profile_sensor_data)
        self.pose_pub = node.create_publisher(Odometry, '/state_estimation/pose', qos_profile_sensor_data)
        node.create_subscription(Odometry, '/odom', self.record_odom, 4)
        node.create_subscription(Readiness, '/task_executor/readiness', self.record_readiness, 1)

        self.grid = OccupancyGrid(header=Header(frame_id='map'))
        self.grid.info.map_load_time = timestamp.to_msg()
        self.grid.info.resolution = .05
        self.grid.info.width = self.grid.info.height = 160
        self.grid.info.origin.position.x = self.grid.info.origin.position.y = -4.
        self.grid.info.origin.orientation.w = 1.
        edges = [(i, j) for j in range(20, 143) for i in range(19, 143)
                 if (i in (19, 142) or j in (20, 142)) and not (i == 142 and 46 < j < 60)]
        cells = [0] * (160 * 160)
        for x, y in edges:
            cells[y * 160 + x] = 100
        self.grid.data = cells
        points = [(-4. + (x + .5) * .05, -4. + (y + .5) * .05, .25) for x, y in edges]
        self.cloud = create_cloud_xyz32(Header(frame_id='map'), points)
        # The rig owns odom -> base_link and base_link -> lidar_link. Keep map and odom aligned.
        rig.static.sendTransform(rig.transform(timestamp.to_msg(), 'map', 'odom', 0., 0., 0., 0.))
        rig.next_scan = math.inf
        node.create_timer(.1, self.publish)
        node.create_timer(1., self.publish_grid)

    def record_odom(self, message):
        self.odom = message

    def record_readiness(self, message):
        self.navigation_ready = message.navigation_ready

    def publish(self):
        if self.odom is None:
            return
        stamp = self.odom.header.stamp
        self.session_pub.publish(Readiness(
            stamp=stamp, binding=self.binding, localization_ready=True))
        pose = copy.copy(self.odom)
        pose.header = Header(stamp=stamp, frame_id='map')
        self.pose_pub.publish(pose)
        self.cloud.header.stamp = stamp
        self.cloud_pub.publish(self.cloud)

    def publish_grid(self):
        self.grid.header.stamp = self.node.get_clock().now().to_msg()
        self.grid_pub.publish(self.grid)
