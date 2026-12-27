import json
import math
import time
from collections import deque

import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.time import Time
from rclpy.clock import ClockType
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException


class InventoryLocalization(Node):

    def __init__(self):
        super().__init__('inventory_localization')

        self.camera_info = None
        self.depth_frames = deque(maxlen=20)
        self.pending = deque(maxlen=30)
        self.last_log = 0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )

        self.create_subscription(
            CameraInfo,
            '/inventory_camera/camera_info',
            self.info_callback,
            qos_profile_sensor_data
        )

        self.create_subscription(
            Image,
            '/inventory_camera/depth_image',
            self.depth_callback,
            qos_profile_sensor_data
        )

        self.create_subscription(
            String,
            '/inventory/detections',
            self.detection_callback,
            10
        )

        self.publisher = self.create_publisher(
            String,
            '/inventory/localized_detections',
            10
        )

        self.create_timer(0.1, self.process)

        self.get_logger().info(
            'Inventory localization started.'
        )

    def info_callback(self, msg):
        self.camera_info = msg

    def depth_callback(self, msg):
        if msg.encoding != '32FC1':
            return

        depth = np.ndarray(
            (msg.height, msg.width),
            dtype='>f4' if msg.is_bigendian else '<f4',
            buffer=bytes(msg.data),
            strides=(msg.step, 4)
        ).copy()

        stamp = (
            msg.header.stamp.sec * 1000000000
            + msg.header.stamp.nanosec
        )

        self.depth_frames.append((stamp, depth))

    def detection_callback(self, msg):
        data = json.loads(msg.data)

        if not data['detections']:
            return

        stamp = (
            data['stamp']['sec'] * 1000000000
            + data['stamp']['nanosec']
        )

        self.pending.append(
            (stamp, data, time.monotonic())
        )

    def process(self):

        if self.camera_info is None or not self.depth_frames:
            return

        if not self.pending:
            return

        stamp, data, received = self.pending[0]

        if time.monotonic() - received > 3:
            self.pending.popleft()
            return

        depth_stamp, depth = min(
            self.depth_frames,
            key=lambda item: abs(item[0] - stamp)
        )

        if abs(depth_stamp - stamp) > 50000000:
            return

        try:
            transform = self.tf_buffer.lookup_transform(
                'map',
                'base_footprint',
                Time(
                    nanoseconds=stamp,
                    clock_type=ClockType.ROS_TIME
                )
            ).transform

        except TransformException:
            return

        self.pending.popleft()

        if depth.shape != (
            self.camera_info.height,
            self.camera_info.width
        ):
            return

        k = self.camera_info.k
        fx, fy = k[0], k[4]
        cx, cy = k[2], k[5]

        if fx <= 0 or fy <= 0:
            return

        q = transform.rotation

        yaw = math.atan2(
            2 * (q.w * q.z + q.x * q.y),
            1 - 2 * (q.y**2 + q.z**2)
        )

        results = []

        for detection in data['detections']:

            u = detection['u']
            v = detection['v']

            patch = depth[
                max(0, v - 3):v + 4,
                max(0, u - 3):u + 4
            ]

            valid = patch[
                np.isfinite(patch)
                & (patch >= 0.15)
                & (patch <= 6.0)
            ]

            if valid.size == 0:
                continue

            z = float(np.median(valid))

            x_camera = (u - cx) * z / fx
            y_camera = (v - cy) * z / fy

            x_robot = 0.16 + z
            y_robot = -x_camera
            z_robot = 0.475 - y_camera

            map_x = (
                transform.translation.x
                + math.cos(yaw) * x_robot
                - math.sin(yaw) * y_robot
            )

            map_y = (
                transform.translation.y
                + math.sin(yaw) * x_robot
                + math.cos(yaw) * y_robot
            )

            map_z = transform.translation.z + z_robot

            result = {
                "marker_id": detection['marker_id'],
                "component": detection['component'],
                "depth_m": round(z, 3),
                "map_x": round(map_x, 3),
                "map_y": round(map_y, 3),
                "map_z": round(map_z, 3)
            }

            results.append(result)

        output = String()
        output.data = json.dumps({
            "stamp": data['stamp'],
            "detections": results
        })

        self.publisher.publish(output)

        if results and time.monotonic() - self.last_log >= 2:
            self.get_logger().info(str(results))
            self.last_log = time.monotonic()


def main():
    rclpy.init()
    node = InventoryLocalization()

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
