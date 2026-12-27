import math

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32


class LidarDistanceNode(Node):

    def __init__(self):
        super().__init__('lidar_distance_node')

        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.publisher = self.create_publisher(
            Float32,
            '/obstacle_distance',
            10
        )

        self.front_angle = math.radians(20)

        self.get_logger().info('LiDAR distance node started')

    def scan_callback(self, msg):

        front_distances = []

        for i, distance in enumerate(msg.ranges):

            angle = msg.angle_min + i * msg.angle_increment

            if abs(angle) <= self.front_angle:

                if distance == float('inf'):
                    front_distances.append(msg.range_max)

                elif (
                    math.isfinite(distance)
                    and msg.range_min <= distance <= msg.range_max
                ):
                    front_distances.append(distance)

                else:
                    front_distances.append(0.0)

        if front_distances:
            minimum_distance = min(front_distances)

        else:
            minimum_distance = 0.0

        output = Float32()
        output.data = float(minimum_distance)

        self.publisher.publish(output)

        self.get_logger().info(
            f'Front obstacle distance: {minimum_distance:.2f} m',
            throttle_duration_sec=1.0
        )


def main(args=None):

    rclpy.init(args=args)

    node = LidarDistanceNode()

    try:
        rclpy.spin(node)

    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()