import math
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Float32
from geometry_msgs.msg import Twist


class ObstacleController(Node):

    def __init__(self):
        super().__init__('obstacle_controller')

        self.subscription = self.create_subscription(
            Float32,
            '/obstacle_distance',
            self.distance_callback,
            10
        )

        self.publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        # Sensor timeout configuration
        self.sensor_timeout = 2.5
        self.last_received = None
        self.watchdog_active = False

        # Check sensor communication every 0.2 seconds
        self.timer = self.create_timer(
            0.2,
            self.check_sensor_timeout
        )

        self.get_logger().info('Obstacle controller started')

    def distance_callback(self, msg):

        self.last_received = time.monotonic()
        self.watchdog_active = False

        distance = msg.data
        velocity = Twist()

        if not math.isfinite(distance) or distance < 0:
            velocity.linear.x = 0.0
            status = 'INVALID SENSOR DATA - STOP'

        elif distance > 1.0:
            velocity.linear.x = 0.30
            status = 'MOVE FORWARD'

        elif distance >= 0.5:
            velocity.linear.x = 0.10
            status = 'SLOW DOWN'

        else:
            velocity.linear.x = 0.0
            status = 'STOP'

        velocity.angular.z = 0.0

        self.publisher.publish(velocity)

        self.get_logger().info(
            f'Distance: {distance:.2f} m | '
            f'Decision: {status} | '
            f'Speed: {velocity.linear.x:.2f} m/s'
        )

    def check_sensor_timeout(self):

        if (
            self.last_received is None
            or time.monotonic() - self.last_received
            > self.sensor_timeout
        ):

            # Publish zero movement command
            velocity = Twist()
            self.publisher.publish(velocity)

            if not self.watchdog_active:
                self.get_logger().warning(
                    'NO RECENT SENSOR DATA - STOP'
                )

                self.watchdog_active = True


def main(args=None):

    rclpy.init(args=args)

    node = ObstacleController()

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