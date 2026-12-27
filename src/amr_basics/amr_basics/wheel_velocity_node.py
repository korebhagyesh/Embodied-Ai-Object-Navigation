import math

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray

from amr_basics.differential_drive import inverse_kinematics


class WheelVelocityNode(Node):

    def __init__(self):
        super().__init__('wheel_velocity_node')

        # Receive robot movement commands
        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.velocity_callback,
            10
        )

        # Publish left and right wheel velocity targets
        self.publisher = self.create_publisher(
            Float64MultiArray,
            '/wheel_velocity_targets',
            10
        )

        self.get_logger().info('Wheel velocity node started')

    def velocity_callback(self, msg):

        linear = msg.linear.x
        angular = msg.angular.z

        if math.isfinite(linear) and math.isfinite(angular):

            left, right = inverse_kinematics(
                linear,
                angular
            )

        else:

            left, right = 0.0, 0.0

        wheel_msg = Float64MultiArray()

        wheel_msg.data = [left, right]

        self.publisher.publish(wheel_msg)

        self.get_logger().info(
            f'Left wheel: {left:.2f} rad/s | '
            f'Right wheel: {right:.2f} rad/s'
        )


def main(args=None):

    rclpy.init(args=args)

    node = WheelVelocityNode()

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