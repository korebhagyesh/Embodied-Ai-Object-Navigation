import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Float32


class DistanceSensor(Node):

    def __init__(self):
        super().__init__('distance_sensor')

        # Create a publisher for distance measurements
        self.publisher = self.create_publisher(
            Float32,
            '/obstacle_distance',
            10
        )

        # Simulated obstacle distances in metres
        self.distances = [
            2.0,
            1.5,
            1.2,
            0.8,
            0.4,
            0.3,
            0.7,
            1.5
        ]

        self.index = 0

        # Publish one measurement every second
        self.timer = self.create_timer(
            1.0,
            self.publish_distance
        )

        self.get_logger().info('Distance sensor started')

    def publish_distance(self):

        msg = Float32()

        msg.data = self.distances[self.index]

        self.publisher.publish(msg)

        self.get_logger().info(
            f'Obstacle distance: {msg.data:.2f} m'
        )

        # Repeat the measurement sequence
        self.index = (
            self.index + 1
        ) % len(self.distances)


def main(args=None):

    rclpy.init(args=args)

    node = DistanceSensor()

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