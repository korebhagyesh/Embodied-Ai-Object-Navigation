import argparse
import time
from pathlib import Path

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class ImageCollector(Node):

    def __init__(self, output):
        super().__init__('inventory_image_collector')

        self.output = output
        self.bridge = CvBridge()
        self.count = 0
        self.last_capture = 0.0

        self.subscription = self.create_subscription(
            Image,
            '/inventory_camera/image',
            self.image_callback,
            qos_profile_sensor_data
        )

        self.get_logger().info(
            f'Saving images to {self.output}'
        )

    def image_callback(self, msg):

        now = time.monotonic()

        # Capture approximately two images per second
        if now - self.last_capture < 0.5:
            return

        image = self.bridge.imgmsg_to_cv2(
            msg, desired_encoding='bgr8'
        )

        filename = self.output / f'image_{self.count:05d}.png'

        if cv2.imwrite(str(filename), image):
            self.count += 1
            self.last_capture = now

            if self.count == 1 or self.count % 20 == 0:
                self.get_logger().info(
                    f'Captured {self.count} images'
                )


def main():

    parser = argparse.ArgumentParser()
    parser.add_argument('session')
    args = parser.parse_args()

    output = Path('data/perception') / args.session
    output.mkdir(parents=True, exist_ok=False)

    rclpy.init(args=[])
    node = ImageCollector(output)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        print(f'Total images captured: {node.count}')
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
