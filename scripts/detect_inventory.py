import json
from array import array

import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


COMPONENTS = {
    1: "MOTOR-001",
    2: "SENSOR-002",
    3: "ACTUATOR-003",
    4: "GEARBOX-004"
}


class InventoryDetector(Node):

    def __init__(self):
        super().__init__('inventory_detector')

        self.dictionary = cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_4X4_50
        )

        self.parameters = cv2.aruco.DetectorParameters_create()

        self.create_subscription(
            Image,
            '/inventory_camera/image',
            self.image_callback,
            qos_profile_sensor_data
        )

        self.image_pub = self.create_publisher(
            Image,
            '/inventory/annotated_image',
            qos_profile_sensor_data
        )

        self.detection_pub = self.create_publisher(
            String,
            '/inventory/detections',
            10
        )

        self.last_ids = None

        self.get_logger().info(
            'Inventory detection system started.'
        )

    def image_callback(self, msg):

        encoding = msg.encoding.lower()

        if encoding not in ('rgb8', 'bgr8'):
            return

        image = np.ndarray(
            (msg.height, msg.width, 3),
            dtype=np.uint8,
            buffer=bytes(msg.data),
            strides=(msg.step, 3, 1)
        ).copy()

        if encoding == 'rgb8':
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)

        gray = cv2.cvtColor(
            image, cv2.COLOR_BGR2GRAY
        )

        corners, ids, rejected = cv2.aruco.detectMarkers(
            gray,
            self.dictionary,
            parameters=self.parameters
        )

        detections = []

        if ids is not None:

            cv2.aruco.drawDetectedMarkers(
                image, corners, ids
            )

            for marker_corners, marker_id in zip(
                corners, ids.flatten()
            ):
                marker_id = int(marker_id)

                component = COMPONENTS.get(
                    marker_id, "UNKNOWN"
                )

                points = marker_corners.reshape(4, 2)
                center = points.mean(axis=0)

                u, v = int(center[0]), int(center[1])

                cv2.circle(image, (u, v), 4, (0, 0, 255), -1)

                cv2.putText(
                    image,
                    component,
                    (u - 50, v - 50),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 255, 0),
                    2
                )

                detections.append({
                    "marker_id": marker_id,
                    "component": component,
                    "u": u,
                    "v": v
                })

        current_ids = sorted(
            d["marker_id"] for d in detections
        )

        if current_ids != self.last_ids:
            self.get_logger().info(
                f"Detected components: {detections}"
            )
            self.last_ids = current_ids

        result = String()
        result.data = json.dumps({
            "stamp": {
                "sec": msg.header.stamp.sec,
                "nanosec": msg.header.stamp.nanosec
            },
            "frame_id": msg.header.frame_id,
            "detections": detections
        })
        self.detection_pub.publish(result)

        output = Image()
        output.header = msg.header
        output.height = msg.height
        output.width = msg.width
        output.encoding = 'bgr8'
        output.step = msg.width * 3
        output.data = array('B', image.tobytes())

        self.image_pub.publish(output)


def main():
    rclpy.init()
    node = InventoryDetector()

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
