import json
import time
import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge

from evaluate_label_detector import (
    MODEL,
    read_aruco,
    select_regions,
    decode_regions,
    marker_box,
    iou
)

COMPONENTS = {
    1: 'MOTOR-001',
    2: 'SENSOR-002',
    3: 'ACTUATOR-003',
    4: 'GEARBOX-004'
}


class HybridDetector(Node):

    def __init__(self):

        super().__init__('hybrid_inventory_detector')

        self.bridge = CvBridge()
        self.svm = cv2.ml.SVM_load(str(MODEL))

        self.last_frame = 0.0
        self.last_log = 0.0

        self.image_pub = self.create_publisher(
            Image,
            '/inventory/hybrid_annotated_image',
            qos_profile_sensor_data
        )

        self.detection_pub = self.create_publisher(
            String,
            '/inventory/hybrid_detections',
            10
        )

        self.create_subscription(
            Image,
            '/inventory_camera/image',
            self.process_image,
            qos_profile_sensor_data
        )

        self.get_logger().info(
            'Hybrid HOG-SVM-ArUco perception started'
        )


    def process_image(self, msg):

        now = time.monotonic()

        # Limit processing to approximately 5 Hz
        if now - self.last_frame < 0.2:
            return

        self.last_frame = now

        start = time.perf_counter()

        image = self.bridge.imgmsg_to_cv2(
            msg, desired_encoding='bgr8'
        )

        gray = cv2.cvtColor(
            image, cv2.COLOR_BGR2GRAY
        )

        baseline = read_aruco(gray)

        candidates = select_regions(
            gray, self.svm
        )

        detections = decode_regions(
            gray, candidates, baseline
        )

        output = image.copy()

        # Yellow: proposed label regions
        for x, y, w, h in candidates:

            cv2.rectangle(
                output,
                (x, y),
                (x+w, y+h),
                (0, 255, 255),
                2
            )

        records = []

        # Green: verified component identities
        for detection in detections:

            marker_id = detection['marker_id']

            if marker_id not in COMPONENTS:
                continue

            points = np.array(
                detection['corners']
            )

            u, v = points.mean(axis=0)

            polygon = points.astype(np.int32)

            cv2.polylines(
                output, [polygon], True,
                (0, 255, 0), 2
            )

            x, y, _, _ = marker_box(detection)

            source = (
                'DIRECT'
                if any(
                    d['marker_id'] == marker_id
                    and iou(
                        marker_box(d),
                        marker_box(detection)
                    ) >= 0.5
                    for d in baseline
                )
                else 'ML-ASSISTED'
            )

            cv2.putText(
                output,
                f'{COMPONENTS[marker_id]} {source}',
                (x, max(15, y-8)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.4,
                (0, 255, 0),
                1
            )

            records.append({
                'marker_id': marker_id,
                'component': COMPONENTS[marker_id],
                'u': int(round(float(u))),
                'v': int(round(float(v))),
                'source': source
            })

        elapsed = (
            time.perf_counter() - start
        ) * 1000

        cv2.putText(
            output,
            f'ML regions: {len(candidates)} | '
            f'Verified: {len(records)}',
            (10, 25),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5, (255, 255, 255), 1
        )

        cv2.putText(
            output,
            f'Processing: {elapsed:.1f} ms',
            (10, 48),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5, (255, 255, 255), 1
        )

        annotated = self.bridge.cv2_to_imgmsg(
            output, encoding='bgr8'
        )

        annotated.header = msg.header

        self.image_pub.publish(annotated)

        result = String()

        result.data = json.dumps({
            'stamp': {
                'sec': msg.header.stamp.sec,
                'nanosec': msg.header.stamp.nanosec
            },
            'frame_id': msg.header.frame_id,
            'detections': records,
            'ml_candidate_count': len(candidates),
            'processing_ms': round(elapsed, 2)
        })

        self.detection_pub.publish(result)

        if now - self.last_log >= 2.0:

            self.last_log = now

            self.get_logger().info(result.data)


def main():

    rclpy.init()

    node = HybridDetector()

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
