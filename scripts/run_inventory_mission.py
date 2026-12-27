import argparse
import json
import math
import sqlite3
import time
import sys
from pathlib import Path
from collections import deque, defaultdict
from datetime import datetime, timezone

import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.utilities import remove_ros_args
from rclpy.qos import qos_profile_sensor_data

from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import String


ROOT = Path(__file__).resolve().parents[1]

# Inspection viewpoints: x, y, heading.
RACKS = {
    "rack_a": (-2.75, 0.75, math.pi / 2),
    "rack_b": (2.75, 0.75, math.pi / 2),
    "rack_c": (-2.75, -0.75, -math.pi / 2),
    "rack_d": (2.75, -0.75, -math.pi / 2)
}

RACK_CENTRES = {
    "rack_a": (-2.75, 2.02),
    "rack_b": (2.75, 2.02),
    "rack_c": (-2.75, -2.02),
    "rack_d": (2.75, -2.02)
}

INVENTORY = [
    (1, "MOTOR-001", "rack_a"),
    (2, "SENSOR-002", "rack_b"),
    (3, "ACTUATOR-003", "rack_c"),
    (4, "GEARBOX-004", "rack_d")
]


def stamp_ns(stamp):
    return stamp["sec"] * 1000000000 + stamp["nanosec"]


class InventoryMission(Node):

    def __init__(self):
        super().__init__('inventory_mission')

        self.client = ActionClient(
            self, NavigateToPose, '/navigate_to_pose'
        )

        self.observations = deque(maxlen=100)
        self.raw_observations = deque(maxlen=100)
        self.images = deque(maxlen=40)

        self.distance = 0.0
        self.last_position = None

        self.create_subscription(
            String, '/inventory/localized_detections',
            lambda msg: self.observations.append(json.loads(msg.data)),
            10
        )

        self.create_subscription(
            String, '/inventory/detections',
            lambda msg: self.raw_observations.append(json.loads(msg.data)),
            10
        )

        self.create_subscription(
            Odometry, '/odom', self.odom_callback,
            qos_profile_sensor_data
        )

        self.create_subscription(
            Image, '/inventory/annotated_image',
            self.image_callback, qos_profile_sensor_data
        )

        self.db = sqlite3.connect(ROOT / 'data/inventory.db')

        self.db.execute("""
            CREATE TABLE IF NOT EXISTS inventory (
                marker_id INTEGER PRIMARY KEY,
                component TEXT UNIQUE,
                expected_rack TEXT
            )
        """)

        self.db.executemany(
            "INSERT OR IGNORE INTO inventory VALUES (?, ?, ?)",
            INVENTORY
        )

        self.db.execute("""
            CREATE TABLE IF NOT EXISTS inspection_runs (
                id INTEGER PRIMARY KEY,
                created_at TEXT,
                component TEXT,
                expected_rack TEXT,
                actual_rack TEXT,
                status TEXT,
                details TEXT
            )
        """)

        self.db.commit()

    def odom_callback(self, msg):
        p = msg.pose.pose.position

        if self.last_position is not None:
            self.distance += math.hypot(
                p.x - self.last_position[0],
                p.y - self.last_position[1]
            )

        self.last_position = (p.x, p.y)

    def image_callback(self, msg):
        stamp = (
            msg.header.stamp.sec * 1000000000
            + msg.header.stamp.nanosec
        )
        self.images.append((stamp, msg))

    def navigate(self, x, y, yaw):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'

        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)

        future = self.client.send_goal_async(goal)

        rclpy.spin_until_future_complete(
            self, future, timeout_sec=15
        )

        if not future.done():
            return False

        handle = future.result()

        if not handle.accepted:
            return False

        result = handle.get_result_async()

        rclpy.spin_until_future_complete(
            self, result, timeout_sec=180
        )

        if not result.done():
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(
                self, cancel, timeout_sec=10
            )
            return False

        return (
            result.result().status
            == GoalStatus.STATUS_SUCCEEDED
        )

    def identify_rack(self, detection):
        distances = {
            rack: math.hypot(
                detection["map_x"] - xy[0],
                detection["map_y"] - xy[1]
            )
            for rack, xy in RACK_CENTRES.items()
        }

        nearest = min(distances, key=distances.get)

        return nearest if distances[nearest] <= 0.65 else None

    def inspect(self, marker_id):
        self.observations.clear()
        self.raw_observations.clear()

        start_stamp = self.get_clock().now().nanoseconds
        deadline = time.monotonic() + 20

        confirmations = defaultdict(set)
        raw_frames = set()
        raw_target = False

        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.25)

            while self.raw_observations:
                frame = self.raw_observations.popleft()
                stamp = stamp_ns(frame["stamp"])

                if stamp < start_stamp:
                    continue

                raw_frames.add(stamp)

                if any(
                    d["marker_id"] == marker_id
                    for d in frame["detections"]
                ):
                    raw_target = True

            while self.observations:
                frame = self.observations.popleft()
                stamp = stamp_ns(frame["stamp"])

                if stamp < start_stamp:
                    continue

                for detection in frame["detections"]:
                    if detection["marker_id"] != marker_id:
                        continue

                    rack = self.identify_rack(detection)

                    if rack is None:
                        continue

                    confirmations[rack].add(stamp)

                    if len(confirmations[rack]) >= 3:
                        return "FOUND", rack, detection, stamp

        if len(raw_frames) < 3:
            return "PERCEPTION_UNAVAILABLE", None, None, None

        if raw_target:
            return "LOCALIZATION_UNCONFIRMED", None, None, None

        return "NOT_OBSERVED", None, None, None

    def save_evidence(self, component, stamp):
        if not self.images:
            return None

        image_stamp, msg = min(
            self.images,
            key=lambda item: abs(item[0] - stamp)
        )

        if abs(image_stamp - stamp) > 100000000:
            return None

        image = np.ndarray(
            (msg.height, msg.width, 3),
            dtype=np.uint8,
            buffer=bytes(msg.data),
            strides=(msg.step, 3, 1)
        )

        if msg.encoding == 'rgb8':
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        elif msg.encoding != 'bgr8':
            return None

        path = ROOT / 'reports/evidence' / (
            f"{component}_{time.time_ns()}.png"
        )

        if cv2.imwrite(str(path), image):
            return str(path.relative_to(ROOT))

        return None

    def run(self, component, strategy):
        record = self.db.execute(
            "SELECT marker_id, expected_rack FROM inventory "
            "WHERE component = ?", (component,)
        ).fetchone()

        if record is None:
            print("Unknown component:", component)
            return

        marker_id, expected = record

        if not self.client.wait_for_server(timeout_sec=20):
            print("Nav2 action server unavailable.")
            return

        remaining = list(RACKS)
        visited = []
        current = expected if strategy == "targeted" else remaining[0]

        status = "NOT_OBSERVED"
        actual = None
        detection = None
        evidence = None

        start = time.monotonic()

        print("\nREQUEST:", component)
        print("EXPECTED RACK:", expected)

        while remaining:
            remaining.remove(current)
            visited.append(current)

            print("\nNavigating to:", current, flush=True)

            if not self.navigate(*RACKS[current]):
                status = "NAVIGATION_FAILED"
                break

            print("Inspecting:", current, flush=True)

            state, actual, detection, stamp = self.inspect(marker_id)

            if state == "FOUND":
                status = (
                    "CORRECT_LOCATION"
                    if actual == expected
                    else "MISPLACED"
                )
                evidence = self.save_evidence(component, stamp)
                break

            print("Inspection result:", state, flush=True)

            if state != "NOT_OBSERVED":
                status = state
                break

            if remaining:
                if strategy == "systematic":
                    current = remaining[0]
                else:
                    x, y, _ = RACKS[current]

                    current = min(
                        remaining,
                        key=lambda r: math.hypot(
                            RACKS[r][0] - x,
                            RACKS[r][1] - y
                        )
                    )

        search_seconds = round(time.monotonic() - start, 2)
        search_distance = round(self.distance, 3)

        returned = False

        if status != "NAVIGATION_FAILED":
            print("\nReturning to centre...", flush=True)
            returned = self.navigate(0.0, 0.0, 0.0)

        report = {
            "component": component,
            "expected_rack": expected,
            "actual_rack": actual,
            "status": status,
            "strategy": strategy,
            "visited_racks": visited,
            "search_seconds": search_seconds,
            "search_distance_m": search_distance,
            "total_distance_m": round(self.distance, 3),
            "returned_home": returned,
            "detection": detection,
            "evidence": evidence
        }

        self.db.execute("""
            INSERT INTO inspection_runs
            (created_at, component, expected_rack,
             actual_rack, status, details)
            VALUES (?, ?, ?, ?, ?, ?)
        """, (
            datetime.now(timezone.utc).isoformat(),
            component, expected, actual,
            status, json.dumps(report)
        ))

        self.db.commit()

        print("\n===== INVENTORY MISSION REPORT =====")
        print(json.dumps(report, indent=2))
        print("\nResult saved to data/inventory.db")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("component")
    parser.add_argument(
        "--strategy",
        choices=["targeted", "systematic"],
        default="targeted"
    )
    args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])

    rclpy.init()
    node = InventoryMission()

    try:
        node.run(args.component, args.strategy)
    finally:
        node.db.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
