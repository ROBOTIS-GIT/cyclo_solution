#!/usr/bin/env python3
"""Left wrist check that the saved cup is still there before the release. Publishes only."""

from collections import deque

import numpy as np
import rclpy
from cv_bridge import CvBridge
from demo_1f.msg import CupObservation
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from wrist_cup_geometry import check_rim, rim_state, rotation_matrix


class WristCupCheck(Node):
    def __init__(self):
        super().__init__("wrist_cup_check")
        self.frame = self.declare_parameter("planning_frame", "base_link").value
        self.tcp_frame = self.declare_parameter("tcp_frame", "gripper_l_tcp").value
        self.cup_height = self.declare_parameter("cup_height", 0.135).value
        self.r_top = self.declare_parameter("cup_top_radius", 0.0425).value
        self.r_bot = self.declare_parameter("cup_bottom_radius", 0.0375).value
        # Work only while the TCP is near the saved rim.
        self.near_xy = self.declare_parameter("near_xy_m", 0.10).value
        self.near_above = self.declare_parameter("near_above_m", 0.20).value
        self.step = self.declare_parameter("pixel_step", 2).value
        self.tol = self.declare_parameter("depth_tolerance_m", 0.010).value
        self.band = self.declare_parameter("rim_band_m", [-0.020, 0.010]).value
        self.annulus = self.declare_parameter("rim_annulus_m", [0.0355, 0.0445]).value
        self.span = self.declare_parameter("search_span_m", 0.035).value
        self.ring_depth = self.declare_parameter("ring_depth_m", 0.02).value
        self.min_match = self.declare_parameter("min_ring_match", 30).value
        self.max_farther = self.declare_parameter("max_farther_ratio", 0.2).value
        # Not FOUND with this many farther pixels (and farther >= match): ABSENT, else UNCLEAR.
        self.absent_min_farther = self.declare_parameter("absent_min_farther", 20).value
        self.period = self.declare_parameter("period", 0.1).value
        if not (
            0.05 <= self.cup_height <= 0.4
            and 0 < self.r_bot <= self.r_top
            and self.near_xy > 0
            and self.near_above > 0
            and 1 <= self.step <= 8
            and len(self.band) == 2
            and self.band[0] < self.band[1]
            and len(self.annulus) == 2
            and 0 < self.annulus[0] < self.annulus[1]
            and 0 < self.span <= 0.1
            and 0 < self.ring_depth < self.cup_height
            and 0 <= self.max_farther <= 1
            and self.absent_min_farther >= 1
        ):
            raise ValueError("Invalid wrist cup check parameters")
        self.bridge = CvBridge()
        self.info = None
        self.saved = None
        self.pending = deque(maxlen=8)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.observations = self.create_publisher(
            CupObservation, "/perception/wrist_cup_check", 5
        )
        self.status = self.create_publisher(String, "/wrist_cup_check/status", 1)
        topic = self.declare_parameter(
            "depth_topic", "/camera_left/camera_left/depth/image_rect_raw"
        ).value
        info_topic = self.declare_parameter(
            "info_topic", "/camera_left/camera_left/depth/camera_info"
        ).value
        self.create_subscription(
            Image, topic, self.image, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        )
        self.create_subscription(CameraInfo, info_topic, self.camera_info, qos_profile_sensor_data)
        self.create_subscription(CupObservation, "/perception/wrist_cup", self.saved_cup, 5)
        self.create_timer(self.period, self.process)

    def camera_info(self, message):
        self.info = message

    def image(self, message):
        self.pending.append(message)

    def saved_cup(self, message):
        # Latest valid initial-pose cup; body_position z is the cup middle.
        if message.source == "wrist_left_init" and message.valid:
            self.saved = message

    def saved_rim(self):
        b = self.saved.body_position
        return np.array([b.x, b.y, b.z + self.cup_height / 2])

    def lookup(self, source, stamp):
        transform = self.buffer.lookup_transform(self.frame, source, stamp)
        q, t = transform.transform.rotation, transform.transform.translation
        return rotation_matrix([q.x, q.y, q.z, q.w]), np.array([t.x, t.y, t.z])

    def process(self):
        if self.saved is None or self.info is None:
            return
        # Newest frame whose capture-time TF has arrived; TF often trails the image.
        message = None
        now = self.get_clock().now()
        for candidate in reversed(self.pending):
            stamp = rclpy.time.Time.from_msg(candidate.header.stamp)
            age = (now - stamp).nanoseconds / 1e9
            if age < -0.1 or age > 0.5:
                continue
            if self.buffer.can_transform(
                self.frame, candidate.header.frame_id, stamp
            ) and self.buffer.can_transform(self.frame, self.tcp_frame, stamp):
                message = candidate
                break
        if message is None:
            return
        self.pending.clear()
        stamp = rclpy.time.Time.from_msg(message.header.stamp)
        rim = self.saved_rim()
        _, tcp = self.lookup(self.tcp_frame, stamp)
        if not (
            np.hypot(tcp[0] - rim[0], tcp[1] - rim[1]) < self.near_xy
            and tcp[2] - rim[2] < self.near_above
        ):
            return  # Skip frames away from the cup to save CPU.
        info = self.info
        if (
            info.header.frame_id != message.header.frame_id
            or (info.height, info.width) != (message.height, message.width)
            or info.k[0] <= 0
            or info.k[4] <= 0
        ):
            self.status.publish(String(data="CAMERA_INFO_INVALID"))
            return
        if message.encoding.lower() not in ("16uc1", "32fc1"):
            self.status.publish(String(data="DEPTH_INVALID: numeric 16UC1/32FC1 depth required"))
            return
        depth = self.bridge.imgmsg_to_cv2(message).astype(np.float32)
        if message.encoding.lower() == "16uc1":
            depth *= 0.001
        rotation, origin = self.lookup(message.header.frame_id, stamp)
        result = check_rim(
            depth,
            (info.k[0], info.k[4], info.k[2], info.k[5]),
            rotation,
            origin,
            rim,
            step=self.step,
            tol=self.tol,
            band=self.band,
            annulus=self.annulus,
            span=self.span,
            ring_depth=self.ring_depth,
            height=self.cup_height,
            r_top=self.r_top,
            r_bot=self.r_bot,
        )
        self.publish(message, rim, result)

    def publish(self, message, rim, result):
        state = rim_state(result, self.min_match, self.max_farther, self.absent_min_farther)
        match, nearer, farther = (
            result["ring_match"], result["ring_nearer"], result["ring_farther"]
        )
        dx, dy = result["offset_xy"] * 1000
        detail = (
            f"{state}: dx={dx:.1f}mm dy={dy:.1f}mm "
            f"votes={result['votes']} band={result['band_points']} "
            f"ring={match}/{nearer}/{farther}"
        )
        observation = CupObservation()
        observation.header = message.header
        observation.header.frame_id = self.frame
        observation.source = "wrist_left_check"
        observation.cup_id = self.saved.cup_id
        observation.observation_type = CupObservation.BODY
        observation.inner_radius = self.saved.inner_radius
        observation.position_error = self.saved.position_error
        # body_position is the found rim center at the saved rim height.
        x, y = result["found_center_xy"]
        observation.body_position.x = float(x)
        observation.body_position.y = float(y)
        observation.body_position.z = float(rim[2])
        observation.valid = state == "FOUND"
        observation.confidence = float(match / max(match + farther, 1))
        observation.detail = detail
        self.observations.publish(observation)
        self.status.publish(String(data=detail))


def main():
    rclpy.init()
    node = WristCupCheck()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
