#!/usr/bin/env python3
"""Publish production skid-steer wheel odometry from the four raw motor streams.

The node intentionally contains the small, verified physical reconstruction
used by the calibration replay.  It never subscribes to recorded ``/odom``.
Each output uses the incoming JointState header timestamp and the latest
sample from the other motor channels, matching the deployed odometry node's
latest-sample behavior.  Non-increasing output timestamps are rejected.
"""

from __future__ import annotations

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState


TOPICS = {
    "right0": "/device1/get_joint_state",
    "right1": "/device3/get_joint_state",
    "left0": "/device4/get_joint_state",
    "left1": "/device6/get_joint_state",
}

# Production locomotion parameters.  Keep these values in sync with the
# verified Skid model and the calibration report; they are not fitted online.
WHEEL_RADIUS_M = 0.145
INNER_WHEEL_WIDTH_M = 0.2125
WHEEL_CENTER_MASS_DISTANCE_M = 0.171
PLANETARY_GEAR_REDUCTION = 111.0
WHEEL_REDUCTION = 1.9230769236
RPM_TO_RAD_S = 0.10471975512


class CorrectedWheelOdometry(Node):
    def __init__(self) -> None:
        super().__init__("corrected_wheel_odometry")
        self.declare_parameter("output_topic", "/corrected_wheel/odom")
        self.declare_parameter("frame_id", "chassis_init")
        self.declare_parameter("child_frame_id", "wheel_odom")
        self.declare_parameter("vx_variance", 0.01)
        self.declare_parameter("vy_variance", 1.0)
        self.declare_parameter("wz_variance", 0.1)

        output_topic = self.get_parameter("output_topic").value
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.child_frame_id = str(self.get_parameter("child_frame_id").value)
        self.vx_variance = float(self.get_parameter("vx_variance").value)
        self.vy_variance = float(self.get_parameter("vy_variance").value)
        self.wz_variance = float(self.get_parameter("wz_variance").value)
        self.publisher = self.create_publisher(Odometry, output_topic, 10)
        self.latest = {key: 0.0 for key in TOPICS}
        self.last_stamp_ns: int | None = None
        self.pose_stamp_ns: int | None = None
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.accepted = 0
        self.rejected = 0

        for key, topic in TOPICS.items():
            self.create_subscription(
                JointState,
                topic,
                lambda msg, channel=key: self._joint_state_callback(channel, msg),
                50,
            )
        self.get_logger().info(
            "corrected skid replay active: radius=%.9f m, gear=%.9f*%.9f, "
            "left=(%s,%s), right=(%s,%s)"
            % (
                WHEEL_RADIUS_M,
                PLANETARY_GEAR_REDUCTION,
                WHEEL_REDUCTION,
                TOPICS["left0"],
                TOPICS["left1"],
                TOPICS["right0"],
                TOPICS["right1"],
            )
        )

    @staticmethod
    def _stamp_ns(msg: JointState) -> int:
        return int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)

    def _joint_state_callback(self, channel: str, msg: JointState) -> None:
        stamp_ns = self._stamp_ns(msg)
        if stamp_ns <= 0 or not msg.velocity or not math.isfinite(float(msg.velocity[0])):
            self.rejected += 1
            return
        if self.last_stamp_ns is not None and stamp_ns <= self.last_stamp_ns:
            self.rejected += 1
            return
        self.latest[channel] = float(msg.velocity[0])
        self.last_stamp_ns = stamp_ns
        self._publish(stamp_ns)

    def _wheel_velocity(self) -> tuple[float, float]:
        # Match the verified production semantics: convert motor rpm through
        # both reductions, reverse the right side, then select the smallest
        # magnitude wheel on each side to avoid a single outlier.
        gain = RPM_TO_RAD_S / (PLANETARY_GEAR_REDUCTION * WHEEL_REDUCTION)
        left_rpm = min((self.latest["left0"], self.latest["left1"]), key=abs)
        right_rpm = min((self.latest["right0"], self.latest["right1"]), key=abs)
        left = left_rpm * gain
        right = -right_rpm * gain
        coefficient = WHEEL_CENTER_MASS_DISTANCE_M / (
            2.0 * (INNER_WHEEL_WIDTH_M**2 + WHEEL_CENTER_MASS_DISTANCE_M**2)
        )
        vx = WHEEL_RADIUS_M * 0.5 * (right + left)
        wz = WHEEL_RADIUS_M * coefficient * (right - left)
        return vx, wz

    def _integrate(self, stamp_ns: int, vx: float, wz: float) -> None:
        if self.pose_stamp_ns is None:
            self.pose_stamp_ns = stamp_ns
            return
        dt = (stamp_ns - self.pose_stamp_ns) * 1e-9
        if dt <= 0.0 or not math.isfinite(dt):
            return
        dtheta = wz * dt
        if abs(dtheta) < 1e-9:
            local_x = vx * dt
            local_y = 0.0
        else:
            local_x = vx * math.sin(dtheta) / wz
            local_y = vx * (1.0 - math.cos(dtheta)) / wz
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += c * local_x - s * local_y
        self.y += s * local_x + c * local_y
        self.yaw = math.atan2(math.sin(self.yaw + dtheta), math.cos(self.yaw + dtheta))
        self.pose_stamp_ns = stamp_ns

    def _publish(self, stamp_ns: int) -> None:
        vx, wz = self._wheel_velocity()
        self._integrate(stamp_ns, vx, wz)
        message = Odometry()
        message.header.stamp.sec = stamp_ns // 1_000_000_000
        message.header.stamp.nanosec = stamp_ns % 1_000_000_000
        message.header.frame_id = self.frame_id
        message.child_frame_id = self.child_frame_id
        message.pose.pose.position.x = self.x
        message.pose.pose.position.y = self.y
        message.pose.pose.orientation.z = math.sin(self.yaw * 0.5)
        message.pose.pose.orientation.w = math.cos(self.yaw * 0.5)
        message.twist.twist.linear.x = vx
        message.twist.twist.linear.y = 0.0
        message.twist.twist.angular.z = wz
        message.twist.covariance[0] = self.vx_variance
        message.twist.covariance[7] = self.vy_variance
        message.twist.covariance[35] = self.wz_variance
        self.publisher.publish(message)
        self.accepted += 1


def main() -> None:
    rclpy.init()
    node = CorrectedWheelOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info("wheel replay stopped: accepted=%d rejected=%d" % (node.accepted, node.rejected))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
