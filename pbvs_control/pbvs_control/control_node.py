#!/usr/bin/env python3
import math
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32MultiArray
from twolink_msgs.msg import CMD, XYpos

from .ik_module import Planar2DOFIK, wrap_to_pi


class ControlNode(Node):
    """더 빠르고 부드러운 마커 추종을 위한 스무딩 + IK 제어 노드"""

    def __init__(self):
        super().__init__('control_node')

        l1 = float(self.declare_parameter('l1', 0.143).value)
        l2 = float(self.declare_parameter('l2', 0.102).value)
        self.ik = Planar2DOFIK(L1=l1, L2=l2, margin=0.002)

        # 카메라와 마커 유지 거리: 20 cm (0.20 m)
        self.desired_z = float(self.declare_parameter('desired_z', 0.20).value)

        # 빠른 추종 + 부드러운 감속/필터 파라미터
        self.kp_dist = float(self.declare_parameter('kp_dist', 0.70).value)
        self.kp_lateral = float(self.declare_parameter('kp_lateral', 0.70).value)
        self.filter_alpha = float(self.declare_parameter('filter_alpha', 0.25).value)
        self.max_step_rad = float(self.declare_parameter('max_step_rad', 0.08).value)
        self.min_step_rad = float(self.declare_parameter('min_step_rad', 0.002).value)
        self.deadband_m = float(self.declare_parameter('deadband_m', 0.006).value)
        self.control_rate = float(self.declare_parameter('control_rate', 30.0).value)
        self.marker_timeout = float(self.declare_parameter('marker_timeout', 0.4).value)

        self.forward_sign = float(self.declare_parameter('forward_sign', 1.0).value)
        self.left_sign = float(self.declare_parameter('left_sign', -1.0).value)

        self.state_received = False
        self.q1_curr = 0.0
        self.q2_curr = 0.0
        self.q1_cmd = None
        self.q2_cmd = None
        self.target_x = 0.15
        self.target_y = 0.0

        self.marker_detected = False
        self.last_marker_time = None
        self.has_filtered_pose = False
        self.filt_x = 0.0
        self.filt_z = self.desired_z

        self.state_sub = self.create_subscription(
            XYpos, 'robot_state', self.robot_state_callback, 10
        )
        self.marker_pose_sub = self.create_subscription(
            Float32MultiArray, '/aruco/marker_pose', self.marker_pose_callback, 10
        )
        self.marker_det_sub = self.create_subscription(
            Bool, '/aruco/detected', self.marker_detected_callback, 10
        )
        self.cmd_pub = self.create_publisher(CMD, 'des_value', 10)

        self.timer = self.create_timer(1.0 / self.control_rate, self.control_loop)

    def robot_state_callback(self, msg: XYpos):
        values = (msg.xpos, msg.ypos, msg.qpos1, msg.qpos2)
        if not all(math.isfinite(v) for v in values):
            return
        self.q1_curr = float(msg.qpos1)
        self.q2_curr = float(msg.qpos2)
        if not self.state_received:
            self.q1_cmd = self.q1_curr
            self.q2_cmd = self.q2_curr
            x_fk, y_fk, _ = self.ik.forward_kinematics(self.q1_curr, self.q2_curr)
            self.target_x, self.target_y, _ = self.ik.clamp_to_workspace(x_fk, y_fk)
            self.state_received = True

    def marker_detected_callback(self, msg: Bool):
        self.marker_detected = bool(msg.data)
        if not self.marker_detected:
            self.last_marker_time = None
            self.has_filtered_pose = False

    def marker_pose_callback(self, msg: Float32MultiArray):
        if len(msg.data) < 2:
            return
        x_val = float(msg.data[0])
        z_val = float(msg.data[1])
        if not (math.isfinite(x_val) and math.isfinite(z_val)):
            return

        if not self.has_filtered_pose:
            self.filt_x = x_val
            self.filt_z = z_val
            self.has_filtered_pose = True
        else:
            a = max(0.05, min(1.0, self.filter_alpha))
            self.filt_x = a * x_val + (1.0 - a) * self.filt_x
            self.filt_z = a * z_val + (1.0 - a) * self.filt_z

        self.last_marker_time = self.get_clock().now()

    def _is_marker_valid(self) -> bool:
        if not self.marker_detected or self.last_marker_time is None:
            return False
        elapsed_sec = (self.get_clock().now() - self.last_marker_time).nanoseconds * 1e-9
        return elapsed_sec <= self.marker_timeout

    def _soft_gain(self, err: float, kp: float) -> float:
        # 오차가 작을수록 완만하게 감속해 목표 근처 튐 방지
        scale = min(1.0, abs(err) / 0.08)
        effective_kp = kp * (0.35 + 0.65 * scale)
        return effective_kp * err

    def _smooth_step(self, current: float, target: float) -> float:
        diff = wrap_to_pi(target - current)
        if abs(diff) < 1e-4:
            return current
        # 잔여 각도가 작으면 부드럽게 감속, 크면 max_step_rad까지 추종
        adaptive_cap = min(self.max_step_rad, max(self.min_step_rad, 0.45 * abs(diff)))
        step = max(-adaptive_cap, min(adaptive_cap, diff))
        return wrap_to_pi(current + step)

    def control_loop(self):
        if not self.state_received or self.q1_cmd is None or self.q2_cmd is None:
            return

        dt = 1.0 / self.control_rate

        if self._is_marker_valid():
            err_dist = self.filt_z - self.desired_z
            err_lat = self.filt_x

            if abs(err_dist) < self.deadband_m:
                err_dist = 0.0
            if abs(err_lat) < self.deadband_m:
                err_lat = 0.0

            delta_radial = self.forward_sign * self._soft_gain(err_dist, self.kp_dist) * dt
            delta_tangential = self.left_sign * self._soft_gain(err_lat, self.kp_lateral) * dt

            _, _, phi = self.ik.forward_kinematics(self.q1_curr, self.q2_curr)
            dx = delta_radial * float(np.cos(phi)) - delta_tangential * float(np.sin(phi))
            dy = delta_radial * float(np.sin(phi)) + delta_tangential * float(np.cos(phi))

            self.target_x += dx
            self.target_y += dy
            self.target_x, self.target_y, _ = self.ik.clamp_to_workspace(
                self.target_x, self.target_y
            )

        q1_ik, q2_ik = self.ik.solve(
            self.target_x, self.target_y, self.q1_curr, self.q2_curr
        )

        self.q1_cmd = self._smooth_step(self.q1_cmd, q1_ik)
        self.q2_cmd = self._smooth_step(self.q2_cmd, q2_ik)

        msg = CMD()
        msg.xdes = float(self.target_x)
        msg.ydes = float(self.target_y)
        msg.q1des = float(self.q1_cmd)
        msg.q2des = float(self.q2_cmd)
        self.cmd_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ControlNode()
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
