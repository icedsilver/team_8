#!/usr/bin/env python3
import math
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32MultiArray
from twolink_msgs.msg import CMD, XYpos

from ik_module import Planar2DOFIK, wrap_to_pi


class ControlNode(Node):
    """고정 파라미터 + 안쪽 특이점 시선 보정 및 유지거리 내 자세 유지 예외처리 노드"""

    def __init__(self):
        super().__init__('control_node')

        l1 = float(self.declare_parameter('l1', 0.143).value)
        l2 = float(self.declare_parameter('l2', 0.102).value)
        self.ik = Planar2DOFIK(L1=l1, L2=l2, margin=0.002)

        # 카메라와 마커 유지 거리: 20 cm (0.20 m)
        self.desired_z = float(self.declare_parameter('desired_z', 0.20).value)

        # 사용자 고정 튜닝 파라미터
        self.kp_dist = float(self.declare_parameter('kp_dist', 0.80).value)
        self.kp_lateral = float(self.declare_parameter('kp_lateral', 0.80).value)
        self.filter_alpha = float(self.declare_parameter('filter_alpha', 0.25).value)
        self.max_step_rad = float(self.declare_parameter('max_step_rad', 0.10).value)
        self.min_step_rad = float(self.declare_parameter('min_step_rad', 0.002).value)
        self.deadband_m = float(self.declare_parameter('deadband_m', 0.003).value)
        self.control_rate = float(self.declare_parameter('control_rate', 30.0).value)
        self.marker_timeout = float(self.declare_parameter('marker_timeout', 0.4).value)

        # 안쪽 특이점 시선 보정 및 예외처리 로그 주기 파라미터
        self.inner_sin_thresh = float(self.declare_parameter('inner_sin_thresh', 0.35).value)
        self.kp_gaze = float(self.declare_parameter('kp_gaze', 2.2).value)
        self.unfold_gain = float(self.declare_parameter('unfold_gain', 1.2).value)
        self.hold_log_period = float(self.declare_parameter('hold_log_period', 0.5).value)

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

        # 안쪽 특이점 + 유지거리 내 자세 유지 예외처리 상태 플래그
        self.in_singularity_hold = False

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
        scale = min(1.0, abs(err) / 0.08)
        effective_kp = kp * (0.35 + 0.65 * scale)
        return effective_kp * err

    def _smooth_step(self, current: float, target: float) -> float:
        diff = wrap_to_pi(target - current)
        if abs(diff) < 1e-4:
            return current
        adaptive_cap = min(self.max_step_rad, max(self.min_step_rad, 0.45 * abs(diff)))
        step = max(-adaptive_cap, min(adaptive_cap, diff))
        return current + step

    def _format_hold_status(self, fk_x: float, fk_y: float, phi: float) -> str:
        r_cm = math.hypot(fk_x, fk_y) * 100.0
        z_cm = self.filt_z * 100.0
        des_z_cm = self.desired_z * 100.0
        x_cm = self.filt_x * 100.0
        q1_deg = math.degrees(self.q1_cmd)
        q2_deg = math.degrees(self.q2_cmd)
        phi_deg = math.degrees(phi)
        sin_q2_abs = abs(math.sin(self.q2_cmd))
        return (
            f'거리 z={z_cm:.1f}cm (유지기준 {des_z_cm:.1f}cm), 좌우 x={x_cm:+.1f}cm | '
            f'q1={q1_deg:.1f}deg({self.q1_cmd:.3f}rad), '
            f'q2={q2_deg:.1f}deg({self.q2_cmd:.3f}rad), '
            f'시선 phi={phi_deg:.1f}deg | '
            f'반경 r={r_cm:.1f}cm, |sin(q2)|={sin_q2_abs:.3f}'
        )

    def _publish_cmd(self):
        msg = CMD()
        msg.xdes = float(self.target_x)
        msg.ydes = float(self.target_y)
        msg.q1des = float(self.q1_cmd)
        msg.q2des = float(self.q2_cmd)
        self.cmd_pub.publish(msg)

    def control_loop(self):
        if not self.state_received or self.q1_cmd is None or self.q2_cmd is None:
            return

        dt = 1.0 / self.control_rate
        marker_valid = self._is_marker_valid()

        sin_q2 = math.sin(self.q2_cmd)
        cos_q2 = math.cos(self.q2_cmd)
        is_inner_singularity = (cos_q2 < 0.0) and (abs(sin_q2) < self.inner_sin_thresh)
        fk_x, fk_y, phi_cmd = self.ik.forward_kinematics(self.q1_cmd, self.q2_cmd)

        # --- 예외처리 상태 판별: 안쪽 특이점 + 유지거리 내 진입 시 자세 유지 ---
        prev_hold = self.in_singularity_hold
        if marker_valid and is_inner_singularity:
            if not self.in_singularity_hold:
                # 유지거리 안쪽(deadband 미만)으로 들어오면 자세 유지 진입
                if self.filt_z < (self.desired_z - self.deadband_m):
                    self.in_singularity_hold = True
            else:
                # 유지거리 이상(>= desired_z)으로 나가면 추종 재개
                if self.filt_z >= self.desired_z:
                    self.in_singularity_hold = False
        else:
            self.in_singularity_hold = False

        if self.in_singularity_hold:
            status_str = self._format_hold_status(fk_x, fk_y, phi_cmd)
            if not prev_hold:
                self.get_logger().warning(
                    f'[SINGULARITY HOLD 진입] 유지거리 내 특이점 예외처리로 자세 유지 시작 | {status_str}'
                )
            else:
                self.get_logger().warning(
                    f'[SINGULARITY HOLD 유지] {status_str}',
                    throttle_duration_sec=self.hold_log_period,
                )

            # 자세를 고정하고 복귀 시 Wind-up이 없도록 목표 좌표를 현재 FK와 동기화
            self.target_x, self.target_y = fk_x, fk_y
            self._publish_cmd()
            return

        if prev_hold and not self.in_singularity_hold:
            reason = (
                '유지거리 이상 복귀 → 추종 재개'
                if marker_valid
                else '마커 미검출 → 대기 전환'
            )
            status_str = self._format_hold_status(fk_x, fk_y, phi_cmd)
            self.get_logger().info(f'[SINGULARITY HOLD 해제] {reason} | {status_str}')

        # 마커가 없으면 현재 자세 그대로 유지
        if not marker_valid:
            self.target_x, self.target_y = fk_x, fk_y
            self._publish_cmd()
            return

        # --- 정상 추종 구간 ---
        err_dist = self.filt_z - self.desired_z
        err_lat = self.filt_x

        if abs(err_dist) < self.deadband_m:
            err_dist = 0.0
        if abs(err_lat) < self.deadband_m:
            err_lat = 0.0

        delta_radial = self.forward_sign * self._soft_gain(err_dist, self.kp_dist) * dt
        delta_tangential = self.left_sign * self._soft_gain(err_lat, self.kp_lateral) * dt

        dx = delta_radial * float(np.cos(phi_cmd)) - delta_tangential * float(np.sin(phi_cmd))
        dy = delta_radial * float(np.sin(phi_cmd)) + delta_tangential * float(np.cos(phi_cmd))

        cand_x = self.target_x + dx
        cand_y = self.target_y + dy
        if (
            (self.target_x * cand_x + self.target_y * cand_y) <= 0.0
            and math.hypot(cand_x, cand_y) < self.ik.r_min
        ):
            cand_x, cand_y = self.target_x, self.target_y

        self.target_x, self.target_y, _ = self.ik.clamp_to_workspace(cand_x, cand_y)

        # 1) 일반 구간 IK 해 계산
        q1_ik, q2_ik = self.ik.solve(
            self.target_x, self.target_y, self.q1_cmd, self.q2_cmd
        )
        dq1_ik = wrap_to_pi(q1_ik - self.q1_cmd)
        dq2_ik = wrap_to_pi(q2_ik - self.q2_cmd)

        # 2) 안쪽 특이점(유지거리 이상에서 탈출·좌우 정렬 시) 시선 보정 및 탈출 바이어스
        w = (1.0 - (abs(sin_q2) / self.inner_sin_thresh)) if is_inner_singularity else 0.0
        if w > 0.0 and max(abs(dq1_ik), abs(dq2_ik)) > 0.5:
            w = 1.0

        if w > 0.0:
            dphi_des = self.left_sign * self._soft_gain(err_lat, self.kp_gaze) * dt

            # 좌우 오차 또는 유지거리 밖 복귀(err_dist > 0) 시 팔이 펴지는 방향으로 유도
            escape_err = max(abs(err_lat), max(0.0, err_dist))
            if escape_err > 0.0:
                q2_wrapped = wrap_to_pi(self.q2_cmd)
                unfold_dir = -1.0 if q2_wrapped >= 0.0 else 1.0
                escape_scale = min(1.0, escape_err / 0.03)
                dq2_unfold = unfold_dir * self.unfold_gain * w * escape_scale * dt
            else:
                dq2_unfold = 0.0

            dq1_inner = dphi_des - dq2_unfold
            dq2_inner = dq2_unfold

            dq1_blend = (1.0 - w) * dq1_ik + w * dq1_inner
            dq2_blend = (1.0 - w) * dq2_ik + w * dq2_inner
        else:
            dq1_blend = dq1_ik
            dq2_blend = dq2_ik

        self.q1_cmd = self._smooth_step(self.q1_cmd, self.q1_cmd + dq1_blend)
        self.q2_cmd = self._smooth_step(self.q2_cmd, self.q2_cmd + dq2_blend)

        if w > 0.0:
            new_x, new_y, _ = self.ik.forward_kinematics(self.q1_cmd, self.q2_cmd)
            self.target_x, self.target_y, _ = self.ik.clamp_to_workspace(new_x, new_y)

        self._publish_cmd()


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
