#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32MultiArray
from twolink_msgs.msg import CMD, XYpos

from ik_module import Planar2DOFIK, wrap_to_pi


class ControlNode(Node):
    """관성 지연 동기화 동시 연동 + 가속도 제한 + 안쪽 특이점 자세 유지 예외처리 제어 노드"""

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
        self.max_step_rad = float(self.declare_parameter('max_step_rad', 0.15).value)
        self.min_step_rad = float(self.declare_parameter('min_step_rad', 0.002).value)
        self.deadband_m = float(self.declare_parameter('deadband_m', 0.003).value)
        self.control_rate = float(self.declare_parameter('control_rate', 30.0).value)
        self.marker_timeout = float(self.declare_parameter('marker_timeout', 0.4).value)

        # 조인트 2 끊김 완화 파라미터 (관성 지연 동기화 + 가속도 제한 + 선행 제한)
        self.filter_alpha_z = float(self.declare_parameter('filter_alpha_z', 0.16).value)
        self.vel_alpha = float(self.declare_parameter('vel_alpha', 0.30).value)
        self.j1_lag_alpha = float(self.declare_parameter('j1_lag_alpha', 0.22).value)
        self.ff_gain = float(self.declare_parameter('ff_gain', 0.78).value)
        self.max_accel_rad = float(self.declare_parameter('max_accel_rad', 0.012).value)
        self.max_cmd_lead_rad = float(self.declare_parameter('max_cmd_lead_rad', 0.18).value)

        # 동시 연동 제어 및 특이점 예외처리 파라미터
        self.dls_lambda_dist = float(self.declare_parameter('dls_lambda_dist', 0.025).value)
        self.gaze_feedback_scale = float(self.declare_parameter('gaze_feedback_scale', 1.0).value)
        self.inner_sin_thresh = float(self.declare_parameter('inner_sin_thresh', 0.35).value)
        self.outer_sin_guard = float(self.declare_parameter('outer_sin_guard', 0.08).value)
        self.hold_log_period = float(self.declare_parameter('hold_log_period', 0.5).value)

        self.forward_sign = float(self.declare_parameter('forward_sign', 1.0).value)
        self.left_sign = float(self.declare_parameter('left_sign', -1.0).value)

        self.state_received = False
        self.q1_curr = 0.0
        self.q2_curr = 0.0
        self.q1_cmd = None
        self.q2_cmd = None
        self.prev_step1 = 0.0
        self.prev_step2 = 0.0
        self.step1_lagged = 0.0
        self.target_x = 0.15
        self.target_y = 0.0

        self.marker_detected = False
        self.last_marker_time = None
        self.has_filtered_pose = False
        self.filt_x = 0.0
        self.filt_z = self.desired_z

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
        self.get_logger().info(
            f'ControlNode ready (Lag-Synced J1-J2, ff_gain={self.ff_gain:.2f}, '
            f'j1_lag={self.j1_lag_alpha:.2f}, max_accel={self.max_accel_rad:.3f})'
        )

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
            self.target_x, self.target_y = x_fk, y_fk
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
            ax = max(0.05, min(1.0, self.filter_alpha))
            az = max(0.05, min(1.0, self.filter_alpha_z))
            self.filt_x = ax * x_val + (1.0 - ax) * self.filt_x
            self.filt_z = az * z_val + (1.0 - az) * self.filt_z

        self.last_marker_time = self.get_clock().now()

    def _is_marker_valid(self) -> bool:
        if not self.marker_detected or self.last_marker_time is None:
            return False
        elapsed_sec = (self.get_clock().now() - self.last_marker_time).nanoseconds * 1e-9
        return elapsed_sec <= self.marker_timeout

    def _soft_deadband(self, err: float) -> float:
        if abs(err) <= self.deadband_m:
            return 0.0
        return err - math.copysign(self.deadband_m, err)

    def _soft_gain(self, err: float, kp: float) -> float:
        scale = min(1.0, abs(err) / 0.08)
        effective_kp = kp * (0.35 + 0.65 * scale)
        return effective_kp * err

    def _smooth_and_limit(self, raw_step: float, prev_step: float) -> float:
        """최대 속도 + 저역통과 스무딩 + 가속도(변화율) 제한"""
        clamped = max(-self.max_step_rad, min(self.max_step_rad, raw_step))
        va = max(0.10, min(1.0, self.vel_alpha))
        filtered = va * clamped + (1.0 - va) * prev_step

        delta = filtered - prev_step
        if abs(delta) > self.max_accel_rad:
            filtered = prev_step + math.copysign(self.max_accel_rad, delta)

        if raw_step == 0.0 and abs(filtered) < 1e-5:
            return 0.0
        return filtered

    def _apply_lead_guard(self, step: float, cmd: float, curr: float) -> float:
        """명령각이 실제 모터각보다 과도하게 앞서 나가는 현상(Wind-up) 억제"""
        lead = wrap_to_pi(cmd - curr)
        if lead * step <= 0.0:
            return step
        half_limit = 0.5 * self.max_cmd_lead_rad
        if abs(lead) <= half_limit:
            return step
        scale = max(0.0, 1.0 - (abs(lead) - half_limit) / max(1e-4, half_limit))
        return step * scale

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

    def _reset_motion_state(self):
        self.prev_step1 = 0.0
        self.prev_step2 = 0.0
        self.step1_lagged = 0.0

    def control_loop(self):
        if not self.state_received or self.q1_cmd is None or self.q2_cmd is None:
            return

        dt = 1.0 / self.control_rate
        marker_valid = self._is_marker_valid()

        sin_q2 = math.sin(self.q2_cmd)
        cos_q2 = math.cos(self.q2_cmd)
        is_inner_singularity = (cos_q2 < 0.0) and (abs(sin_q2) < self.inner_sin_thresh)
        fk_x, fk_y, phi_cmd = self.ik.forward_kinematics(self.q1_cmd, self.q2_cmd)

        # --- 안쪽 특이점 + 유지거리 내 진입 시 자세 유지 예외처리 ---
        prev_hold = self.in_singularity_hold
        if marker_valid and is_inner_singularity:
            if not self.in_singularity_hold:
                if self.filt_z < (self.desired_z - self.deadband_m):
                    self.in_singularity_hold = True
            else:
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

            self._reset_motion_state()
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

        if not marker_valid:
            self._reset_motion_state()
            self.target_x, self.target_y = fk_x, fk_y
            self._publish_cmd()
            return

        # --- 관성 지연 동기화 동시 연동 비주얼 서보잉 ---
        err_dist = self._soft_deadband(self.filt_z - self.desired_z)
        err_lat = self._soft_deadband(self.filt_x)

        delta_radial = self.forward_sign * self._soft_gain(err_dist, self.kp_dist) * dt
        delta_tangential = self.left_sign * self._soft_gain(err_lat, self.kp_lateral) * dt

        # 1) 조인트 1 거리 유지 스텝 계산 + 선행 제한 + 스무딩/가속도 제한
        is_outer_near = (cos_q2 > 0.0) and (abs(sin_q2) < self.outer_sin_guard)
        if is_outer_near and delta_radial > 0.0:
            dq1_raw = 0.0
        else:
            if is_outer_near and delta_radial < 0.0:
                sin_eff = math.copysign(
                    self.outer_sin_guard, sin_q2 if abs(sin_q2) > 1e-4 else 1.0
                )
            else:
                sin_eff = sin_q2

            j_dist = self.ik.L1 * sin_eff
            dq1_raw = (j_dist / (j_dist * j_dist + self.dls_lambda_dist ** 2)) * delta_radial

        dq1_guarded = self._apply_lead_guard(dq1_raw, self.q1_cmd, self.q1_curr)
        step1 = self._smooth_and_limit(dq1_guarded, self.prev_step1)

        # 2) 조인트 1 물리 관성 지연을 모사한 값으로 조인트 2 피드포워드 산출
        la = max(0.05, min(1.0, self.j1_lag_alpha))
        self.step1_lagged = la * step1 + (1.0 - la) * self.step1_lagged

        z_eff = max(0.08, self.filt_z)
        lever = self.ik.L2 + z_eff
        comp_ratio = 1.0 + (self.ik.L1 * cos_q2) / lever

        dq2_ff = -self.ff_gain * comp_ratio * self.step1_lagged
        dq2_fb = (self.gaze_feedback_scale * delta_tangential) / lever
        dq2_raw = dq2_ff + dq2_fb

        step2 = self._smooth_and_limit(dq2_raw, self.prev_step2)

        self.prev_step1 = step1
        self.prev_step2 = step2
        self.q1_cmd += step1
        self.q2_cmd += step2

        new_x, new_y, _ = self.ik.forward_kinematics(self.q1_cmd, self.q2_cmd)
        self.target_x, self.target_y = new_x, new_y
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
