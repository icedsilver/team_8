#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32MultiArray
from twolink_msgs.msg import CMD, XYpos

from ik_module import Planar2DOFIK


class ControlNode(Node):
    """조인트 1-2 동시 연동 시선 고정 + 속도 스무딩 + 안쪽 특이점 자세 유지 예외처리 제어 노드"""

    def __init__(self):
        super().__init__('control_node')

        l1 = float(self.declare_parameter('l1', 0.143).value)
        l2 = float(self.declare_parameter('l2', 0.102).value)
        self.ik = Planar2DOFIK(L1=l1, L2=l2, margin=0.002)

        # 카메라와 마커 유지 거리: 20 cm (0.20 m)
        self.desired_z = float(self.declare_parameter('desired_z', 0.20).value)

        # 고정 튜닝 파라미터
        self.kp_dist = float(self.declare_parameter('kp_dist', 0.80).value)
        self.kp_lateral = float(self.declare_parameter('kp_lateral', 0.80).value)
        self.filter_alpha = float(self.declare_parameter('filter_alpha', 0.25).value)
        self.max_step_rad = float(self.declare_parameter('max_step_rad', 0.14).value)
        self.min_step_rad = float(self.declare_parameter('min_step_rad', 0.002).value)
        self.deadband_m = float(self.declare_parameter('deadband_m', 0.003).value)
        self.control_rate = float(self.declare_parameter('control_rate', 30.0).value)
        self.marker_timeout = float(self.declare_parameter('marker_timeout', 0.4).value)

        # 버벅거림 완화용 z축 별도 필터 및 조인트 출력 속도 스무딩 파라미터
        self.filter_alpha_z = float(self.declare_parameter('filter_alpha_z', 0.16).value)
        self.vel_alpha = float(self.declare_parameter('vel_alpha', 0.35).value)

        # 동시 연동 제어 및 특이점 예외처리 파라미터
        self.dls_lambda_dist = float(self.declare_parameter('dls_lambda_dist', 0.025).value)
        self.gaze_feedback_scale = float(self.declare_parameter('gaze_feedback_scale', 1.6).value)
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
        self.get_logger().info(
            f'ControlNode ready (Coupled J1-J2 + Velocity Smoothing, '
            f'desired_z={self.desired_z:.2f}m, kp=({self.kp_dist:.2f}, {self.kp_lateral:.2f}), '
            f'vel_alpha={self.vel_alpha:.2f})'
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
        """데드밴드 경계에서 0 ↔ 값 점프 없이 연속적으로 출발"""
        if abs(err) <= self.deadband_m:
            return 0.0
        return err - math.copysign(self.deadband_m, err)

    def _soft_gain(self, err: float, kp: float) -> float:
        scale = min(1.0, abs(err) / 0.08)
        effective_kp = kp * (0.35 + 0.65 * scale)
        return effective_kp * err

    def _scale_joint_step(self, dq1: float, dq2: float) -> tuple[float, float]:
        """조인트 1-2 연동 비율을 유지한 채 max_step_rad 이내로 동시 스케일링"""
        max_mag = max(abs(dq1), abs(dq2))
        if max_mag < 1e-5:
            return 0.0, 0.0
        if max_mag > self.max_step_rad:
            scale = self.max_step_rad / max_mag
            return dq1 * scale, dq2 * scale
        return dq1, dq2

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

            self.prev_step1 = 0.0
            self.prev_step2 = 0.0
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

        # 마커가 없으면 속도 초기화 후 현재 자세 유지
        if not marker_valid:
            self.prev_step1 = 0.0
            self.prev_step2 = 0.0
            self.target_x, self.target_y = fk_x, fk_y
            self._publish_cmd()
            return

        # --- 조인트 1-2 동시 연동 비주얼 서보잉 ---
        err_dist = self._soft_deadband(self.filt_z - self.desired_z)
        err_lat = self._soft_deadband(self.filt_x)

        delta_radial = self.forward_sign * self._soft_gain(err_dist, self.kp_dist) * dt
        delta_tangential = self.left_sign * self._soft_gain(err_lat, self.kp_lateral) * dt

        # 1) 거리 유지용 조인트 1 회전량 계산 (v_fwd = L1 * sin(q2) * dq1)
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

        # 2) 조인트 2 동시 보상 (피드포워드 시선 고정 + 잔여 좌우 중앙정렬 피드백)
        z_eff = max(0.08, self.filt_z)
        lever = self.ik.L2 + z_eff
        comp_ratio = 1.0 + (self.ik.L1 * cos_q2) / lever

        dq2_ff = -comp_ratio * dq1_raw
        dq2_fb = (self.gaze_feedback_scale * delta_tangential) / lever
        dq2_raw = dq2_ff + dq2_fb

        # 3) 비율 유지 스텝 제한 + 두 관절 동일 계수 속도 스무딩 (동시성 비율 유지)
        raw_step1, raw_step2 = self._scale_joint_step(dq1_raw, dq2_raw)
        va = max(0.10, min(1.0, self.vel_alpha))
        step1 = va * raw_step1 + (1.0 - va) * self.prev_step1
        step2 = va * raw_step2 + (1.0 - va) * self.prev_step2

        if raw_step1 == 0.0 and abs(step1) < 1e-5:
            step1 = 0.0
        if raw_step2 == 0.0 and abs(step2) < 1e-5:
            step2 = 0.0

        self.prev_step1, self.prev_step2 = step1, step2
        self.q1_cmd += step1
        self.q2_cmd += step2

        # CMD의 xdes, ydes를 실제 명령각 FK와 동기화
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
