#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import Bool, Float32MultiArray
from twolink_msgs.msg import CMD, XYpos

from ik_module import Planar2DOFIK, wrap_to_pi


class ControlNode(Node):
    """실시간 dt 보정 + 관성 지연 동기화 동시 연동 + 안쪽 특이점 자세 유지 제어 노드"""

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

        # 관성 지연 동기화 + 가속도 제한 + 피드백 지연 완화 파라미터
        self.filter_alpha_z = float(self.declare_parameter('filter_alpha_z', 0.16).value)
        self.vel_alpha = float(self.declare_parameter('vel_alpha', 0.30).value)
        self.j1_lag_alpha = float(self.declare_parameter('j1_lag_alpha', 0.22).value)
        self.ff_gain = float(self.declare_parameter('ff_gain', 0.78).value)
        self.max_accel_rad = float(self.declare_parameter('max_accel_rad', 0.012).value)
        self.max_cmd_lead_rad = float(self.declare_parameter('max_cmd_lead_rad', 0.32).value)

        # 동시 연동 제어 및 특이점 예외처리 파라미터
        self.dls_lambda_dist = float(self.declare_parameter('dls_lambda_dist', 0.025).value)
        self.gaze_feedback_scale = float(self.declare_parameter('gaze_feedback_scale', 1.0).value)
        self.inner_sin_thresh = float(self.declare_parameter('inner_sin_thresh', 0.35).value)
        self.outer_sin_guard = float(self.declare_parameter('outer_sin_guard', 0.08).value)
        self.hold_log_period = float(self.declare_parameter('hold_log_period', 0.5).value)

        self.forward_sign = float(self.declare_parameter('forward_sign', 1.0).value)
        self.left_sign = float(self.declare_parameter('left_sign', -1.0).value)

        # 고정 파라미터를 실제 시간(rad/s, rad/s^2) 기준 상한으로 환산
        self.dt_nom = 1.0 / self.control_rate
        self.max_vel_rad_s = self.max_step_rad * self.control_rate
        self.max_accel_rad_s2 = self.max_accel_rad * (self.control_rate ** 2)

        self.state_received = False
        self.q1_curr = 0.0
        self.q2_curr = 0.0
        self.q1_cmd = None
        self.q2_cmd = None
        self.prev_vel1 = 0.0
        self.prev_vel2 = 0.0
        self.vel1_lagged = 0.0
        self.target_x = 0.15
        self.target_y = 0.0
        self.last_loop_time = None

        self.marker_detected = False
        self.last_marker_time = None
        self.has_filtered_pose = False
        self.filt_x = 0.0
        self.filt_z = self.desired_z

        self.in_singularity_hold = False

        # 최신 메시지 1개만 유지해 CPU 부하 시 큐 적체(밀림) 방지
        latest_sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        latest_reliable_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self.state_sub = self.create_subscription(
            XYpos, 'robot_state', self.robot_state_callback, latest_sensor_qos
        )
        self.marker_pose_sub = self.create_subscription(
            Float32MultiArray, '/aruco/marker_pose', self.marker_pose_callback, latest_sensor_qos
        )
        self.marker_det_sub = self.create_subscription(
            Bool, '/aruco/detected', self.marker_detected_callback, latest_reliable_qos
        )
        self.cmd_pub = self.create_publisher(CMD, 'des_value', latest_reliable_qos)

        self.timer = self.create_timer(self.dt_nom, self.control_loop)
        self.get_logger().info(
            f'ControlNode ready (Jitter-Compensated dt, depth=1 QoS, '
            f'max_vel={self.max_vel_rad_s:.2f}rad/s, max_lead={self.max_cmd_lead_rad:.2f}rad)'
        )

    @staticmethod
    def _time_scaled_alpha(alpha_nom: float, dt: float, dt_nom: float) -> float:
        """루프 주기가 흔들려도 동일한 필터 시정수를 유지하도록 시간 보정"""
        a = max(0.01, min(1.0, alpha_nom))
        if a >= 1.0:
            return 1.0
        return 1.0 - ((1.0 - a) ** (dt / dt_nom))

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

    def _smooth_and_limit_vel(self, raw_vel: float, prev_vel: float, dt: float) -> float:
        """실제 dt 기반 최대 각속도 + 시간보정 스무딩 + 각가속도 제한"""
        clamped = max(-self.max_vel_rad_s, min(self.max_vel_rad_s, raw_vel))
        va = self._time_scaled_alpha(self.vel_alpha, dt, self.dt_nom)
        filtered = va * clamped + (1.0 - va) * prev_vel

        max_dv = self.max_accel_rad_s2 * dt
        delta = filtered - prev_vel
        if abs(delta) > max_dv:
            filtered = prev_vel + math.copysign(max_dv, delta)

        if raw_vel == 0.0 and abs(filtered) < 1e-3:
            return 0.0
        return filtered

    def _apply_lead_guard(self, vel: float, cmd: float, curr: float) -> float:
        """피드백 지연에 과민반응하지 않도록 여유 구간을 둔 명령 선행 제한"""
        lead = wrap_to_pi(cmd - curr)
        if lead * vel <= 0.0:
            return vel
        soft_start = 0.6 * self.max_cmd_lead_rad
        if abs(lead) <= soft_start:
            return vel
        denom = max(1e-4, self.max_cmd_lead_rad - soft_start)
        scale = max(0.0, 1.0 - (abs(lead) - soft_start) / denom)
        return vel * scale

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
        self.prev_vel1 = 0.0
        self.prev_vel2 = 0.0
        self.vel1_lagged = 0.0

    def control_loop(self):
        if not self.state_received or self.q1_cmd is None or self.q2_cmd is None:
            return

        # 실제 루프 경과 시간 측정 (CPU 지터 보정 + 스파이크 상한 0.1s)
        now = self.get_clock().now()
        if self.last_loop_time is None:
            dt = self.dt_nom
        else:
            dt = (now - self.last_loop_time).nanoseconds * 1e-9
            dt = max(0.005, min(0.10, dt))
        self.last_loop_time = now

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

        # 마커 미검출/순간 지연 시 즉시 급정지 대신 부드럽게 감속
        if not marker_valid:
            vel1 = self._smooth_and_limit_vel(0.0, self.prev_vel1, dt)
            vel2 = self._smooth_and_limit_vel(0.0, self.prev_vel2, dt)
            la = self._time_scaled_alpha(self.j1_lag_alpha, dt, self.dt_nom)
            self.vel1_lagged = la * vel1 + (1.0 - la) * self.vel1_lagged
            self.prev_vel1 = vel1
            self.prev_vel2 = vel2
            self.q1_cmd += vel1 * dt
            self.q2_cmd += vel2 * dt
            new_x, new_y, _ = self.ik.forward_kinematics(self.q1_cmd, self.q2_cmd)
            self.target_x, self.target_y = new_x, new_y
            self._publish_cmd()
            return

        # --- 실시간 dt 기반 관성 지연 동기화 동시 연동 비주얼 서보잉 ---
        err_dist = self._soft_deadband(self.filt_z - self.desired_z)
        err_lat = self._soft_deadband(self.filt_x)

        v_radial = self.forward_sign * self._soft_gain(err_dist, self.kp_dist)
        v_tangential = self.left_sign * self._soft_gain(err_lat, self.kp_lateral)

        # 1) 조인트 1 거리 유지 각속도(rad/s) 계산
        is_outer_near = (cos_q2 > 0.0) and (abs(sin_q2) < self.outer_sin_guard)
        if is_outer_near and v_radial > 0.0:
            vel1_raw = 0.0
        else:
            if is_outer_near and v_radial < 0.0:
                sin_eff = math.copysign(
                    self.outer_sin_guard, sin_q2 if abs(sin_q2) > 1e-4 else 1.0
                )
            else:
                sin_eff = sin_q2

            j_dist = self.ik.L1 * sin_eff
            vel1_raw = (j_dist / (j_dist * j_dist + self.dls_lambda_dist ** 2)) * v_radial

        vel1_guarded = self._apply_lead_guard(vel1_raw, self.q1_cmd, self.q1_curr)
        vel1 = self._smooth_and_limit_vel(vel1_guarded, self.prev_vel1, dt)

        # 2) 조인트 1 지연 모델 기반 조인트 2 동시 각속도(rad/s) 계산
        la = self._time_scaled_alpha(self.j1_lag_alpha, dt, self.dt_nom)
        self.vel1_lagged = la * vel1 + (1.0 - la) * self.vel1_lagged

        z_eff = max(0.08, self.filt_z)
        lever = self.ik.L2 + z_eff
        comp_ratio = 1.0 + (self.ik.L1 * cos_q2) / lever

        vel2_ff = -self.ff_gain * comp_ratio * self.vel1_lagged
        vel2_fb = (self.gaze_feedback_scale * v_tangential) / lever
        vel2_raw = vel2_ff + vel2_fb

        vel2 = self._smooth_and_limit_vel(vel2_raw, self.prev_vel2, dt)

        self.prev_vel1 = vel1
        self.prev_vel2 = vel2
        self.q1_cmd += vel1 * dt
        self.q2_cmd += vel2 * dt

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
