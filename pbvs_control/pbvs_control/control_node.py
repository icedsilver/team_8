#!/usr/bin/env python3
import math
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32MultiArray
from twolink_msgs.msg import CMD, XYpos

from .ik_module import Planar2DOFIK, wrap_to_pi


class ControlNode(Node):
    """하이브리드 IK(ik_module) + 특이점 구간 DLS 기반 마커 추종 제어 노드"""

    def __init__(self):
        super().__init__('control_node')

        # 링크 길이 (m): link1 = 143 mm, link2 = 10.2 cm (작업공간 거의 전체 사용)
        l1 = float(self.declare_parameter('l1', 0.143).value)
        l2 = float(self.declare_parameter('l2', 0.102).value)
        self.ik = Planar2DOFIK(L1=l1, L2=l2, margin=0.003)

        # 카메라와 마커 유지 거리: 20 cm (0.20 m)
        self.desired_z = float(self.declare_parameter('desired_z', 0.20).value)

        # 추종 속도 및 스무딩 파라미터
        self.kp_dist = float(self.declare_parameter('kp_dist', 0.70).value)
        self.kp_lateral = float(self.declare_parameter('kp_lateral', 0.75).value)
        self.filter_alpha = float(self.declare_parameter('filter_alpha', 0.28).value)
        self.max_step_rad = float(self.declare_parameter('max_step_rad', 0.08).value)
        self.deadband_m = float(self.declare_parameter('deadband_m', 0.004).value)
        self.control_rate = float(self.declare_parameter('control_rate', 30.0).value)
        self.marker_timeout = float(self.declare_parameter('marker_timeout', 0.4).value)

        # 특이점 DLS 제어 파라미터
        # |sin(q2)| < 0.35 (약 20.5도 이내) 구간에서 가변 감쇠 DLS 적용
        self.singularity_sin_thresh = float(
            self.declare_parameter('singularity_sin_thresh', 0.35).value
        )
        self.dls_lambda_max = float(self.declare_parameter('dls_lambda_max', 0.07).value)
        self.max_ik_jump_rad = float(self.declare_parameter('max_ik_jump_rad', 0.45).value)
        # 완전 0도/180도 교착(sin(q2)==0)만 방지하는 최소 사인값 (약 3.4도)
        self.min_sin_q2_lock = float(self.declare_parameter('min_sin_q2_lock', 0.06).value)

        self.forward_sign = float(self.declare_parameter('forward_sign', 1.0).value)
        self.left_sign = float(self.declare_parameter('left_sign', -1.0).value)

        # 로봇 피드백 및 명령 상태
        self.state_received = False
        self.q1_curr = 0.0
        self.q2_curr = 0.0
        self.q1_cmd = None
        self.q2_cmd = None
        self.target_x = 0.15
        self.target_y = 0.0

        # 아루코 인식 상태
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
        self.get_logger().info(
            f'ControlNode ready (Hybrid IK + DLS, desired_z={self.desired_z:.2f}m, '
            f'sin_thresh={self.singularity_sin_thresh:.2f}, lambda_max={self.dls_lambda_max:.3f})'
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
        return kp * (0.40 + 0.60 * scale) * err

    def _jacobian(self, q1: float, q2: float) -> np.ndarray:
        s1 = math.sin(q1)
        c1 = math.cos(q1)
        s12 = math.sin(q1 + q2)
        c12 = math.cos(q1 + q2)
        l1 = self.ik.L1
        l2 = self.ik.L2
        return np.array(
            [
                [-l1 * s1 - l2 * s12, -l2 * s12],
                [l1 * c1 + l2 * c12, l2 * c12],
            ],
            dtype=float,
        )

    def _solve_dls_step(self, q1: float, q2: float, dx: float, dy: float) -> tuple[float, float]:
        """특이점 부근 가변 감쇠 최소자승법(DLS): dq = J^T (J J^T + lambda^2 I)^-1 dx"""
        J = self._jacobian(q1, q2)
        sin_q2 = abs(math.sin(q2))

        if sin_q2 < self.singularity_sin_thresh:
            ratio = 1.0 - (sin_q2 / self.singularity_sin_thresh)
            lam = max(0.015, self.dls_lambda_max * ratio)
        else:
            lam = 0.015

        jjt = J @ J.T
        err_xy = np.array([dx, dy], dtype=float)
        dq = J.T @ np.linalg.solve(jjt + (lam ** 2) * np.eye(2), err_xy)
        return float(dq[0]), float(dq[1])

    def _scale_joint_step(self, dq1: float, dq2: float) -> tuple[float, float]:
        """두 관절 변화량 비율을 유지하며 max_step_rad 이내로 부드럽게 제한"""
        max_mag = max(abs(dq1), abs(dq2))
        if max_mag < 1e-5:
            return 0.0, 0.0

        # 잔여 오차가 작으면 완만하게 감속, 크면 max_step_rad 상한 적용
        cap = min(self.max_step_rad, max(0.002, 0.50 * max_mag))
        if max_mag > cap:
            scale = cap / max_mag
            return dq1 * scale, dq2 * scale
        return dq1, dq2

    def control_loop(self):
        if not self.state_received or self.q1_cmd is None or self.q2_cmd is None:
            return

        dt = 1.0 / self.control_rate
        dx, dy = 0.0, 0.0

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

        curr_x, curr_y, _ = self.ik.forward_kinematics(self.q1_cmd, self.q2_cmd)
        cand_x, cand_y, _ = self.ik.clamp_to_workspace(
            self.target_x + dx, self.target_y + dy
        )

        near_singularity = abs(math.sin(self.q2_cmd)) < self.singularity_sin_thresh
        use_dls = near_singularity

        dq1, dq2 = 0.0, 0.0
        if not near_singularity:
            # 일반 구간: ik_module.py 해석적 IK 사용
            q1_ik, q2_ik = self.ik.solve(cand_x, cand_y, self.q1_cmd, self.q2_cmd)
            dq1 = wrap_to_pi(q1_ik - self.q1_cmd)
            dq2 = wrap_to_pi(q2_ik - self.q2_cmd)
            # 해석적 해가 갑자기 튀려 하면(Elbow 뒤집힘 등) DLS로 폴백
            if max(abs(dq1), abs(dq2)) > self.max_ik_jump_rad:
                use_dls = True

        if use_dls:
            # 특이점 구간: 작업공간 축소 없이 DLS로 부드러운 관절 증분 계산
            err_x = (self.target_x + dx) - curr_x
            err_y = (self.target_y + dy) - curr_y
            # 한 스텝당 과도한 직교 오차 누적 제한
            err_norm = math.hypot(err_x, err_y)
            if err_norm > 0.025:
                scale = 0.025 / err_norm
                err_x *= scale
                err_y *= scale
            dq1, dq2 = self._solve_dls_step(self.q1_cmd, self.q2_cmd, err_x, err_y)

        step1, step2 = self._scale_joint_step(dq1, dq2)

        # 완전 0도/180도 교착 직전이면 q2가 더 특이점으로 파고드는 방향만 정지 (q1 회전은 유지)
        next_q2 = self.q2_cmd + step2
        if (
            abs(math.sin(next_q2)) < self.min_sin_q2_lock
            and abs(math.sin(next_q2)) < abs(math.sin(self.q2_cmd))
        ):
            step2 = 0.0

        # 연속 각도 누적 (±pi 점프 방지)
        self.q1_cmd += step1
        self.q2_cmd += step2

        # DLS 구간에서는 target을 현재 명령 FK와 동기화해 경계 복귀 시 지연(Wind-up) 방지
        if use_dls:
            fk_x, fk_y, _ = self.ik.forward_kinematics(self.q1_cmd, self.q2_cmd)
            self.target_x, self.target_y = fk_x, fk_y
        else:
            self.target_x, self.target_y = cand_x, cand_y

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
