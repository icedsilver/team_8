#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32MultiArray
from twolink_msgs.msg import CMD, XYpos

from ik_module import Planar2DOFIK, wrap_to_pi


class ControlNode(Node):
    """아루코 마커 [x, z] 피드백 기반 역기구학 제어 노드"""

    def __init__(self):
        super().__init__('control_node')

        # 링크 길이 (m): 도면 link1 = 143 mm (0.143 m), 설정 link2 = 10.2 cm (0.102 m)
        l1 = float(self.declare_parameter('l1', 0.143).value)
        l2 = float(self.declare_parameter('l2', 0.102).value)
        self.ik = Planar2DOFIK(L1=l1, L2=l2, margin=0.002)

        # 비주얼 서보잉 목표 거리 및 게인
        self.desired_z = float(self.declare_parameter('desired_z', 0.25).value)
        self.kp_x = float(self.declare_parameter('kp_x', 0.30).value)
        self.kp_z = float(self.declare_parameter('kp_z', 0.30).value)
        self.max_step_rad = float(self.declare_parameter('max_step_rad', 0.04).value)
        self.control_rate = float(self.declare_parameter('control_rate', 20.0).value)
        self.marker_timeout = float(self.declare_parameter('marker_timeout', 0.4).value)

        # 카메라 x(+오른쪽), z(+정면) 오차 -> 로봇 평면 (target_x, target_y) 부호 매핑
        self.sign_z_to_tx = float(self.declare_parameter('sign_z_to_tx', 1.0).value)
        self.sign_x_to_ty = float(self.declare_parameter('sign_x_to_ty', -1.0).value)

        # 로봇 상태 (/robot_state -> XYpos)
        self.state_received = False
        self.q1_curr = 0.0
        self.q2_curr = 0.0
        self.q1_cmd = None
        self.q2_cmd = None
        self.target_x = 0.15
        self.target_y = 0.0

        # 아루코 인식 상태 (/aruco/marker_pose, /aruco/detected)
        self.marker_detected = False
        self.last_marker_time = None
        self.cam_x = 0.0
        self.cam_z = self.desired_z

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

    def marker_pose_callback(self, msg: Float32MultiArray):
        if len(msg.data) < 2:
            return
        x_val = float(msg.data[0])
        z_val = float(msg.data[1])
        if not (math.isfinite(x_val) and math.isfinite(z_val)):
            return
        self.cam_x = x_val
        self.cam_z = z_val
        self.last_marker_time = self.get_clock().now()

    def _is_marker_valid(self) -> bool:
        if not self.marker_detected or self.last_marker_time is None:
            return False
        elapsed_sec = (self.get_clock().now() - self.last_marker_time).nanoseconds * 1e-9
        return elapsed_sec <= self.marker_timeout

    def _step_toward(self, current: float, target: float) -> float:
        diff = wrap_to_pi(target - current)
        step = max(-self.max_step_rad, min(self.max_step_rad, diff))
        return wrap_to_pi(current + step)

    def control_loop(self):
        if not self.state_received or self.q1_cmd is None or self.q2_cmd is None:
            return

        dt = 1.0 / self.control_rate

        if self._is_marker_valid():
            err_z = self.cam_z - self.desired_z
            err_x = self.cam_x

            self.target_x += self.sign_z_to_tx * self.kp_z * err_z * dt
            self.target_y += self.sign_x_to_ty * self.kp_x * err_x * dt

            self.target_x, self.target_y, _ = self.ik.clamp_to_workspace(
                self.target_x, self.target_y
            )

        q1_ik, q2_ik = self.ik.solve(
            self.target_x, self.target_y, self.q1_curr, self.q2_curr
        )

        self.q1_cmd = self._step_toward(self.q1_cmd, q1_ik)
        self.q2_cmd = self._step_toward(self.q2_cmd, q2_ik)

        # serial_interface.py의 listener_callback(CMD) 형식에 맞춰 발행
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
