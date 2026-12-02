import numpy as np
import rclpy
from rclpy.node import Node

from builtin_interfaces.msg import Duration
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32MultiArray, Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .ik_module import Planar2DOFIK, wrap_to_pi


class SmoothPBVSControllerNode(Node):
    def __init__(self):
        super().__init__("smooth_pbvs_controller")

        # --- 1. 로봇 기구 및 현장 보정 파라미터 ---
        self.declare_parameter("L1", 0.143)
        self.declare_parameter("L2", 0.102)
        self.declare_parameter("camera_yaw_offset_deg", 0.0)  # 링크2 기준 카메라 장착 각도 (deg)
        self.declare_parameter("invert_x", False)               # 카메라 상하 반전 장착 시 True
        self.declare_parameter("target_dist", 0.10)             # 목표 거리 (m)
        self.declare_parameter("kp", 0.08)                      # 비례 게인 (하향)
        self.declare_parameter("control_hz", 10.0)              # 제어 주기 (Hz)
        self.declare_parameter("max_vel_deg_s", 5.0)            # 최대 관절 속도 (deg/s, 초저속)

        self.L1 = float(self.get_parameter("L1").value)
        self.L2 = float(self.get_parameter("L2").value)
        self.camera_yaw_offset = np.deg2rad(
            float(self.get_parameter("camera_yaw_offset_deg").value)
        )
        self.invert_x = bool(self.get_parameter("invert_x").value)
        self.target_dist = float(self.get_parameter("target_dist").value)
        self.kp = float(self.get_parameter("kp").value)
        self.control_hz = float(self.get_parameter("control_hz").value)
        self.max_vel_rad_s = np.deg2rad(float(self.get_parameter("max_vel_deg_s").value))

        self.deadband = 0.008        # 정지 허용 오차 (8mm)
        self.filter_alpha = 0.15     # EMA 저역통과 필터 계수
        self.marker_timeout = 0.5    # 마커 미수신 시 정지 타임아웃 (초)

        # --- 2. 토픽명 및 조인트 이름 설정 ---
        MARKER_POSE_TOPIC = "/aruco/marker_pose"
        MARKER_DETECTED_TOPIC = "/aruco/detected"
        JOINT_STATE_TOPIC = "/joint_states"
        JOINT_CMD_TOPIC = "/joint_trajectory_controller/joint_trajectory"
        SIM_DELTA_TOPIC = "/sim/joint_delta"

        self.theta1_name = "joint1"
        self.theta2_name = "joint2"

        # --- 3. 내부 객체 및 상태 변수 ---
        self.ik = Planar2DOFIK(self.L1, self.L2)
        self.max_step_rad = self.max_vel_rad_s / self.control_hz
        self.dt = 1.0 / self.control_hz

        self.curr_theta1 = None
        self.curr_theta2 = None
        self.marker_detected = False
        self.filt_x_cam = None
        self.filt_z_cam = None
        self.last_marker_time = None

        # --- 4. ROS 2 통신 및 타이머 ---
        self.create_subscription(Float32MultiArray, MARKER_POSE_TOPIC, self.marker_callback, 10)
        self.create_subscription(Bool, MARKER_DETECTED_TOPIC, self.marker_detected_callback, 10)
        self.create_subscription(JointState, JOINT_STATE_TOPIC, self.joint_state_callback, 10)

        self.cmd_pub = self.create_publisher(JointTrajectory, JOINT_CMD_TOPIC, 10)
        self.sim_delta_pub = self.create_publisher(Float64MultiArray, SIM_DELTA_TOPIC, 10)

        self.timer = self.create_timer(self.dt, self.control_loop)
        self.get_logger().info(
            f"PBVS Controller ready (max_vel={np.rad2deg(self.max_vel_rad_s):.1f} deg/s, "
            f"kp={self.kp}, yaw_offset={np.rad2deg(self.camera_yaw_offset):.1f} deg, "
            f"invert_x={self.invert_x})"
        )

    def joint_state_callback(self, msg: JointState):
        name_to_pos = dict(zip(msg.name, msg.position))
        if self.theta1_name in name_to_pos and self.theta2_name in name_to_pos:
            self.curr_theta1 = float(name_to_pos[self.theta1_name])
            self.curr_theta2 = float(name_to_pos[self.theta2_name])

    def marker_detected_callback(self, msg: Bool):
        self.marker_detected = bool(msg.data)
        if not self.marker_detected:
            self.filt_x_cam = None
            self.filt_z_cam = None

    def marker_callback(self, msg: Float32MultiArray):
        if len(msg.data) < 2:
            return

        raw_x = -float(msg.data[0]) if self.invert_x else float(msg.data[0])
        raw_z = float(msg.data[1])

        if self.filt_x_cam is None:
            self.filt_x_cam = raw_x
            self.filt_z_cam = raw_z
        else:
            a = self.filter_alpha
            self.filt_x_cam = a * raw_x + (1.0 - a) * self.filt_x_cam
            self.filt_z_cam = a * raw_z + (1.0 - a) * self.filt_z_cam

        self.last_marker_time = self.get_clock().now()

    def publish_sim_delta(self, d_theta1: float, d_theta2: float):
        delta_msg = Float64MultiArray()
        delta_msg.data = [float(d_theta1), float(d_theta2)]
        self.sim_delta_pub.publish(delta_msg)

    def publish_joint_trajectory(self, next_theta1: float, next_theta2: float, d_theta1: float, d_theta2: float):
        traj = JointTrajectory()
        traj.header.stamp = self.get_clock().now().to_msg()
        traj.joint_names = [self.theta1_name, self.theta2_name]

        point = JointTrajectoryPoint()
        point.positions = [float(next_theta1), float(next_theta2)]
        point.velocities = [float(d_theta1 / self.dt), float(d_theta2 / self.dt)]
        point.time_from_start = Duration(sec=0, nanosec=int(self.dt * 2.0 * 1e9))

        traj.points.append(point)
        self.cmd_pub.publish(traj)

    def control_loop(self):
        if self.curr_theta1 is None or self.curr_theta2 is None:
            self.get_logger().warn("Waiting for /joint_states (joint1, joint2)...", throttle_duration_sec=1.0)
            self.publish_sim_delta(0.0, 0.0)
            return

        if not self.marker_detected or self.filt_x_cam is None or self.last_marker_time is None:
            self.publish_sim_delta(0.0, 0.0)
            return

        elapsed = (self.get_clock().now() - self.last_marker_time).nanoseconds * 1e-9
        if elapsed > self.marker_timeout:
            self.get_logger().warn("Marker timeout -> holding position", throttle_duration_sec=1.0)
            self.publish_sim_delta(0.0, 0.0)
            return

        # 1. 오차 계산 (목표: 정면 30cm, 좌우 0cm)
        e_fwd = self.filt_z_cam - self.target_dist
        e_lat = -self.filt_x_cam

        # 2. 데드존 이내면 정지
        if abs(e_fwd) < self.deadband and abs(e_lat) < self.deadband:
            self.get_logger().info("Inside deadband -> stop", throttle_duration_sec=1.0)
            self.publish_sim_delta(0.0, 0.0)
            return

        # 3. 베이스 좌표계 목표 위치 계산
        curr_x, curr_y, phi = self.ik.forward_kinematics(self.curr_theta1, self.curr_theta2)
        cam_phi = phi + self.camera_yaw_offset

        target_x = curr_x + self.kp * (e_fwd * np.cos(cam_phi) - e_lat * np.sin(cam_phi))
        target_y = curr_y + self.kp * (e_fwd * np.sin(cam_phi) + e_lat * np.cos(cam_phi))

        # 4. 역기구학 계산 및 프레임당 최대 이동 각도 제한
        raw_theta1, raw_theta2 = self.ik.solve(target_x, target_y, self.curr_theta1, self.curr_theta2)
        d_theta1 = float(
            np.clip(wrap_to_pi(raw_theta1 - self.curr_theta1), -self.max_step_rad, self.max_step_rad)
        )
        d_theta2 = float(
            np.clip(wrap_to_pi(raw_theta2 - self.curr_theta2), -self.max_step_rad, self.max_step_rad)
        )

        next_theta1 = self.curr_theta1 + d_theta1
        next_theta2 = self.curr_theta2 + d_theta2

        self.get_logger().info(
            f"e_fwd={e_fwd:.3f}, e_lat={e_lat:.3f} | d1={d_theta1:.4f}, d2={d_theta2:.4f} -> next=({next_theta1:.3f}, {next_theta2:.3f})",
            throttle_duration_sec=0.5,
        )

        self.publish_joint_trajectory(next_theta1, next_theta2, d_theta1, d_theta2)
        self.publish_sim_delta(d_theta1, d_theta2)


def main(args=None):
    rclpy.init(args=args)
    node = SmoothPBVSControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
