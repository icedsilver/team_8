import math
import struct
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import serial
from trajectory_msgs.msg import JointTrajectory

try:
    from twolink_msgs.msg import XYpos
    HAS_TWOLINK_MSGS = True
except ImportError:
    HAS_TWOLINK_MSGS = False


class HardwareMotorDriverNode(Node):
    def __init__(self):
        super().__init__("hardware_motor_driver")

        # --- 시리얼 및 로봇 파라미터 (sub_serial.py / URDF 기준) ---
        self.declare_parameter("port", "/dev/ttyACM0")
        self.declare_parameter("baudrate", 9600)
        self.declare_parameter("cmd_topic", "/joint_trajectory_controller/joint_trajectory")
        self.declare_parameter("joint_state_topic", "/joint_states")
        self.declare_parameter("joint1_name", "joint1")
        self.declare_parameter("joint2_name", "joint2")
        self.declare_parameter("L1", 0.143)
        self.declare_parameter("L2", 0.102)
        self.declare_parameter("min_angle_rad", -math.pi)
        self.declare_parameter("max_angle_rad", math.pi)
        self.declare_parameter("tx_hz", 15.0)
        self.declare_parameter("arduino_in_degrees", False)

        self.port = str(self.get_parameter("port").value).strip()
        self.baudrate = int(self.get_parameter("baudrate").value)
        cmd_topic = str(self.get_parameter("cmd_topic").value)
        joint_state_topic = str(self.get_parameter("joint_state_topic").value)
        self.j1_name = str(self.get_parameter("joint1_name").value)
        self.j2_name = str(self.get_parameter("joint2_name").value)
        self.L1 = float(self.get_parameter("L1").value)
        self.L2 = float(self.get_parameter("L2").value)
        self.min_angle_rad = float(self.get_parameter("min_angle_rad").value)
        self.max_angle_rad = float(self.get_parameter("max_angle_rad").value)
        tx_hz = float(self.get_parameter("tx_hz").value)
        self.arduino_in_degrees = bool(self.get_parameter("arduino_in_degrees").value)

        self.target_j1_rad = 0.0
        self.target_j2_rad = 0.0
        self.has_command = False
        self.initialized_from_hw = False
        self.ser = None

        self._open_serial()

        self.create_subscription(JointTrajectory, cmd_topic, self.trajectory_callback, 10)
        self.joint_state_pub = self.create_publisher(JointState, joint_state_topic, 10)
        self.robot_state_pub = (
            self.create_publisher(XYpos, "robot_state", 10) if HAS_TWOLINK_MSGS else None
        )

        self.timer = self.create_timer(1.0 / tx_hz, self.serial_cycle)
        self.get_logger().info(
            f"Hardware motor driver started on {self.port} @ {self.baudrate} "
            f"(sub: {cmd_topic}, pub: {joint_state_topic})"
        )

    def _open_serial(self):
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=0.15)
            # 아두이노 시리얼 오픈 시 자동 리셋 대기 및 잔여 버퍼 정리
            time.sleep(2.0)
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
        except serial.SerialException as e:
            self.get_logger().error(f"시리얼 포트 열기 실패 ({self.port}): {e}")
            raise

    def _clamp_rad(self, angle_rad: float) -> float:
        return max(self.min_angle_rad, min(self.max_angle_rad, float(angle_rad)))

    def trajectory_callback(self, msg: JointTrajectory):
        """PBVS 제어 노드에서 목표 관절 각도(rad) 수신"""
        if not msg.points:
            return

        point = msg.points[-1]
        joint_index = {name: idx for idx, name in enumerate(msg.joint_names)}

        if self.j1_name not in joint_index or self.j2_name not in joint_index:
            self.get_logger().warn(
                f"Joint names '{self.j1_name}', '{self.j2_name}' not found in {msg.joint_names}",
                throttle_duration_sec=2.0,
            )
            return

        idx1 = joint_index[self.j1_name]
        idx2 = joint_index[self.j2_name]
        if idx1 >= len(point.positions) or idx2 >= len(point.positions):
            return

        self.target_j1_rad = self._clamp_rad(point.positions[idx1])
        self.target_j2_rad = self._clamp_rad(point.positions[idx2])
        self.has_command = True

    def encode_serial_frame(self, j1_rad: float, j2_rad: float) -> bytes:
        """
        sub_serial.py 프로토콜 (총 33바이트):
        b'f' (1B) + [xdes, ydes, 0.0, 0.0, q1des, q2des, 0.0, 0.0] (float32 x 8 = 32B)
        """
        phi = j1_rad + j2_rad
        xdes = self.L1 * math.cos(j1_rad) + self.L2 * math.cos(phi)
        ydes = self.L1 * math.sin(j1_rad) + self.L2 * math.sin(phi)

        q1_out = math.degrees(j1_rad) if self.arduino_in_degrees else j1_rad
        q2_out = math.degrees(j2_rad) if self.arduino_in_degrees else j2_rad

        return b"f" + struct.pack(
            "<8f",
            float(round(xdes, 4)),
            float(round(ydes, 4)),
            0.0,
            0.0,
            float(round(q1_out, 4)),
            float(round(q2_out, 4)),
            0.0,
            0.0,
        )

    def serial_cycle(self):
        """아두이노 패킷 송신 후 32바이트 상태 수신 및 /joint_states 발행"""
        if self.ser is None:
            return

        try:
            payload = self.encode_serial_frame(self.target_j1_rad, self.target_j2_rad)
            self.ser.write(payload)

            raw = self.ser.read(32)
            if len(raw) < 32:
                self.ser.reset_input_buffer()
                self.get_logger().warn(
                    f"Incomplete serial feedback ({len(raw)}/32 bytes) -> buffer reset",
                    throttle_duration_sec=1.0,
                )
                return

            xpos, ypos, xvel, yvel, qpos1_raw, qpos2_raw, qvel1_raw, qvel2_raw = struct.unpack("<8f", raw)

            if self.arduino_in_degrees:
                qpos1 = math.radians(qpos1_raw)
                qpos2 = math.radians(qpos2_raw)
                qvel1 = math.radians(qvel1_raw)
                qvel2 = math.radians(qvel2_raw)
            else:
                qpos1, qpos2, qvel1, qvel2 = qpos1_raw, qpos2_raw, qvel1_raw, qvel2_raw

            # 첫 피드백 수신 시 현재 하드웨어 자세로 목표값 동기화
            if not self.has_command and not self.initialized_from_hw:
                self.target_j1_rad = self._clamp_rad(qpos1)
                self.target_j2_rad = self._clamp_rad(qpos2)
                self.initialized_from_hw = True

            # PBVS 제어 노드용 /joint_states 발행
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = [self.j1_name, self.j2_name]
            js.position = [float(qpos1), float(qpos2)]
            js.velocity = [float(qvel1), float(qvel2)]
            self.joint_state_pub.publish(js)

            # 기존 모니터링용 robot_state 호환 발행
            if self.robot_state_pub is not None:
                xy = XYpos()
                xy.xpos = round(xpos, 5)
                xy.ypos = round(ypos, 5)
                xy.xvel = round(xvel, 5)
                xy.yvel = round(yvel, 5)
                xy.qpos1 = round(qpos1_raw, 5)
                xy.qpos2 = round(qpos2_raw, 5)
                xy.qvel1 = round(qvel1_raw, 5)
                xy.qvel2 = round(qvel2_raw, 5)
                self.robot_state_pub.publish(xy)

        except serial.SerialException as e:
            self.get_logger().error(f"시리얼 통신 오류: {e}", throttle_duration_sec=1.0)

    def destroy_node(self):
        if self.ser is not None and self.ser.is_open:
            self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = HardwareMotorDriverNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, serial.SerialException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
