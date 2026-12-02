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

        # --- 시리얼 및 로봇 파라미터 ---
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
        self.declare_parameter("tx_hz", 10.0)            # 9600bps 왕복 시간(~75ms) 대비 안전 주기
        self.declare_parameter("max_vel_deg_s", 12.0)    # 램핑 최대 속도 (deg/s)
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
        self.tx_hz = float(self.get_parameter("tx_hz").value)
        max_vel_deg_s = float(self.get_parameter("max_vel_deg_s").value)
        self.arduino_in_degrees = bool(self.get_parameter("arduino_in_degrees").value)

        self.max_step_rad = math.radians(max_vel_deg_s) / self.tx_hz

        self.target_j1_rad = 0.0
        self.target_j2_rad = 0.0
        self.cmd_j1_rad = 0.0
        self.cmd_j2_rad = 0.0
        self.has_command = False
        self.initialized_from_hw = False
        self.ser = None

        self._open_serial()

        self.create_subscription(JointTrajectory, cmd_topic, self.trajectory_callback, 10)
        self.joint_state_pub = self.create_publisher(JointState, joint_state_topic, 10)
        self.robot_state_pub = (
            self.create_publisher(XYpos, "robot_state", 10) if HAS_TWOLINK_MSGS else None
        )

        self.timer = self.create_timer(1.0 / self.tx_hz, self.serial_cycle)
        self.get_logger().info(
            f"Hardware motor driver started on {self.port} @ {self.baudrate} "
            f"(tx_hz={self.tx_hz}, max_vel={max_vel_deg_s} deg/s)"
        )

    def _open_serial(self):
        try:
            # timeout을 0.5초로 넉넉히 두어 응답 중간 끊김 방지
            self.ser = serial.Serial(self.port, self.baudrate, timeout=0.5, write_timeout=0.5)
            time.sleep(2.5)  # 아두이노 리셋 완료 대기
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
        except serial.SerialException as e:
            self.get_logger().error(f"시리얼 포트 열기 실패 ({self.port}): {e}")
            raise

    def _recover_serial_sync(self, reason: str):
        """전송 중인 잔여 바이트가 모두 도착할 때까지 기다린 뒤 버퍼 초기화"""
        self.get_logger().warn(f"{reason} -> waiting 150ms & flushing buffers", throttle_duration_sec=1.0)
        time.sleep(0.15)
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()

    def _clamp_rad(self, angle_rad: float) -> float:
        return max(self.min_angle_rad, min(self.max_angle_rad, float(angle_rad)))

    def _ramp_step(self, current: float, target: float) -> float:
        diff = target - current
        if abs(diff) <= self.max_step_rad:
            return target
        return current + math.copysign(self.max_step_rad, diff)

    def trajectory_callback(self, msg: JointTrajectory):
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
        if self.ser is None:
            return

        try:
            if self.initialized_from_hw:
                self.cmd_j1_rad = self._ramp_step(self.cmd_j1_rad, self.target_j1_rad)
                self.cmd_j2_rad = self._ramp_step(self.cmd_j2_rad, self.target_j2_rad)

            # 송신 직전 잔여 RX 데이터 정리 후 33바이트 송신 완료 보장
            if self.ser.in_waiting > 0:
                self.ser.reset_input_buffer()

            payload = self.encode_serial_frame(self.cmd_j1_rad, self.cmd_j2_rad)
            self.ser.write(payload)
            self.ser.flush()

            # 32바이트 응답 수신 대기
            raw = self.ser.read(32)
            if len(raw) < 32:
                self._recover_serial_sync(f"Incomplete serial feedback ({len(raw)}/32 bytes)")
                return

            values = struct.unpack("<8f", raw)
            max_abs_q = 360.0 if self.arduino_in_degrees else (2.0 * math.pi + 0.5)
            xpos, ypos, xvel, yvel, qpos1_raw, qpos2_raw, qvel1_raw, qvel2_raw = values

            # 프레임 밀림으로 깨진 float 필터링
            if (
                not all(math.isfinite(v) for v in values)
                or any(abs(v) > 1000.0 for v in values)
                or abs(qpos1_raw) > max_abs_q
                or abs(qpos2_raw) > max_abs_q
            ):
                self._recover_serial_sync(
                    f"Corrupted serial frame (q1={qpos1_raw:.2f}, q2={qpos2_raw:.2f})"
                )
                return

            if self.arduino_in_degrees:
                qpos1 = math.radians(qpos1_raw)
                qpos2 = math.radians(qpos2_raw)
                qvel1 = math.radians(qvel1_raw)
                qvel2 = math.radians(qvel2_raw)
            else:
                qpos1, qpos2, qvel1, qvel2 = qpos1_raw, qpos2_raw, qvel1_raw, qvel2_raw

            if not self.initialized_from_hw:
                init_j1 = self._clamp_rad(qpos1)
                init_j2 = self._clamp_rad(qpos2)
                self.cmd_j1_rad = init_j1
                self.cmd_j2_rad = init_j2
                if not self.has_command:
                    self.target_j1_rad = init_j1
                    self.target_j2_rad = init_j2
                self.initialized_from_hw = True

            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = [self.j1_name, self.j2_name]
            js.position = [float(qpos1), float(qpos2)]
            js.velocity = [float(qvel1), float(qvel2)]
            self.joint_state_pub.publish(js)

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
