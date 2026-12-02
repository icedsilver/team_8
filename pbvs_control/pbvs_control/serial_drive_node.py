#!/usr/bin/env python3
import math
import struct
import sys
import threading
import time

import rclpy
from rclpy.node import Node
import serial
from twolink_msgs.msg import CMD, XYpos


def is_diagnostic_packet(values) -> bool:
    """진단 패킷 식별자(12345.0)가 상태 피드백으로 섞이지 않도록 판별"""
    return len(values) == 8 and values[0] == 12345.0


class SerialDriveNode(Node):
    """des_value(CMD)를 시리얼 J 명령으로 송신하고 robot_state(XYpos)를 발행하는 모터 구동 노드"""

    def __init__(self):
        super().__init__('serial_drive_node')

        self.pub_robot_state = self.create_publisher(XYpos, 'robot_state', 10)
        self.sub_cmd = self.create_subscription(CMD, 'des_value', self.cmd_callback, 10)

        self.xdes = 0.0
        self.ydes = 0.0
        self.q1des = 0.0
        self.q2des = 0.0
        self.command_received = False

        self.state_lock = threading.Lock()
        self.last_state = None
        self.rx_packets = 0
        self.last_published_packet = 0
        self.pending_request = None
        self.pending_request_time = 0.0
        self.next_diag_time = 0.0
        self.stop_event = threading.Event()

        port = self.declare_parameter('port', '/dev/ttyACM0').value
        baudrate = int(self.declare_parameter('baudrate', 9600).value)
        period = float(self.declare_parameter('period', 0.1).value)

        try:
            self.ser = serial.Serial(port, baudrate, timeout=0.01, write_timeout=0.2)
            time.sleep(0.15)
            self.ser.reset_input_buffer()
        except serial.SerialException as e:
            self.get_logger().error(f'Failed to open serial port {port}: {e}')
            sys.exit(1)

        self.rx_thread = threading.Thread(target=self.rx_loop, daemon=True)
        self.rx_thread.start()

        self.timer = self.create_timer(period, self.tx_and_publish)
        self.get_logger().info(f'SerialDriveNode connected on {port} @ {baudrate} baud')

    def cmd_callback(self, msg: CMD):
        vals = (msg.xdes, msg.ydes, msg.q1des, msg.q2des)
        if not all(math.isfinite(v) for v in vals):
            self.get_logger().warning('Ignored non-finite CMD on des_value')
            return
        with self.state_lock:
            self.xdes = float(msg.xdes)
            self.ydes = float(msg.ydes)
            self.q1des = float(msg.q1des)
            self.q2des = float(msg.q2des)
            self.command_received = True

    def build_packet(self, request: bytes = b'R') -> bytes:
        with self.state_lock:
            has_cmd = self.command_received
            xdes, ydes, q1des, q2des = self.xdes, self.ydes, self.q1des, self.q2des

        if not has_cmd:
            return request
        payload = struct.pack('<8f', xdes, ydes, 0.0, 0.0, q1des, q2des, 0.0, 0.0)
        return b'J' + payload + request

    def parse_state_packet(self, data: bytes):
        if len(data) != 32:
            return None
        values = struct.unpack('<8f', data)
        if not all(math.isfinite(v) for v in values) or is_diagnostic_packet(values):
            return None
        return values

    def rx_loop(self):
        buf = bytearray()
        while rclpy.ok() and not self.stop_event.is_set():
            try:
                n = self.ser.in_waiting
                chunk = self.ser.read(max(1, n))
                if chunk:
                    buf.extend(chunk)
                while len(buf) >= 32:
                    packet = bytes(buf[:32])
                    del buf[:32]
                    with self.state_lock:
                        req = self.pending_request
                        if req == b'R':
                            parsed = self.parse_state_packet(packet)
                            if parsed is not None:
                                self.last_state = parsed
                                self.rx_packets += 1
                        self.pending_request = None
            except Exception as e:
                if self.stop_event.is_set():
                    break
                self.get_logger().error(f'Serial RX error: {e}')
                self.stop_event.wait(0.1)

    def tx_and_publish(self):
        now = time.monotonic()
        with self.state_lock:
            if self.pending_request is None:
                req = b'D' if now >= self.next_diag_time else b'R'
                if req == b'D':
                    self.next_diag_time = now + 2.0
                self.pending_request = req
                self.pending_request_time = now
            elif now - self.pending_request_time >= 0.5:
                req = self.pending_request
                self.pending_request_time = now
            else:
                req = None

        if req is not None:
            try:
                self.ser.write(self.build_packet(req))
            except Exception as e:
                with self.state_lock:
                    self.pending_request = None
                self.get_logger().error(f'Serial TX error: {e}')
                return

        with self.state_lock:
            state = self.last_state
            pkt_num = self.rx_packets

        if state is None or pkt_num == self.last_published_packet:
            return

        x, y, xv, yv, q1, q2, q1v, q2v = state
        msg = XYpos()
        msg.xpos = x
        msg.ypos = y
        msg.xvel = xv
        msg.yvel = yv
        msg.qpos1 = q1
        msg.qpos2 = q2
        msg.qvel1 = q1v
        msg.qvel2 = q2v
        self.pub_robot_state.publish(msg)
        self.last_published_packet = pkt_num

    def destroy_node(self):
        self.stop_event.set()
        if self.rx_thread.is_alive():
            self.rx_thread.join(timeout=1.0)
        try:
            if self.ser and self.ser.is_open:
                self.ser.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SerialDriveNode()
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
