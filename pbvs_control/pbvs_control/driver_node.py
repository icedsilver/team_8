#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from twolink_msgs.msg import CMD, XYpos


class DriveNode(Node):
    """robot_state 및 des_value 인터페이스를 참고한 조인트 구동/시각화 노드"""

    def __init__(self):
        super().__init__('drive_node')

        self.traj_pub = self.create_publisher(
            JointTrajectory, '/joint_trajectory_controller/joint_trajectory', 10
        )
        self.joint_state_pub = self.create_publisher(JointState, 'joint_states', 10)

        self.qpos1 = 0.0
        self.qpos2 = 0.0
        self.q1des = None
        self.q2des = None

        self.state_sub = self.create_subscription(
            XYpos, 'robot_state', self.state_callback, 10
        )
        self.cmd_sub = self.create_subscription(
            CMD, 'des_value', self.cmd_callback, 10
        )

        self.traj_timer = self.create_timer(0.02, self.publish_trajectory)
        self.state_timer = self.create_timer(0.02, self.publish_joint_state)

    def state_callback(self, msg: XYpos):
        if math.isfinite(msg.qpos1) and math.isfinite(msg.qpos2):
            self.qpos1 = float(msg.qpos1)
            self.qpos2 = float(msg.qpos2)

    def cmd_callback(self, msg: CMD):
        if math.isfinite(msg.q1des) and math.isfinite(msg.q2des):
            self.q1des = float(msg.q1des)
            self.q2des = float(msg.q2des)

    def publish_trajectory(self):
        q1_target = self.q1des if self.q1des is not None else self.qpos1
        q2_target = self.q2des if self.q2des is not None else self.qpos2

        traj_msg = JointTrajectory()
        traj_msg.joint_names = ['joint1', 'joint2']

        point = JointTrajectoryPoint()
        point.positions = [q1_target, q2_target]
        point.time_from_start = rclpy.duration.Duration(seconds=0.05).to_msg()

        traj_msg.points.append(point)
        self.traj_pub.publish(traj_msg)

    def publish_joint_state(self):
        js_msg = JointState()
        js_msg.header.stamp = self.get_clock().now().to_msg()
        js_msg.name = ['joint1', 'joint2']
        js_msg.position = [self.qpos1, self.qpos2]
        self.joint_state_pub.publish(js_msg)


def main(args=None):
    rclpy.init(args=args)
    node = DriveNode()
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
