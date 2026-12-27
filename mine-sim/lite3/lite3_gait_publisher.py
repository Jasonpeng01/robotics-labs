#!/usr/bin/env python3
"""
Lite3 步态轨迹发布器 — 使用 libgazebo_ros_joint_pose_trajectory 插件
发送 JointTrajectory 消息控制关节位置
Usage: python3 lite3_gait_publisher.py <robot_name> <gait_type>
"""
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import math, sys, time

ACTIVE_JOINTS = ['FL_hip_y', 'FL_knee_j', 'FR_hip_y', 'FR_knee_j',
                 'HL_hip_y', 'HL_knee_j', 'HR_hip_y', 'HR_knee_j']

class Lite3GaitPublisher(Node):
    def __init__(self, robot_name, gait_type='trot'):
        super().__init__(f'{robot_name}_gait_pub')
        self.robot_name = robot_name
        self.gait_type = gait_type

        # Publisher - uses the default topic: /{namespace}/set_joint_trajectory
        topic = f'/{robot_name}/set_joint_trajectory'
        self.pub = self.create_publisher(JointTrajectory, topic, 10)
        self.get_logger().info(f'Publishing to {topic}')

        # Gait parameters
        self.freq = 1.0  # Hz
        self.period = 1.0 / self.freq
        self.start_time = time.time()

        # Timer - publish at 20Hz
        self.timer = self.create_timer(0.05, self.publish_gait)

    def get_joint_positions(self, t):
        omega = 2 * math.pi * self.freq
        s1 = max(0, math.sin(omega * t))
        s2 = max(0, math.sin(omega * t + math.pi))

        if self.gait_type == 'slope':
            return {
                'FL_hip_y': -0.9 + 0.5 * s1,  'FL_knee_j': 1.2 - 0.6 * s1,
                'FR_hip_y': -0.9 + 0.5 * s2,  'FR_knee_j': 1.2 - 0.6 * s2,
                'HL_hip_y':  0.2 - 0.35 * s2, 'HL_knee_j': 1.9 + 0.35 * s2,
                'HR_hip_y':  0.2 - 0.35 * s1, 'HR_knee_j': 1.9 + 0.35 * s1,
            }
        elif self.gait_type == 'gravel':
            return {
                'FL_hip_y': -0.55 + 0.4 * s1, 'FL_knee_j': 1.4 - 0.5 * s1,
                'FR_hip_y':  0.05 + 0.4 * s2, 'FR_knee_j': 1.7 - 0.5 * s2,
                'HL_hip_y':  0.05 - 0.35 * s2, 'HL_knee_j': 1.8 + 0.35 * s2,
                'HR_hip_y': -0.45 - 0.35 * s1, 'HR_knee_j': 1.4 + 0.35 * s1,
            }
        elif self.gait_type == 'steps':
            omega_slow = 2 * math.pi * 0.6
            s1 = max(0, math.sin(omega_slow * t))
            s2 = max(0, math.sin(omega_slow * t + math.pi))
            return {
                'FL_hip_y': -1.9 + 0.7 * s1,  'FL_knee_j': 0.5 - 0.35 * s1,
                'FR_hip_y': -1.9 + 0.7 * s2,  'FR_knee_j': 0.5 - 0.35 * s2,
                'HL_hip_y':  0.35 - 0.45 * s2, 'HL_knee_j': 2.2 + 0.5 * s2,
                'HR_hip_y':  0.35 - 0.45 * s1, 'HR_knee_j': 2.2 + 0.5 * s1,
            }
        else:  # trot
            return {
                'FL_hip_y': -0.5 + 0.4 * s1,  'FL_knee_j': 1.5 - 0.5 * s1,
                'FR_hip_y':  0.0 + 0.4 * s2,  'FR_knee_j': 1.5 - 0.5 * s2,
                'HL_hip_y':  0.05 - 0.35 * s2, 'HL_knee_j': 1.7 + 0.35 * s2,
                'HR_hip_y': -0.4 - 0.35 * s1, 'HR_knee_j': 1.5 + 0.35 * s1,
            }

    def publish_gait(self):
        t = time.time() - self.start_time
        positions = self.get_joint_positions(t)

        msg = JointTrajectory()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = ACTIVE_JOINTS

        # Single point trajectory (next target in 0.1s)
        point = JointTrajectoryPoint()
        for jn in ACTIVE_JOINTS:
            point.positions.append(float(positions[jn]))
        point.time_from_start.sec = 0
        point.time_from_start.nanosec = 100_000_000  # 0.1s

        msg.points.append(point)
        self.pub.publish(msg)


def main():
    import sys
    rclpy.init(args=sys.argv)
    robot_name = sys.argv[1] if len(sys.argv) > 1 else 'Lite3'
    gait_type = sys.argv[2] if len(sys.argv) > 2 else 'trot'
    node = Lite3GaitPublisher(robot_name, gait_type)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
