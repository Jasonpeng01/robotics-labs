#!/usr/bin/env python3
"""
Lite3 步态控制器 — 使用 /apply_joint_effort 实现 PD 控制
生成正弦步态让机器狗在地形上行走/爬坡/登阶
Usage: python3 lite3_gait_controller.py <robot_name> <gait_type>
  gait_type: slope | gravel | steps | trot
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from gazebo_msgs.srv import ApplyJointEffort
import math, time, sys

# Joint names per robot (short names, full name = robot_name::short_name)
ACTIVE_JOINTS = ['FL_hip_y', 'FL_knee_j', 'FR_hip_y', 'FR_knee_j',
                 'HL_hip_y', 'HL_knee_j', 'HR_hip_y', 'HR_knee_j']

class Lite3GaitController(Node):
    def __init__(self, robot_name, gait_type='trot'):
        super().__init__(f'{robot_name}_controller')
        self.robot_name = robot_name
        self.gait_type = gait_type

        self.full_joints = [f'{robot_name}::{j}' for j in ACTIVE_JOINTS]

        # Map from short joint name to full name
        self.short_to_full = {j: f'{robot_name}::{j}' for j in ACTIVE_JOINTS}

        # Current joint states (initialized to 0, keyed by FULL name)
        self.joint_positions = {fj: 0.0 for fj in self.full_joints}
        self.joint_velocities = {fj: 0.0 for fj in self.full_joints}
        self.first_update = False

        # PD gains
        self.kp = 25.0
        self.kd = 1.5

        # Subscribe to joint states
        topic = f'/{robot_name}/joint_states'
        self.create_subscription(JointState, topic, self.joint_state_cb, 10)

        # Effort service client
        self.effort_client = self.create_client(ApplyJointEffort, '/apply_joint_effort')
        while not self.effort_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn('Waiting for /apply_joint_effort...')

        # Gait parameters
        self.freq = 1.2  # Hz - slower for visibility
        self.dt = 0.02
        self.start_time = None  # Will set on first joint state received
        self.timer = self.create_timer(self.dt, self.control_loop)

        self.get_logger().info(f'{robot_name} controller ready, gait={gait_type}')

    def joint_state_cb(self, msg):
        if not self.first_update:
            self.start_time = time.time()
            self.first_update = True
            self.get_logger().info(f'First joint state received for {self.robot_name}')
        for name, pos, vel in zip(msg.name, msg.position, msg.velocity):
            # Map short name to full name (e.g. FL_hip_y -> Lite3_slope::FL_hip_y)
            full_name = self.short_to_full.get(name)
            if full_name:
                self.joint_positions[full_name] = pos
                self.joint_velocities[full_name] = vel

    def get_desired(self, t):
        """Generate desired joint positions based on gait type."""
        omega = 2 * math.pi * self.freq
        s1 = max(0, math.sin(omega * t))      # swing phase pair 1 (FL+HR)
        s2 = max(0, math.sin(omega * t + math.pi))  # swing phase pair 2 (FR+HL)

        if self.gait_type == 'slope':
            # 爬坡：身体前倾(~0.2rad)，前腿高抬扒地，后腿蹬
            desired = {
                'FL_hip_y': -0.9 + 0.5 * s1,  'FL_knee_j': 1.2 - 0.6 * s1,
                'FR_hip_y': -0.9 + 0.5 * s2,  'FR_knee_j': 1.2 - 0.6 * s2,
                'HL_hip_y':  0.2 - 0.35 * s2, 'HL_knee_j': 1.9 + 0.35 * s2,
                'HR_hip_y':  0.2 - 0.35 * s1, 'HR_knee_j': 1.9 + 0.35 * s1,
            }
        elif self.gait_type == 'gravel':
            # 碎石：高抬脚慢走，交替蹲姿
            desired = {
                'FL_hip_y': -0.55 + 0.4 * s1, 'FL_knee_j': 1.4 - 0.5 * s1,
                'FR_hip_y':  0.05 + 0.4 * s2, 'FR_knee_j': 1.7 - 0.5 * s2,
                'HL_hip_y':  0.05 - 0.35 * s2, 'HL_knee_j': 1.8 + 0.35 * s2,
                'HR_hip_y': -0.45 - 0.35 * s1, 'HR_knee_j': 1.4 + 0.35 * s1,
            }
        elif self.gait_type == 'steps':
            # 爬台阶：前腿大幅高抬，后腿爆发
            omega_slow = 2 * math.pi * self.freq * 0.6
            s1 = max(0, math.sin(omega_slow * t))
            s2 = max(0, math.sin(omega_slow * t + math.pi))
            desired = {
                'FL_hip_y': -1.9 + 0.7 * s1,  'FL_knee_j': 0.5 - 0.35 * s1,
                'FR_hip_y': -1.9 + 0.7 * s2,  'FR_knee_j': 0.5 - 0.35 * s2,
                'HL_hip_y':  0.35 - 0.45 * s2, 'HL_knee_j': 2.2 + 0.5 * s2,
                'HR_hip_y':  0.35 - 0.45 * s1, 'HR_knee_j': 2.2 + 0.5 * s1,
            }
        else:  # trot
            desired = {
                'FL_hip_y': -0.5 + 0.4 * s1,  'FL_knee_j': 1.5 - 0.5 * s1,
                'FR_hip_y':  0.0 + 0.4 * s2,  'FR_knee_j': 1.5 - 0.5 * s2,
                'HL_hip_y':  0.05 - 0.35 * s2, 'HL_knee_j': 1.7 + 0.35 * s2,
                'HR_hip_y': -0.4 - 0.35 * s1, 'HR_knee_j': 1.5 + 0.35 * s1,
            }

        result = {}
        for jn in self.full_joints:
            short = jn.split('::')[-1]
            result[jn] = desired.get(short, 0.0)
        return result

    def control_loop(self):
        if not self.first_update:
            return  # Wait for first joint state

        t = time.time() - self.start_time
        desired = self.get_desired(t)

        for jn in self.full_joints:
            pos = self.joint_positions.get(jn, 0.0)
            vel = self.joint_velocities.get(jn, 0.0)
            target = desired.get(jn, 0.0)

            error = target - pos
            effort = self.kp * error - self.kd * vel
            effort = max(-40, min(40, effort))  # Clamp

            if abs(effort) > 0.02:
                req = ApplyJointEffort.Request()
                req.joint_name = jn
                req.effort = float(effort)
                req.start_time.sec = 0
                req.start_time.nanosec = 0
                req.duration.sec = 0
                req.duration.nanosec = int(self.dt * 1.5 * 1e9)
                self.effort_client.call_async(req)


def main():
    rclpy.init(args=sys.argv)
    robot_name = sys.argv[1] if len(sys.argv) > 1 else 'Lite3'
    gait_type = sys.argv[2] if len(sys.argv) > 2 else 'trot'
    controller = Lite3GaitController(robot_name, gait_type)
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
