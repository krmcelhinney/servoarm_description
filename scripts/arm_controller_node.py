#!/usr/bin/env python3
"""
Arm Controller Node for ServoArm

High-level arm controller providing:
- Cartesian position commands
- Simple IK solver
- Motion planning interface
- Gripper control
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Pose, Point, PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, Bool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
import math
import numpy as np
from typing import List, Tuple, Optional


class SimpleIKSolver:
    """
    Analytical IK solver for 5-DOF articulated arm.

    Arm geometry:
    - Joint 1: Base rotation (yaw)
    - Joint 2: Shoulder pitch
    - Joint 3: Elbow pitch
    - Joint 4: Wrist pitch
    - Joint 5: Wrist roll
    """

    def __init__(self, link_lengths: List[float]):
        """
        Initialize IK solver.

        Args:
            link_lengths: [base_height, shoulder, upper_arm, forearm, wrist, gripper]
        """
        self.L = link_lengths
        self.base_height = link_lengths[0]  # 0.05
        self.shoulder = link_lengths[1]     # 0.08
        self.upper_arm = link_lengths[2]    # 0.10
        self.forearm = link_lengths[3]      # 0.10
        self.wrist = link_lengths[4]        # 0.05
        self.gripper = link_lengths[5]      # 0.08

    def solve(self, target: Pose, current_joints: List[float]) -> Optional[List[float]]:
        """
        Solve IK for target end-effector pose.

        Args:
            target: Target pose (position + orientation)
            current_joints: Current joint positions for redundancy resolution

        Returns:
            List of joint angles [j1, j2, j3, j4, j5] or None if no solution
        """
        x = target.position.x
        y = target.position.y
        z = target.position.z

        # Joint 1: Base rotation
        j1 = math.atan2(y, x)

        # Distance in XY plane
        r = math.sqrt(x*x + y*y)

        # Vertical offset from shoulder
        z_eff = z - self.base_height - self.shoulder

        # Distance to wrist (accounting for wrist + gripper length)
        wrist_offset = self.wrist + self.gripper
        r_wrist = r - wrist_offset * 0.3  # Approximate wrist position

        # 2-link IK for shoulder-elbow
        L1 = self.upper_arm
        L2 = self.forearm

        d = math.sqrt(r_wrist*r_wrist + z_eff*z_eff)

        # Check reachability
        if d > L1 + L2 or d < abs(L1 - L2):
            return None

        # Elbow angle (joint 3)
        cos_j3 = (d*d - L1*L1 - L2*L2) / (2 * L1 * L2)
        cos_j3 = max(-1, min(1, cos_j3))  # Clamp for numerical stability

        j3 = math.acos(cos_j3)  # Elbow down configuration

        # Shoulder angle (joint 2)
        alpha = math.atan2(z_eff, r_wrist)
        beta = math.atan2(L2 * math.sin(j3), L1 + L2 * math.cos(j3))
        j2 = alpha + beta

        # Wrist pitch (joint 4) - keep end effector level
        j4 = -(j2 + j3)

        # Wrist roll (joint 5) - from orientation
        # Extract yaw from quaternion
        q = target.orientation
        siny = 2 * (q.w * q.z + q.x * q.y)
        cosy = 1 - 2 * (q.y * q.y + q.z * q.z)
        j5 = math.atan2(siny, cosy) - j1

        return [j1, j2, j3, j4, j5]

    def forward_kinematics(self, joints: List[float]) -> Tuple[np.ndarray, np.ndarray]:
        """
        Compute forward kinematics.

        Args:
            joints: Joint angles [j1, j2, j3, j4, j5]

        Returns:
            Tuple of (position xyz, rotation matrix)
        """
        j1, j2, j3, j4, j5 = joints

        # Base rotation
        c1, s1 = math.cos(j1), math.sin(j1)

        # Cumulative pitch angle
        pitch = j2 + j3 + j4

        # End effector position
        reach = (self.upper_arm * math.cos(j2) +
                self.forearm * math.cos(j2 + j3) +
                (self.wrist + self.gripper) * math.cos(pitch))

        height = (self.base_height + self.shoulder +
                 self.upper_arm * math.sin(j2) +
                 self.forearm * math.sin(j2 + j3) +
                 (self.wrist + self.gripper) * math.sin(pitch))

        x = reach * c1
        y = reach * s1
        z = height

        position = np.array([x, y, z])

        # Simplified rotation (just yaw)
        yaw = j1 + j5
        rotation = np.array([
            [math.cos(yaw), -math.sin(yaw), 0],
            [math.sin(yaw), math.cos(yaw), 0],
            [0, 0, 1]
        ])

        return position, rotation


class ArmControllerNode(Node):
    """High-level arm controller node."""

    def __init__(self):
        super().__init__("arm_controller")

        # Parameters
        self.declare_parameter("link_lengths", [0.05, 0.08, 0.10, 0.10, 0.05, 0.08])
        self.declare_parameter("max_velocity", 1.0)
        self.declare_parameter("trajectory_time", 2.0)

        link_lengths = self.get_parameter("link_lengths").value
        self.max_velocity = self.get_parameter("max_velocity").value
        self.trajectory_time = self.get_parameter("trajectory_time").value

        # IK solver
        self.ik_solver = SimpleIKSolver(link_lengths)

        # Current state
        self.current_joints = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.gripper_position = 0.0

        # QoS
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        # Publishers
        self.trajectory_pub = self.create_publisher(
            JointTrajectory,
            "arm_controller/joint_trajectory",
            qos
        )

        self.gripper_pub = self.create_publisher(
            Float64MultiArray,
            "gripper_controller/commands",
            qos
        )

        # Subscribers
        self.joint_state_sub = self.create_subscription(
            JointState,
            "joint_states",
            self._joint_state_callback,
            qos
        )

        self.pose_cmd_sub = self.create_subscription(
            PoseStamped,
            "arm_controller/pose_command",
            self._pose_cmd_callback,
            qos
        )

        self.gripper_cmd_sub = self.create_subscription(
            Bool,
            "gripper_controller/open",
            self._gripper_cmd_callback,
            qos
        )

        self.get_logger().info("Arm controller initialized")

    def _joint_state_callback(self, msg: JointState):
        """Update current joint state."""
        joint_map = {name: i for i, name in enumerate(msg.name)}

        for i in range(5):
            joint_name = f"joint_{i+1}"
            if joint_name in joint_map:
                self.current_joints[i] = msg.position[joint_map[joint_name]]

        if "gripper_left_joint" in joint_map:
            self.gripper_position = msg.position[joint_map["gripper_left_joint"]]

    def _pose_cmd_callback(self, msg: PoseStamped):
        """Handle Cartesian pose commands."""
        solution = self.ik_solver.solve(msg.pose, self.current_joints[:5])

        if solution is None:
            self.get_logger().warn("IK solution not found for target pose")
            return

        # Create trajectory message
        traj = JointTrajectory()
        traj.header.stamp = self.get_clock().now().to_msg()
        traj.joint_names = [f"joint_{i+1}" for i in range(5)]

        # Single point trajectory
        point = JointTrajectoryPoint()
        point.positions = solution
        point.velocities = [0.0] * 5
        point.time_from_start = Duration(sec=int(self.trajectory_time),
                                         nanosec=int((self.trajectory_time % 1) * 1e9))
        traj.points = [point]

        self.trajectory_pub.publish(traj)
        self.get_logger().info(f"Executing trajectory to position: {solution}")

    def _gripper_cmd_callback(self, msg: Bool):
        """Handle gripper open/close commands."""
        cmd = Float64MultiArray()

        if msg.data:  # Open
            cmd.data = [0.0]
        else:  # Close
            cmd.data = [-0.02]

        self.gripper_pub.publish(cmd)
        state = "open" if msg.data else "closed"
        self.get_logger().info(f"Gripper command: {state}")

    def go_home(self):
        """Move arm to home position."""
        traj = JointTrajectory()
        traj.header.stamp = self.get_clock().now().to_msg()
        traj.joint_names = [f"joint_{i+1}" for i in range(5)]

        point = JointTrajectoryPoint()
        point.positions = [0.0, 0.0, 0.0, 0.0, 0.0]
        point.velocities = [0.0] * 5
        point.time_from_start = Duration(sec=2, nanosec=0)
        traj.points = [point]

        self.trajectory_pub.publish(traj)
        self.get_logger().info("Moving to home position")


def main(args=None):
    rclpy.init(args=args)
    node = ArmControllerNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
