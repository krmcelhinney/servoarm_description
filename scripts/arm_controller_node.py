#!/usr/bin/env python3
"""
Arm Controller Node for ServoArm

High-level arm controller providing:
- Cartesian position commands
- Simple IK solver (no numpy dependency)
- Motion planning interface
- Gripper control
- Joint limit validation

Features:
- Pure Python IK (no external dependencies)
- Robust edge case handling
- Thread-safe operation
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.callback_groups import ReentrantCallbackGroup
from geometry_msgs.msg import Pose, PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, Bool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
import math
from typing import List, Tuple, Optional, Dict
import threading


class SimpleIKSolver:
    """
    Analytical IK solver for 5-DOF articulated arm.

    Pure Python implementation without external dependencies.

    Arm geometry:
    - Joint 1: Base rotation (yaw around Z)
    - Joint 2: Shoulder pitch (around Y)
    - Joint 3: Elbow pitch (around Y)
    - Joint 4: Wrist pitch (around Y)
    - Joint 5: Wrist roll (around Z)
    """

    # Small value for floating point comparisons
    EPSILON = 1e-10

    def __init__(self, link_lengths: List[float]):
        """
        Initialize IK solver.

        Args:
            link_lengths: [base_height, shoulder, upper_arm, forearm, wrist, gripper]
        """
        if len(link_lengths) < 6:
            raise ValueError("Need 6 link lengths: base, shoulder, upper_arm, forearm, wrist, gripper")

        self.base_height = float(link_lengths[0])
        self.shoulder = float(link_lengths[1])
        self.upper_arm = float(link_lengths[2])
        self.forearm = float(link_lengths[3])
        self.wrist = float(link_lengths[4])
        self.gripper = float(link_lengths[5])

        # Calculate workspace limits
        self.max_reach = self.upper_arm + self.forearm + self.wrist + self.gripper
        self.min_reach = abs(self.upper_arm - self.forearm)

        # Joint limits (radians)
        self.joint_limits = [
            (-2.617, 2.617),   # Joint 1: Base yaw
            (-1.57, 1.57),     # Joint 2: Shoulder pitch
            (-2.356, 2.356),   # Joint 3: Elbow pitch
            (-1.57, 1.57),     # Joint 4: Wrist pitch
            (-3.14, 3.14),     # Joint 5: Wrist roll
        ]

    def _safe_atan2(self, y: float, x: float) -> float:
        """Safe atan2 that handles edge cases."""
        if abs(x) < self.EPSILON and abs(y) < self.EPSILON:
            return 0.0
        return math.atan2(y, x)

    def _safe_acos(self, value: float) -> float:
        """Safe acos that clamps input to valid range."""
        clamped = max(-1.0, min(1.0, value))
        return math.acos(clamped)

    def _clamp_joint(self, joint_idx: int, value: float) -> float:
        """Clamp joint value to its limits."""
        if 0 <= joint_idx < len(self.joint_limits):
            lower, upper = self.joint_limits[joint_idx]
            return max(lower, min(upper, value))
        return value

    def _is_within_limits(self, joints: List[float]) -> bool:
        """Check if all joints are within limits."""
        for i, j in enumerate(joints):
            if i < len(self.joint_limits):
                lower, upper = self.joint_limits[i]
                if j < lower - self.EPSILON or j > upper + self.EPSILON:
                    return False
        return True

    def solve(self, target: Pose, current_joints: Optional[List[float]] = None) -> Optional[List[float]]:
        """
        Solve IK for target end-effector pose.

        Args:
            target: Target pose (position + orientation)
            current_joints: Current joint positions (optional, for redundancy resolution)

        Returns:
            List of joint angles [j1, j2, j3, j4, j5] or None if no solution
        """
        try:
            x = float(target.position.x)
            y = float(target.position.y)
            z = float(target.position.z)

            # Joint 1: Base rotation (handle singularity at origin)
            r_xy = math.sqrt(x * x + y * y)
            if r_xy < self.EPSILON:
                # At origin - use current joint 1 or default to 0
                j1 = current_joints[0] if current_joints else 0.0
            else:
                j1 = self._safe_atan2(y, x)

            # Vertical offset from shoulder joint
            z_eff = z - self.base_height - self.shoulder

            # Distance to wrist center (accounting for wrist + gripper length)
            wrist_offset = self.wrist + self.gripper
            # Project wrist position back from end effector
            r_wrist = max(0.0, r_xy - wrist_offset * 0.3)

            # 2-link IK for shoulder-elbow (upper_arm and forearm)
            L1 = self.upper_arm
            L2 = self.forearm

            # Distance from shoulder to wrist
            d_sq = r_wrist * r_wrist + z_eff * z_eff
            d = math.sqrt(d_sq)

            # Check reachability
            if d > L1 + L2 - self.EPSILON:
                # Target too far - stretch arm as far as possible
                d = L1 + L2 - self.EPSILON
            if d < abs(L1 - L2) + self.EPSILON:
                # Target too close
                return None

            # Elbow angle (joint 3) using law of cosines
            cos_j3 = (d_sq - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
            j3 = self._safe_acos(cos_j3)

            # Shoulder angle (joint 2)
            alpha = self._safe_atan2(z_eff, r_wrist)
            beta_num = L2 * math.sin(j3)
            beta_den = L1 + L2 * math.cos(j3)
            beta = self._safe_atan2(beta_num, beta_den)
            j2 = alpha + beta

            # Wrist pitch (joint 4) - keep end effector level by default
            j4 = -(j2 + j3)

            # Wrist roll (joint 5) - extract from quaternion orientation
            q = target.orientation
            # Calculate yaw from quaternion
            siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            yaw = self._safe_atan2(siny_cosp, cosy_cosp)
            j5 = yaw - j1

            # Normalize j5 to [-pi, pi]
            while j5 > math.pi:
                j5 -= 2.0 * math.pi
            while j5 < -math.pi:
                j5 += 2.0 * math.pi

            # Clamp to joint limits
            solution = [
                self._clamp_joint(0, j1),
                self._clamp_joint(1, j2),
                self._clamp_joint(2, j3),
                self._clamp_joint(3, j4),
                self._clamp_joint(4, j5),
            ]

            return solution

        except Exception:
            return None

    def forward_kinematics(self, joints: List[float]) -> Tuple[List[float], List[List[float]]]:
        """
        Compute forward kinematics.

        Args:
            joints: Joint angles [j1, j2, j3, j4, j5]

        Returns:
            Tuple of (position [x, y, z], rotation matrix 3x3 as nested list)
        """
        if len(joints) < 5:
            return [0.0, 0.0, 0.0], [[1, 0, 0], [0, 1, 0], [0, 0, 1]]

        j1, j2, j3, j4, j5 = joints[:5]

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

        position = [x, y, z]

        # Simplified rotation matrix (yaw only)
        yaw = j1 + j5
        cy, sy = math.cos(yaw), math.sin(yaw)
        rotation = [
            [cy, -sy, 0.0],
            [sy, cy, 0.0],
            [0.0, 0.0, 1.0]
        ]

        return position, rotation


class ArmControllerNode(Node):
    """High-level arm controller node."""

    DEFAULT_LINK_LENGTHS = [0.05, 0.08, 0.10, 0.10, 0.05, 0.08]

    def __init__(self):
        super().__init__("arm_controller")

        self._lock = threading.RLock()

        # Parameters
        self.declare_parameter("link_lengths", self.DEFAULT_LINK_LENGTHS)
        self.declare_parameter("max_velocity", 1.0)
        self.declare_parameter("trajectory_time", 2.0)
        self.declare_parameter("enable_ik_validation", True)

        link_lengths = self.get_parameter("link_lengths").value
        if not link_lengths or len(link_lengths) < 6:
            self.get_logger().warning("Invalid link_lengths, using defaults")
            link_lengths = self.DEFAULT_LINK_LENGTHS

        self.max_velocity = max(0.1, self.get_parameter("max_velocity").value)
        self.trajectory_time = max(0.5, self.get_parameter("trajectory_time").value)
        self.enable_ik_validation = self.get_parameter("enable_ik_validation").value

        # IK solver
        try:
            self.ik_solver = SimpleIKSolver(link_lengths)
            self.get_logger().info("IK solver initialized successfully")
        except Exception as e:
            self.get_logger().error(f"Failed to initialize IK solver: {e}")
            self.ik_solver = None

        # Current state
        self.current_joints: List[float] = [0.0] * 6
        self.gripper_position: float = 0.0

        # Callback group
        callback_group = ReentrantCallbackGroup()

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
            qos,
            callback_group=callback_group
        )

        self.pose_cmd_sub = self.create_subscription(
            PoseStamped,
            "arm_controller/pose_command",
            self._pose_cmd_callback,
            qos,
            callback_group=callback_group
        )

        self.gripper_cmd_sub = self.create_subscription(
            Bool,
            "gripper_controller/open",
            self._gripper_cmd_callback,
            qos,
            callback_group=callback_group
        )

        self.get_logger().info("Arm controller initialized")

    def _joint_state_callback(self, msg: JointState) -> None:
        """Update current joint state."""
        with self._lock:
            joint_map: Dict[str, int] = {name: i for i, name in enumerate(msg.name)}

            for i in range(5):
                joint_name = f"joint_{i+1}"
                if joint_name in joint_map:
                    idx = joint_map[joint_name]
                    if idx < len(msg.position):
                        self.current_joints[i] = msg.position[idx]

            if "gripper_left_joint" in joint_map:
                idx = joint_map["gripper_left_joint"]
                if idx < len(msg.position):
                    self.gripper_position = msg.position[idx]

    def _pose_cmd_callback(self, msg: PoseStamped) -> None:
        """Handle Cartesian pose commands."""
        if self.ik_solver is None:
            self.get_logger().error("IK solver not available")
            return

        with self._lock:
            current = self.current_joints[:5]

        solution = self.ik_solver.solve(msg.pose, current)

        if solution is None:
            self.get_logger().warning("IK solution not found for target pose")
            return

        # Validate solution if enabled
        if self.enable_ik_validation:
            pos, _ = self.ik_solver.forward_kinematics(solution)
            error = math.sqrt(
                (pos[0] - msg.pose.position.x) ** 2 +
                (pos[1] - msg.pose.position.y) ** 2 +
                (pos[2] - msg.pose.position.z) ** 2
            )
            if error > 0.05:  # 5cm tolerance
                self.get_logger().warning(
                    f"IK solution has large error ({error:.3f}m), proceeding anyway"
                )

        # Create trajectory message
        traj = JointTrajectory()
        traj.header.stamp = self.get_clock().now().to_msg()
        traj.header.frame_id = "base_link"
        traj.joint_names = [f"joint_{i+1}" for i in range(5)]

        # Single point trajectory
        point = JointTrajectoryPoint()
        point.positions = solution
        point.velocities = [0.0] * 5
        point.accelerations = [0.0] * 5

        # Calculate duration
        sec = int(self.trajectory_time)
        nanosec = int((self.trajectory_time - sec) * 1e9)
        point.time_from_start = Duration(sec=sec, nanosec=nanosec)

        traj.points = [point]

        self.trajectory_pub.publish(traj)
        self.get_logger().info(
            f"Executing trajectory to position: [{', '.join(f'{j:.3f}' for j in solution)}]"
        )

    def _gripper_cmd_callback(self, msg: Bool) -> None:
        """Handle gripper open/close commands."""
        cmd = Float64MultiArray()

        if msg.data:  # Open
            cmd.data = [0.0]
        else:  # Close
            cmd.data = [-0.02]

        self.gripper_pub.publish(cmd)
        state = "open" if msg.data else "closed"
        self.get_logger().info(f"Gripper command: {state}")

    def go_home(self) -> None:
        """Move arm to home position."""
        traj = JointTrajectory()
        traj.header.stamp = self.get_clock().now().to_msg()
        traj.header.frame_id = "base_link"
        traj.joint_names = [f"joint_{i+1}" for i in range(5)]

        point = JointTrajectoryPoint()
        point.positions = [0.0, 0.0, 0.0, 0.0, 0.0]
        point.velocities = [0.0] * 5
        point.accelerations = [0.0] * 5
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
        node.get_logger().info("Keyboard interrupt received")
    except Exception as e:
        node.get_logger().error(f"Unexpected error: {e}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
