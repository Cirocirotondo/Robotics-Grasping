"""
Exactly **5** cartesian moves total (N = 5). Initial EE pose is (ix, iy, iz).

Each move samples dx, dy, dz ~ U([-step_m, step_m]) (default step_m = 0.025 m → ±2.5 cm), plans to
(ix+dx, iy+dy, iz+dz) with fixed orientation, chaining plans via joint states. Stores the 5
trajectories, then executes them in order without re-planning.

Requires: move_group running, joint_states, TF (same as moveit_cartesian_step_pymoveit2).
To launch everything in Gazebo, use the provided launch file fr3_gazebo_with_controller_moveit.launch.py
"""

from __future__ import annotations

import argparse
import copy
import random
import time
from typing import List, Optional, Sequence

import rclpy
from geometry_msgs.msg import PoseStamped
from pymoveit2 import MoveIt2
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectory

# Total robot moves: plan 5 trajectories, then execute those 5 (no pools / no multiple sequences).
N_MOVES = 5
PAUSE_BETWEEN_MOVES_SEC = 1.0

FR3_JOINT_NAMES = [
    "fr3_joint1",
    "fr3_joint2",
    "fr3_joint3",
    "fr3_joint4",
    "fr3_joint5",
    "fr3_joint6",
    "fr3_joint7",
]


def joint_positions_ordered(js: JointState, joint_names: Sequence[str]) -> List[float]:
    name_to_q = dict(zip(js.name, js.position))
    return [float(name_to_q[n]) for n in joint_names]


def trajectory_final_positions(traj: JointTrajectory) -> List[float]:
    if not traj.points:
        raise ValueError("Empty trajectory")
    return list(traj.points[-1].positions)


class CartesianFiveMoves(Node):
    """Plans N_MOVES=5 relative goals, stores trajectories, executes them once."""

    def __init__(
        self,
        group_name: str,
        base_frame: str,
        ee_frame: str,
        step_m: float,
        rng_seed: Optional[int],
    ):
        super().__init__("moveit_cartesian_sequence_pool")

        self.group_name = group_name
        self.base_frame = base_frame
        self.ee_frame = ee_frame
        self.step_m = step_m
        self._rng = random.Random(rng_seed)

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

        self.moveit2 = MoveIt2(
            node=self,
            joint_names=list(FR3_JOINT_NAMES),
            base_link_name=self.base_frame,
            end_effector_name=self.ee_frame,
            group_name=self.group_name,
        )

        trajectories = self._plan_moves()
        self.get_logger().info(
            f"Executing {N_MOVES} stored moves (no re-planning)."
        )
        self._execute_stored(trajectories)

    def _wait_joint_state(self, timeout_sec: float = 15.0) -> JointState:
        deadline = self.get_clock().now() + Duration(seconds=timeout_sec)
        while self.get_clock().now() < deadline:
            js = self.moveit2.joint_state
            if js is not None and len(js.name) >= len(FR3_JOINT_NAMES):
                return js
            rclpy.spin_once(self, timeout_sec=0.1)
        raise RuntimeError("Timed out waiting for joint_states.")

    def get_current_ee_pose(self, timeout_sec: float = 8.0) -> PoseStamped:
        deadline = self.get_clock().now() + Duration(seconds=timeout_sec)
        while self.get_clock().now() < deadline:
            try:
                tf = self.buffer.lookup_transform(
                    self.base_frame,
                    self.ee_frame,
                    rclpy.time.Time(),
                )
                pose = PoseStamped()
                pose.header.frame_id = self.base_frame
                pose.header.stamp = self.get_clock().now().to_msg()
                pose.pose.position.x = tf.transform.translation.x
                pose.pose.position.y = tf.transform.translation.y
                pose.pose.position.z = tf.transform.translation.z
                pose.pose.orientation = tf.transform.rotation
                return pose
            except TransformException:
                rclpy.spin_once(self, timeout_sec=0.1)

        raise RuntimeError(
            f"Could not resolve TF from {self.base_frame} to {self.ee_frame}"
        )

    def _plan_pose_goal(
        self,
        start_positions: List[float],
        ix: float,
        iy: float,
        iz: float,
        qx: float,
        qy: float,
        qz: float,
        qw: float,
        dx: float,
        dy: float,
        dz: float,
    ) -> JointTrajectory:
        tx = ix + dx
        ty = iy + dy
        tz = iz + dz

        traj = self.moveit2.plan(
            position=[tx, ty, tz],
            quat_xyzw=[qx, qy, qz, qw],
            start_joint_state=start_positions,
            cartesian=False,
        )
        if traj is None:
            raise RuntimeError(
                f"Planning failed for target ({tx:.4f}, {ty:.4f}, {tz:.4f})."
            )
        return traj

    def _plan_moves(self) -> List[JointTrajectory]:
        self.get_logger().info(
            f"Planning {N_MOVES} moves: goals (ix+dx, iy+dy, iz+dz), "
            f"dx,dy,dz ~ U([-{self.step_m:.4f}, {self.step_m:.4f}]) m."
        )

        js0 = self._wait_joint_state()  # initial joint state (per each joint, name and angle)
        pose0 = self.get_current_ee_pose() # initial end effector pose (x, y, z, qx, qy, qz, qw) relative to base frame
        ix = pose0.pose.position.x
        iy = pose0.pose.position.y
        iz = pose0.pose.position.z
        qx = pose0.pose.orientation.x
        qy = pose0.pose.orientation.y
        qz = pose0.pose.orientation.z
        qw = pose0.pose.orientation.w

        start_q = joint_positions_ordered(js0, FR3_JOINT_NAMES)
        stored: List[JointTrajectory] = []
        cur_q = list(start_q)

        for i in range(N_MOVES):
            # choose the goals
            dx = self._rng.uniform(-self.step_m, self.step_m)
            dy = self._rng.uniform(-self.step_m, self.step_m)
            dz = self._rng.uniform(-self.step_m, self.step_m)

            self.get_logger().info(
                f"Plan move {i + 1}/{N_MOVES}: dx={dx:.5f}, dy={dy:.5f}, dz={dz:.5f} m → "
                f"goal ({ix + dx:.5f}, {iy + dy:.5f}, {iz + dz:.5f})"
            )

            traj = self._plan_pose_goal(
                cur_q, ix, iy, iz, qx, qy, qz, qw, dx, dy, dz
            )
            stored.append(copy.deepcopy(traj))
            cur_q = trajectory_final_positions(traj)

        return stored

    def _execute_stored(self, trajectories: List[JointTrajectory]) -> None:
        assert len(trajectories) == N_MOVES
        for k, traj in enumerate(trajectories):
            self.get_logger().info(f"Execute move {k + 1}/{N_MOVES}")
            self.moveit2.execute(copy.deepcopy(traj))
            self.moveit2.wait_until_executed()
            if k < N_MOVES - 1:
                self.get_logger().info(
                    f"Pause {PAUSE_BETWEEN_MOVES_SEC:.2f} s before next move."
                )
                time.sleep(PAUSE_BETWEEN_MOVES_SEC)


def main(args=None):
    parser = argparse.ArgumentParser(
        description=(
            "Exactly 5 moves: plan to (ix+dx, iy+dy, iz+dz) five times from initial pose, "
            "store trajectories, execute them without re-planning."
        )
    )
    parser.add_argument(
        "--step-m",
        type=float,
        default=0.025,
        help="dx, dy, dz each uniform in [-step-m, step-m] [m]; default 0.025 → ±2.5 cm range",
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=None,
        help="Optional RNG seed for dx, dy, dz sampling",
    )
    parser.add_argument("--group", default="fr3_arm", help="MoveIt planning group")
    parser.add_argument("--base-frame", default="fr3_link0", help="Planning base frame")
    parser.add_argument("--ee-frame", default="fr3_hand_tcp", help="End-effector link")

    parsed, ros_args = parser.parse_known_args(args=args)
    rclpy.init(args=ros_args)

    node = None
    try:
        node = CartesianFiveMoves(
            group_name=parsed.group,
            base_frame=parsed.base_frame,
            ee_frame=parsed.ee_frame,
            step_m=parsed.step_m,
            rng_seed=parsed.seed,
        )
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
