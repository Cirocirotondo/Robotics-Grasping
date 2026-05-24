"""
Exactly **5** cartesian moves total (N = 5). Initial EE pose is (ix, iy, iz).

Each move samples dx, dy, dz ~ U([-step_m, step_m]) (default step_m = 0.025 m → ±2.5 cm), plans to
(ix+dx, iy+dy, iz+dz) with fixed orientation, chaining plans via joint states.

Interactive: on startup the node asks **plan** or **execute**. You must **plan** first (stores 5
trajectories + initial joint configuration). **Execute** runs the stored plan; afterward the robot
returns to that initial configuration so the same plan can be executed again. **Plan** again overwrites.

Plans are saved under **plan_cache/** inside the **my_franka_gazebo_moveit** package directory (see
``--plan-cache``). Auto-save after each successful ``plan``; use ``load`` in a new session. Pickle
only from trusted sources.

Requires: move_group running, joint_states, TF (same as moveit_cartesian_step_pymoveit2).
To launch everything in Gazebo, use this package's launch file ``fr3_gazebo_with_controller_moveit.launch.py``.
"""

from __future__ import annotations

import argparse
import copy
import pickle
import random
import sys
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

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
PLAN_FILE_VERSION = 1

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


def _default_plan_cache_path() -> Path:
    """
    Default: ``plan_cache/franka_cartesian_five_moves_plan.pkl`` under **my_franka_gazebo_moveit**
    (workspace install: ``install/my_franka_gazebo_moveit/plan_cache/...``).
    If the package index is unavailable, falls back to the package source tree next to ``setup.py``.
    """
    try:
        from ament_index_python.packages import get_package_prefix

        root = Path(get_package_prefix("my_franka_gazebo_moveit"))
        return (root / "plan_cache" / "franka_cartesian_five_moves_plan.pkl").resolve()
    except Exception:
        pkg_root = Path(__file__).resolve().parent.parent
        return (pkg_root / "plan_cache" / "franka_cartesian_five_moves_plan.pkl").resolve()


def _build_plan_payload(
    trajectories: List[JointTrajectory], initial_joint_positions: List[float]
) -> Dict[str, Any]:
    return {
        "version": PLAN_FILE_VERSION,
        "n_moves": N_MOVES,
        "joint_names": list(FR3_JOINT_NAMES),
        "trajectories": trajectories,
        "initial_joint_positions": list(initial_joint_positions),
    }


def _parse_plan_payload(payload: Any) -> Tuple[List[JointTrajectory], List[float]]:
    if not isinstance(payload, dict):
        raise ValueError("Invalid plan file (expected dict).")
    if payload.get("version") != PLAN_FILE_VERSION:
        raise ValueError(
            f"Unsupported plan file version {payload.get('version')!r} "
            f"(expected {PLAN_FILE_VERSION})."
        )
    if payload.get("n_moves") != N_MOVES:
        raise ValueError(
            f"Plan file has n_moves={payload.get('n_moves')}, expected {N_MOVES}."
        )
    trajs = payload.get("trajectories")
    init_q = payload.get("initial_joint_positions")
    if not isinstance(trajs, list) or len(trajs) != N_MOVES:
        raise ValueError(f"Expected {N_MOVES} trajectories in file.")
    if not isinstance(init_q, list) or len(init_q) != len(FR3_JOINT_NAMES):
        raise ValueError("initial_joint_positions length mismatch.")
    for t in trajs:
        if not isinstance(t, JointTrajectory):
            raise ValueError("Invalid trajectory entry in file.")
    return [copy.deepcopy(t) for t in trajs], [float(x) for x in init_q]


class CartesianFiveMoves(Node):
    """Plans N_MOVES=5 relative goals; stores trajectories; execute replays them."""

    def __init__(
        self,
        group_name: str,
        base_frame: str,
        ee_frame: str,
        step_m: float,
        rng_seed: Optional[int],
        plan_cache_path: Path,
    ):
        super().__init__("move_robot_interactive")

        self.group_name = group_name
        self.base_frame = base_frame
        self.ee_frame = ee_frame
        self.step_m = step_m
        self._rng = random.Random(rng_seed)
        self._plan_cache_path = plan_cache_path

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

        self.moveit2 = MoveIt2(
            node=self,
            joint_names=list(FR3_JOINT_NAMES),
            base_link_name=self.base_frame,
            end_effector_name=self.ee_frame,
            group_name=self.group_name,
        )

        self._trajectories: Optional[List[JointTrajectory]] = None
        self._initial_joint_positions: Optional[List[float]] = None

    def has_stored_plan(self) -> bool:
        return self._trajectories is not None

    def plan(self) -> None:
        """Compute and store N_MOVES trajectories and initial joint positions (overwrites previous)."""
        trajectories, initial_q = self._plan_moves()
        self._trajectories = trajectories
        self._initial_joint_positions = list(initial_q)
        self.get_logger().info(
            f"Stored {N_MOVES} trajectories and initial joint configuration. "
            "You can execute or plan again to overwrite."
        )
        self.save_plan()

    def save_plan(self, path: Optional[Path] = None) -> bool:
        """Write current trajectories and initial joints to disk (pickle)."""
        out = path if path is not None else self._plan_cache_path
        if self._trajectories is None or self._initial_joint_positions is None:
            self.get_logger().warning("No plan in memory to save.")
            return False
        out.parent.mkdir(parents=True, exist_ok=True)
        payload = _build_plan_payload(self._trajectories, self._initial_joint_positions)
        with out.open("wb") as f:
            pickle.dump(payload, f, protocol=pickle.HIGHEST_PROTOCOL)
        self.get_logger().info(f"Plan saved to {out.resolve()}")
        return True

    def load_plan(self, path: Optional[Path] = None) -> bool:
        """Load trajectories and initial joints from disk (pickle)."""
        src = path if path is not None else self._plan_cache_path
        if not src.is_file():
            self.get_logger().error(f"Plan file not found: {src}")
            return False
        with src.open("rb") as f:
            payload = pickle.load(f)
        self._trajectories, self._initial_joint_positions = _parse_plan_payload(payload)
        self.get_logger().info(
            f"Loaded plan from {src.resolve()} ({N_MOVES} moves + initial configuration)."
        )
        return True

    def execute_stored(self) -> None:
        """Execute the last planned trajectories."""
        if self._trajectories is None:
            self.get_logger().error("No trajectories stored (plan first).")
            return
        self.get_logger().info(f"Executing {N_MOVES} stored moves (no re-planning).")
        self._execute_stored(self._trajectories)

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

    def _plan_moves(self) -> Tuple[List[JointTrajectory], List[float]]:
        self.get_logger().info(
            f"Planning {N_MOVES} moves: goals (ix+dx, iy+dy, iz+dz), "
            f"dx,dy,dz ~ U([-{self.step_m:.4f}, {self.step_m:.4f}]) m."
        )

        js0 = self._wait_joint_state()
        pose0 = self.get_current_ee_pose()
        ix = pose0.pose.position.x
        iy = pose0.pose.position.y
        iz = pose0.pose.position.z
        qx = pose0.pose.orientation.x
        qy = pose0.pose.orientation.y
        qz = pose0.pose.orientation.z
        qw = pose0.pose.orientation.w

        start_q = joint_positions_ordered(js0, FR3_JOINT_NAMES)
        initial_q = list(start_q)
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

        return stored, initial_q

    def _return_to_initial_joint_configuration(self) -> None:
        """Plan from current state back to stored planning-time joints (enables replay execute)."""
        if self._initial_joint_positions is None:
            return

        self.get_logger().info(
            "Returning robot to initial joint configuration (for repeatable playback)."
        )
        traj = self.moveit2.plan(
            joint_positions=list(self._initial_joint_positions),
            joint_names=list(FR3_JOINT_NAMES),
            cartesian=False,
        )
        if traj is None:
            self.get_logger().error(
                "Failed to plan trajectory back to initial configuration."
            )
            return

        self.moveit2.execute(copy.deepcopy(traj))
        self.moveit2.wait_until_executed()
        self.get_logger().info("Robot is back at the initial configuration.")

    def _execute_stored(self, trajectories: List[JointTrajectory]) -> None:
        assert len(trajectories) == N_MOVES
        assert self._initial_joint_positions is not None

        self.get_logger().info(
            "Synchronizing to stored initial joint configuration before replay."
        )
        sync_traj = self.moveit2.plan(
            joint_positions=list(self._initial_joint_positions),
            joint_names=list(FR3_JOINT_NAMES),
            cartesian=False,
        )
        if sync_traj is None:
            self.get_logger().warn(
                "Could not plan path to initial configuration; replay may abort if the robot "
                "is not already there."
            )
        else:
            self.moveit2.execute(copy.deepcopy(sync_traj))
            self.moveit2.wait_until_executed()

        for k, traj in enumerate(trajectories):
            self.get_logger().info(f"Execute move {k + 1}/{N_MOVES}")
            self.moveit2.execute(copy.deepcopy(traj))
            self.moveit2.wait_until_executed()
            if k < N_MOVES - 1:
                self.get_logger().info(
                    f"Pause {PAUSE_BETWEEN_MOVES_SEC:.2f} s before next move."
                )
                time.sleep(PAUSE_BETWEEN_MOVES_SEC)

        self.get_logger().info(
            f"Pause {PAUSE_BETWEEN_MOVES_SEC:.2f} s before returning to initial pose."
        )
        time.sleep(PAUSE_BETWEEN_MOVES_SEC)
        self._return_to_initial_joint_configuration()


def _interactive_loop(node: CartesianFiveMoves) -> None:
    print(
        "\nCommands: plan  → compute & store 5 trajectories; save to plan cache file\n"
        "          load  → load plan from file (new session / after restart)\n"
        "          save  → save current plan to file again\n"
        "          execute → sync to start pose, run them, return to initial (repeatable)\n"
        "          quit  → exit\n"
    )

    while True:
        try:
            raw = input(
                "Command [plan / load / save / execute / quit]: "
            ).strip().lower()
        except EOFError:
            print()
            break

        if raw in ("quit", "q", "exit"):
            print("Bye.")
            break

        if raw in ("plan", "p"):
            try:
                node.plan()
                print(
                    f"Planning done. {N_MOVES} trajectories saved to disk.\n"
                )
            except Exception as err:
                print(f"Planning failed: {err}\n", file=sys.stderr)

        elif raw in ("load", "l"):
            try:
                if node.load_plan():
                    print("Plan loaded from file. You can execute.\n")
                else:
                    print("Load failed (see logs).\n")
            except Exception as err:
                print(f"Load failed: {err}\n", file=sys.stderr)

        elif raw in ("save", "s"):
            try:
                if node.save_plan():
                    print("Plan written to file.\n")
                else:
                    print("Nothing to save (plan first).\n")
            except Exception as err:
                print(f"Save failed: {err}\n", file=sys.stderr)

        elif raw in ("execute", "ex", "e", "run"):
            if not node.has_stored_plan():
                print("You have to plan first, or load a plan from file.\n")
                continue
            try:
                node.execute_stored()
                print("Execution finished.\n")
            except Exception as err:
                print(f"Execution failed: {err}\n", file=sys.stderr)

        elif raw == "":
            continue

        else:
            print("Unknown command. Use plan, load, save, execute, or quit.\n")


def main(args=None):
    parser = argparse.ArgumentParser(
        description=(
            "Interactive: plan 5 moves, store trajectories, execute when you want (repeatable)."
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
    _dc = _default_plan_cache_path()
    parser.add_argument(
        "--plan-cache",
        type=str,
        default=str(_dc),
        help=(
            "Path for save/load of planned trajectories "
            f"(default: package plan_cache/ → {_dc})"
        ),
    )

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
            plan_cache_path=Path(parsed.plan_cache).expanduser().resolve(),
        )
        _interactive_loop(node)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
