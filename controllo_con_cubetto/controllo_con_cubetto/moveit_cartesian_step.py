import argparse

import rclpy
from geometry_msgs.msg import PoseStamped
from moveit.planning import MoveItPy
from rclpy.duration import Duration
from rclpy.node import Node
from tf2_ros import Buffer, TransformException, TransformListener


class MoveItCartesianStep(Node):
    def __init__(self, group_name: str, base_frame: str, ee_frame: str):
        super().__init__("moveit_cartesian_step")
        self.group_name = group_name
        self.base_frame = base_frame
        self.ee_frame = ee_frame

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

        self.moveit = MoveItPy(node_name="moveit_py_cartesian_step")
        self.planning_component = self.moveit.get_planning_component(group_name)

    def get_current_ee_pose(self, timeout_sec: float = 5.0):
        deadline = self.get_clock().now() + Duration(seconds=timeout_sec)
        while self.get_clock().now() < deadline:
            try:
                tf = self.buffer.lookup_transform(
                    self.base_frame, self.ee_frame, rclpy.time.Time()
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

    def execute_cartesian_offset(self, dx: float, dy: float, dz: float):
        current_pose = self.get_current_ee_pose()

        target = PoseStamped()
        target.header.frame_id = current_pose.header.frame_id
        target.header.stamp = self.get_clock().now().to_msg()
        target.pose.position.x = current_pose.pose.position.x + dx
        target.pose.position.y = current_pose.pose.position.y + dy
        target.pose.position.z = current_pose.pose.position.z + dz
        target.pose.orientation = current_pose.pose.orientation

        self.get_logger().info(
            f"Current EE pose: x={current_pose.pose.position.x:.4f}, "
            f"y={current_pose.pose.position.y:.4f}, "
            f"z={current_pose.pose.position.z:.4f}"
        )
        self.get_logger().info(
            f"Target EE pose: x={target.pose.position.x:.4f}, "
            f"y={target.pose.position.y:.4f}, "
            f"z={target.pose.position.z:.4f}"
        )

        self.planning_component.set_start_state_to_current_state()
        self.planning_component.set_goal_state(
            pose_stamped_msg=target,
            pose_link=self.ee_frame,
        )

        plan_result = self.planning_component.plan()
        if not plan_result:
            raise RuntimeError("MoveIt planning failed (empty result).")

        trajectory = getattr(plan_result, "trajectory", plan_result)
        try:
            self.moveit.execute(trajectory, controllers=[])
        except TypeError:
            self.moveit.execute(trajectory)

        self.get_logger().info("Trajectory sent for execution.")


def main(args=None):
    parser = argparse.ArgumentParser(
        description="Move EE by cartesian offset (x+dx, y+dy, z+dz) using MoveItPy."
    )
    parser.add_argument("--dx", type=float, default=0.05, help="Offset in x [m]")
    parser.add_argument("--dy", type=float, default=0.0, help="Offset in y [m]")
    parser.add_argument("--dz", type=float, default=0.0, help="Offset in z [m]")
    parser.add_argument("--group", default="fr3_arm", help="MoveIt planning group")
    parser.add_argument(
        "--base-frame", default="fr3_link0", help="Reference frame for target pose"
    )
    parser.add_argument(
        "--ee-frame",
        default="fr3_link8",
        help="End-effector link used for planning goal",
    )

    parsed_args, ros_args = parser.parse_known_args(args=args)
    rclpy.init(args=ros_args)

    node = MoveItCartesianStep(
        group_name=parsed_args.group,
        base_frame=parsed_args.base_frame,
        ee_frame=parsed_args.ee_frame,
    )

    try:
        node.execute_cartesian_offset(parsed_args.dx, parsed_args.dy, parsed_args.dz)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
