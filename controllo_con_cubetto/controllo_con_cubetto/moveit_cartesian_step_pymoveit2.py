import argparse

import rclpy
from geometry_msgs.msg import PoseStamped
from pymoveit2 import MoveIt2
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

        # FR3 joint names
        joint_names = [
            "fr3_joint1",
            "fr3_joint2",
            "fr3_joint3",
            "fr3_joint4",
            "fr3_joint5",
            "fr3_joint6",
            "fr3_joint7",
        ]

        self.moveit2 = MoveIt2(
            node=self,
            joint_names=joint_names,
            base_link_name=self.base_frame,
            end_effector_name=self.ee_frame,
            group_name=self.group_name,
        )

    def get_current_ee_pose(self, timeout_sec: float = 5.0):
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

    def execute_cartesian_offset(self, dx: float, dy: float, dz: float):
        current_pose = self.get_current_ee_pose()

        target_x = current_pose.pose.position.x + dx
        target_y = current_pose.pose.position.y + dy
        target_z = current_pose.pose.position.z + dz

        qx = current_pose.pose.orientation.x
        qy = current_pose.pose.orientation.y
        qz = current_pose.pose.orientation.z
        qw = current_pose.pose.orientation.w

        self.get_logger().info(
            f"Current EE pose: "
            f"x={current_pose.pose.position.x:.4f}, "
            f"y={current_pose.pose.position.y:.4f}, "
            f"z={current_pose.pose.position.z:.4f}"
        )

        self.get_logger().info(
            f"Target EE pose: "
            f"x={target_x:.4f}, "
            f"y={target_y:.4f}, "
            f"z={target_z:.4f}"
        )

        self.moveit2.move_to_pose(
            position=[target_x, target_y, target_z],
            quat_xyzw=[qx, qy, qz, qw],
            cartesian=False,
        )

        self.moveit2.wait_until_executed()

        self.get_logger().info("Trajectory executed.")


def main(args=None):
    parser = argparse.ArgumentParser(
        description="Move EE by cartesian offset using pymoveit2."
    )

    parser.add_argument(
        "--dx",
        type=float,
        default=-0.05,
        help="Offset in x [m]",
    )

    parser.add_argument(
        "--dy",
        type=float,
        default=0.0,
        help="Offset in y [m]",
    )

    parser.add_argument(
        "--dz",
        type=float,
        default=0.0,
        help="Offset in z [m]",
    )

    parser.add_argument(
        "--group",
        default="fr3_arm",
        help="MoveIt planning group",
    )

    parser.add_argument(
        "--base-frame",
        default="fr3_link0",
        help="Reference frame",
    )

    parser.add_argument(
        "--ee-frame",
        default="fr3_link8",
        help="End-effector frame",
    )

    parsed_args, ros_args = parser.parse_known_args(args=args)

    rclpy.init(args=ros_args)

    node = MoveItCartesianStep(
        group_name=parsed_args.group,
        base_frame=parsed_args.base_frame,
        ee_frame=parsed_args.ee_frame,
    )

    try:
        node.execute_cartesian_offset(
            parsed_args.dx,
            parsed_args.dy,
            parsed_args.dz,
        )

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()