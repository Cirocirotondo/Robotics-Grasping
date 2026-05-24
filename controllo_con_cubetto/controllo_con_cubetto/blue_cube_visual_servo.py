import argparse
import math
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from pymoveit2 import MoveIt2
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener


class BlueCubeVisualServo(Node):
    def __init__(
        self,
        group_name: str,
        base_frame: str,
        ee_frame: str,
        image_topic: str,
        camera_info_topic: str,
        control_period: float,
        pixel_tolerance: float,
        gain: float,
        max_step: float,
        min_area: float,
        x_from_v_sign: float,
        y_from_u_sign: float,
        show_window: bool,
        dry_run: bool,
        joint_state_timeout: float,
        cartesian: bool,
    ):
        super().__init__("blue_cube_visual_servo")

        self.group_name = group_name
        self.base_frame = base_frame
        self.ee_frame = ee_frame
        self.pixel_tolerance = pixel_tolerance
        self.gain = gain
        self.max_step = max_step
        self.min_area = min_area
        self.x_from_v_sign = x_from_v_sign
        self.y_from_u_sign = y_from_u_sign
        self.show_window = show_window
        self.dry_run = dry_run
        self.joint_state_timeout = joint_state_timeout
        self.cartesian = cartesian

        self.bridge = CvBridge()
        self.camera_width = None
        self.camera_height = None
        self.fx = None
        self.fy = None
        self.latest_centroid = None
        self.latest_area = 0.0
        self.is_executing = False

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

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

        self.create_subscription(Image, image_topic, self.image_callback, 10)
        self.create_subscription(CameraInfo, camera_info_topic, self.camera_info_callback, 10)

        self.debug_image_pub = self.create_publisher(
            Image,
            "/blue_cube_visual_servo/debug_image",
            10,
        )
        self.mask_pub = self.create_publisher(
            Image,
            "/blue_cube_visual_servo/mask",
            10,
        )

        self.get_logger().info(
            "Blue cube visual servo started: "
            f"base_frame={self.base_frame}, ee_frame={self.ee_frame}, "
            f"control_period={control_period:.2f}s, max_step={self.max_step:.3f}m, "
            f"joint_state_timeout={self.joint_state_timeout:.2f}s, "
            f"cartesian={self.cartesian}, dry_run={self.dry_run}"
        )

    def camera_info_callback(self, msg: CameraInfo):
        self.camera_width = msg.width
        self.camera_height = msg.height
        self.fx = msg.k[0]
        self.fy = msg.k[4]
        self.get_logger().info(
            f"Camera info received: {self.camera_width}x{self.camera_height}, "
            f"fx={self.fx:.1f}, fy={self.fy:.1f}",
            throttle_duration_sec=5.0,
        )

    def image_callback(self, msg: Image):
        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        lower_blue = np.array([100, 80, 40], dtype=np.uint8)
        upper_blue = np.array([135, 255, 255], dtype=np.uint8)
        mask = cv2.inRange(hsv, lower_blue, upper_blue)

        kernel = np.ones((5, 5), dtype=np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        self.latest_centroid = None
        self.latest_area = 0.0

        if contours:
            contour = max(contours, key=cv2.contourArea)
            area = float(cv2.contourArea(contour))

            if area >= self.min_area:
                moments = cv2.moments(contour)
                if moments["m00"] > 0.0:
                    u = float(moments["m10"] / moments["m00"])
                    v = float(moments["m01"] / moments["m00"])
                    self.latest_centroid = (u, v)
                    self.latest_area = area

                    x, y, w, h = cv2.boundingRect(contour)
                    cv2.rectangle(image, (x, y), (x + w, y + h), (0, 255, 0), 2)
                    cv2.circle(image, (int(u), int(v)), 5, (0, 0, 255), -1)

        height, width = image.shape[:2]
        cv2.drawMarker(
            image,
            (width // 2, height // 2),
            (255, 255, 255),
            markerType=cv2.MARKER_CROSS,
            markerSize=24,
            thickness=2,
        )

        self.debug_image_pub.publish(self.bridge.cv2_to_imgmsg(image, encoding="bgr8"))
        self.mask_pub.publish(self.bridge.cv2_to_imgmsg(mask, encoding="mono8"))

        if self.show_window:
            cv2.imshow("blue_cube_visual_servo", image)
            cv2.imshow("blue_cube_visual_servo_mask", mask)
            cv2.waitKey(1)

    def get_current_ee_pose(self):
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

    def wait_for_fresh_joint_state(self):
        self.moveit2.reset_new_joint_state_checker()
        deadline = time.monotonic() + self.joint_state_timeout

        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.moveit2.new_joint_state_available and self.moveit2.joint_state is not None:
                joint_state = self.moveit2.joint_state
                positions_by_name = dict(zip(joint_state.name, joint_state.position))
                seed = [
                    positions_by_name[name]
                    for name in self.moveit2.joint_names
                    if name in positions_by_name
                ]
                self.get_logger().info(
                    "Using current /joint_states as MoveIt start state seed: "
                    + ", ".join(f"{value:.3f}" for value in seed)
                )
                return True

        self.get_logger().warn(
            "No fresh /joint_states received before planning; "
            "MoveIt may use an old or missing start state."
        )
        return self.moveit2.joint_state is not None

    def control_once(self):
        if self.is_executing:
            return

        if self.latest_centroid is None:
            self.get_logger().warn("Blue cube not detected.", throttle_duration_sec=2.0)
            return

        if self.camera_width is None or self.camera_height is None:
            self.get_logger().warn("Waiting for camera info.", throttle_duration_sec=2.0)
            return

        u, v = self.latest_centroid
        center_u = self.camera_width / 2.0
        center_v = self.camera_height / 2.0
        error_u = u - center_u
        error_v = v - center_v
        error_norm = math.hypot(error_u, error_v)

        self.get_logger().info(
            f"Blue cube centroid: u={u:.1f}, v={v:.1f}, "
            f"err_u={error_u:.1f}, err_v={error_v:.1f}, area={self.latest_area:.1f}"
        )

        if error_norm <= self.pixel_tolerance:
            self.get_logger().info("Cube is centered. Holding current altitude.")
            return

        dx = self.x_from_v_sign * self.gain * (error_v / max(self.camera_height, 1))
        dy = self.y_from_u_sign * self.gain * (error_u / max(self.camera_width, 1))
        dx = float(np.clip(dx, -self.max_step, self.max_step))
        dy = float(np.clip(dy, -self.max_step, self.max_step))

        if abs(dx) < 1e-4 and abs(dy) < 1e-4:
            self.get_logger().info(
                f"Computed step is tiny: dx={dx:.5f}, dy={dy:.5f}; skipping.",
                throttle_duration_sec=2.0,
            )
            return

        try:
            current_pose = self.get_current_ee_pose()
            target_x = current_pose.pose.position.x + dx
            target_y = current_pose.pose.position.y + dy
            target_z = current_pose.pose.position.z
            quat = current_pose.pose.orientation

            self.get_logger().info(
                f"Commanding XY step: dx={dx:.4f}, dy={dy:.4f}, keep z={target_z:.4f}"
            )

            if self.dry_run:
                self.get_logger().info(
                    f"Dry run: target x={target_x:.4f}, y={target_y:.4f}, z={target_z:.4f}"
                )
                return

            self.is_executing = True
            if not self.wait_for_fresh_joint_state():
                self.get_logger().error("Cannot command motion without a joint state seed.")
                return

            self.moveit2.move_to_pose(
                position=[target_x, target_y, target_z],
                quat_xyzw=[quat.x, quat.y, quat.z, quat.w],
                cartesian=self.cartesian,
            )
            self.moveit2.wait_until_executed()

        except Exception as exc:
            self.get_logger().error(f"Visual servo step failed: {exc}")

        finally:
            self.is_executing = False


def main(args=None):
    parser = argparse.ArgumentParser(
        description="Center the blue cube in the wrist camera by moving the FR3 in XY."
    )
    parser.add_argument("--group", default="fr3_arm", help="MoveIt planning group")
    parser.add_argument("--base-frame", default="fr3_link0", help="Planning base frame")
    parser.add_argument("--ee-frame", default="fr3_link8", help="End-effector frame")
    parser.add_argument("--image-topic", default="/camera/image_raw", help="Camera image topic")
    parser.add_argument(
        "--camera-info-topic",
        default="/camera/camera_info",
        help="Camera info topic",
    )
    parser.add_argument("--control-period", type=float, default=1.0, help="Seconds")
    parser.add_argument("--pixel-tolerance", type=float, default=12.0, help="Pixels")
    parser.add_argument("--gain", type=float, default=0.3, help="Meters per normalized image error")
    parser.add_argument("--max-step", type=float, default=0.3, help="Max XY step per command [m]")
    parser.add_argument("--min-area", type=float, default=80.0, help="Minimum blue contour area [px]")
    parser.add_argument(
        "--x-from-v-sign",
        type=float,
        default=-1.0,
        help="Sign mapping image vertical error to robot X motion.",
    )
    parser.add_argument(
        "--y-from-u-sign",
        type=float,
        default=-1.0,
        help="Sign mapping image horizontal error to robot Y motion.",
    )
    parser.add_argument(
        "--no-window",
        action="store_true",
        help="Disable OpenCV debug windows.",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Compute and print servo commands without sending them to MoveIt.",
    )
    parser.add_argument(
        "--joint-state-timeout",
        type=float,
        default=1.0,
        help="Seconds to wait for a fresh /joint_states message before planning.",
    )
    parser.add_argument(
        "--no-cartesian",
        action="store_true",
        help="Use normal MoveIt pose planning instead of Cartesian planning.",
    )

    parsed_args, ros_args = parser.parse_known_args(args=args)

    rclpy.init(args=ros_args)
    node = BlueCubeVisualServo(
        group_name=parsed_args.group,
        base_frame=parsed_args.base_frame,
        ee_frame=parsed_args.ee_frame,
        image_topic=parsed_args.image_topic,
        camera_info_topic=parsed_args.camera_info_topic,
        control_period=parsed_args.control_period,
        pixel_tolerance=parsed_args.pixel_tolerance,
        gain=parsed_args.gain,
        max_step=parsed_args.max_step,
        min_area=parsed_args.min_area,
        x_from_v_sign=parsed_args.x_from_v_sign,
        y_from_u_sign=parsed_args.y_from_u_sign,
        show_window=not parsed_args.no_window,
        dry_run=parsed_args.dry_run,
        joint_state_timeout=parsed_args.joint_state_timeout,
        cartesian=not parsed_args.no_cartesian,
    )

    try:
        last_control_time = 0.0
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)

            now = time.monotonic()
            if now - last_control_time >= parsed_args.control_period:
                node.control_once()
                last_control_time = now
    finally:
        node.destroy_node()
        if not parsed_args.no_window:
            cv2.destroyAllWindows()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
