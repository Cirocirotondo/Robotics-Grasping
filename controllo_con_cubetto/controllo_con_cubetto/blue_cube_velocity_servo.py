import argparse
import math
import os

import cv2
import numpy as np
import pinocchio as pin
import rclpy
import xacro
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class BlueCubeVelocityServo(Node):
    def __init__(
        self,
        image_topic: str,
        camera_info_topic: str,
        controller_topic: str,
        ee_frame: str,
        control_period: float,
        pixel_tolerance: float,
        cartesian_gain: float,
        max_cartesian_speed: float,
        max_joint_speed: float,
        command_dt: float,
        damping: float,
        min_area: float,
        x_from_v_sign: float,
        y_from_u_sign: float,
        show_window: bool,
        dry_run: bool,
    ):
        super().__init__("blue_cube_velocity_servo")

        self.joint_names = [
            "fr3_joint1",
            "fr3_joint2",
            "fr3_joint3",
            "fr3_joint4",
            "fr3_joint5",
            "fr3_joint6",
            "fr3_joint7",
        ]

        self.ee_frame = ee_frame
        self.pixel_tolerance = pixel_tolerance
        self.cartesian_gain = cartesian_gain
        self.max_cartesian_speed = max_cartesian_speed
        self.max_joint_speed = max_joint_speed
        self.command_dt = command_dt
        self.damping = damping
        self.min_area = min_area
        self.x_from_v_sign = x_from_v_sign
        self.y_from_u_sign = y_from_u_sign
        self.show_window = show_window
        self.dry_run = dry_run

        self.bridge = CvBridge()
        self.camera_width = None
        self.camera_height = None
        self.latest_centroid = None
        self.latest_area = 0.0
        self.current_q = None

        self.model = self.build_pinocchio_model()
        self.data = self.model.createData()
        self.ee_frame_id = self.model.getFrameId(self.ee_frame)

        self.create_subscription(Image, image_topic, self.image_callback, 10)
        self.create_subscription(CameraInfo, camera_info_topic, self.camera_info_callback, 10)
        self.create_subscription(JointState, "/joint_states", self.joint_state_callback, 20)

        self.command_pub = self.create_publisher(JointTrajectory, controller_topic, 10)
        self.controller_topic = controller_topic
        self.debug_image_pub = self.create_publisher(
            Image,
            "/blue_cube_velocity_servo/debug_image",
            10,
        )
        self.mask_pub = self.create_publisher(
            Image,
            "/blue_cube_velocity_servo/mask",
            10,
        )

        self.timer = self.create_timer(control_period, self.control_once)

        self.get_logger().info(
            "Blue cube velocity servo started: "
            f"ee_frame={self.ee_frame}, control_period={control_period:.3f}s, "
            f"cartesian_gain={self.cartesian_gain:.3f}, "
            f"max_cartesian_speed={self.max_cartesian_speed:.3f} m/s, "
            f"max_joint_speed={self.max_joint_speed:.3f} rad/s, dry_run={self.dry_run}"
        )

    def build_pinocchio_model(self):
        controllo_share = get_package_share_directory("controllo_con_cubetto")
        xacro_path = os.path.join(
            controllo_share,
            "urdf",
            "fr3_gazebo_with_scene_camera.urdf.xacro",
        )
        xml = xacro.process_file(
            xacro_path,
            mappings={
                "robot_type": "fr3",
                "hand": "false",
                "ee_id": "franka_hand",
                "arm_prefix": "",
                "robot_ip": "dont-care",
                "use_fake_hardware": "false",
                "fake_sensor_commands": "false",
                "ros2_control": "true",
                "gazebo": "true",
                "camera_parent_link": "fr3_link8",
                "camera_xyz": "0.04 0 0.08",
                "camera_rpy": "0 -1.5708 2.3562",
            },
        ).toxml()

        model = pin.buildModelFromXML(xml)
        if not model.existFrame(self.ee_frame):
            raise RuntimeError(f"Frame '{self.ee_frame}' not found in Pinocchio model.")
        return model

    def camera_info_callback(self, msg: CameraInfo):
        self.camera_width = msg.width
        self.camera_height = msg.height
        self.get_logger().info(
            f"Camera info received: {self.camera_width}x{self.camera_height}",
            throttle_duration_sec=5.0,
        )

    def joint_state_callback(self, msg: JointState):
        positions_by_name = dict(zip(msg.name, msg.position))
        if not all(name in positions_by_name for name in self.joint_names):
            return
        self.current_q = np.array(
            [positions_by_name[name] for name in self.joint_names],
            dtype=float,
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
            cv2.imshow("blue_cube_velocity_servo", image)
            cv2.imshow("blue_cube_velocity_servo_mask", mask)
            cv2.waitKey(1)

    def damped_pseudoinverse(self, jacobian: np.ndarray):
        task_size = jacobian.shape[0]
        return jacobian.T @ np.linalg.inv(
            jacobian @ jacobian.T + (self.damping**2) * np.eye(task_size)
        )

    def compute_joint_velocity(self, cartesian_velocity_xy: np.ndarray):
        pin.forwardKinematics(self.model, self.data, self.current_q)
        pin.updateFramePlacements(self.model, self.data)
        jacobian = pin.computeFrameJacobian(
            self.model,
            self.data,
            self.current_q,
            self.ee_frame_id,
            pin.ReferenceFrame.LOCAL_WORLD_ALIGNED,
        )

        jacobian_xy = jacobian[:2, :]
        q_dot = self.damped_pseudoinverse(jacobian_xy) @ cartesian_velocity_xy

        max_abs = float(np.max(np.abs(q_dot)))
        if max_abs > self.max_joint_speed:
            q_dot *= self.max_joint_speed / max_abs

        return q_dot

    def publish_joint_command(self, q_next: np.ndarray, q_dot: np.ndarray):
        msg = JointTrajectory()
        # Use stamp=0 so the joint_trajectory_controller starts the command immediately
        # even if sim time and ROS time are not perfectly aligned.
        msg.joint_names = self.joint_names

        point = JointTrajectoryPoint()
        point.positions = q_next.tolist()
        point.velocities = q_dot.tolist()
        point.time_from_start = Duration(
            sec=int(self.command_dt),
            nanosec=int((self.command_dt % 1.0) * 1e9),
        )
        msg.points.append(point)

        self.command_pub.publish(msg)

    def control_once(self):
        if self.latest_centroid is None:
            self.get_logger().warn("Blue cube not detected.", throttle_duration_sec=2.0)
            return
        if self.camera_width is None or self.camera_height is None:
            self.get_logger().warn("Waiting for camera info.", throttle_duration_sec=2.0)
            return
        if self.current_q is None:
            self.get_logger().warn("Waiting for /joint_states.", throttle_duration_sec=2.0)
            return

        u, v = self.latest_centroid
        error_u = u - self.camera_width / 2.0
        error_v = v - self.camera_height / 2.0
        error_norm = math.hypot(error_u, error_v)

        if error_norm <= self.pixel_tolerance:
            self.get_logger().info("Cube is centered; holding current joint command.", throttle_duration_sec=1.0)
            return

        vx = self.x_from_v_sign * self.cartesian_gain * (error_v / max(self.camera_height, 1))
        vy = self.y_from_u_sign * self.cartesian_gain * (error_u / max(self.camera_width, 1))
        cartesian_velocity_xy = np.array([vx, vy], dtype=float)

        speed = float(np.linalg.norm(cartesian_velocity_xy))
        if speed > self.max_cartesian_speed:
            cartesian_velocity_xy *= self.max_cartesian_speed / speed

        q_dot = self.compute_joint_velocity(cartesian_velocity_xy)
        q_next = self.current_q + q_dot * self.command_dt
        q_next = np.clip(q_next, self.model.lowerPositionLimit, self.model.upperPositionLimit)
        delta_q = q_next - self.current_q
        subscriber_count = self.command_pub.get_subscription_count()

        self.get_logger().info(
            f"err_u={error_u:.1f}, err_v={error_v:.1f}, "
            f"v_xy=({cartesian_velocity_xy[0]:.4f}, {cartesian_velocity_xy[1]:.4f}) m/s, "
            f"max|qdot|={np.max(np.abs(q_dot)):.4f} rad/s, "
            f"max|dq|={np.max(np.abs(delta_q)):.5f} rad, "
            f"cmd_subscribers={subscriber_count}",
            throttle_duration_sec=0.5,
        )

        if subscriber_count == 0:
            self.get_logger().warn(
                f"No subscribers on {self.controller_topic}. "
                "Is joint_trajectory_controller active?",
                throttle_duration_sec=2.0,
            )

        if self.dry_run:
            return

        self.publish_joint_command(q_next, q_dot)


def main(args=None):
    parser = argparse.ArgumentParser(
        description="Continuous blue cube visual servo using EE velocity via Jacobian."
    )
    parser.add_argument("--image-topic", default="/camera/image_raw")
    parser.add_argument("--camera-info-topic", default="/camera/camera_info")
    parser.add_argument(
        "--controller-topic",
        default="/joint_trajectory_controller/joint_trajectory",
    )
    parser.add_argument("--ee-frame", default="fr3_link8")
    parser.add_argument("--control-period", type=float, default=0.05)
    parser.add_argument("--command-dt", type=float, default=0.12)
    parser.add_argument("--pixel-tolerance", type=float, default=8.0)
    parser.add_argument("--cartesian-gain", type=float, default=0.35)
    parser.add_argument("--max-cartesian-speed", type=float, default=0.15)
    parser.add_argument("--max-joint-speed", type=float, default=0.8)
    parser.add_argument("--damping", type=float, default=0.03)
    parser.add_argument("--min-area", type=float, default=80.0)
    parser.add_argument("--x-from-v-sign", type=float, default=-1.0)
    parser.add_argument("--y-from-u-sign", type=float, default=-1.0)
    parser.add_argument("--no-window", action="store_true")
    parser.add_argument("--dry-run", action="store_true")

    parsed_args, ros_args = parser.parse_known_args(args=args)
    rclpy.init(args=ros_args)

    node = BlueCubeVelocityServo(
        image_topic=parsed_args.image_topic,
        camera_info_topic=parsed_args.camera_info_topic,
        controller_topic=parsed_args.controller_topic,
        ee_frame=parsed_args.ee_frame,
        control_period=parsed_args.control_period,
        pixel_tolerance=parsed_args.pixel_tolerance,
        cartesian_gain=parsed_args.cartesian_gain,
        max_cartesian_speed=parsed_args.max_cartesian_speed,
        max_joint_speed=parsed_args.max_joint_speed,
        command_dt=parsed_args.command_dt,
        damping=parsed_args.damping,
        min_area=parsed_args.min_area,
        x_from_v_sign=parsed_args.x_from_v_sign,
        y_from_u_sign=parsed_args.y_from_u_sign,
        show_window=not parsed_args.no_window,
        dry_run=parsed_args.dry_run,
    )

    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if not parsed_args.no_window:
            cv2.destroyAllWindows()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
