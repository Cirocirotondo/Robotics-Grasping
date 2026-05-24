import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from moveit.core.robot_state import RobotState
from moveit.planning import MoveItPy
from rclpy.node import Node
from scipy.spatial.transform import Rotation as R
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Float64MultiArray


class Controller(Node):
    def __init__(self):
        super().__init__("controller")

        # Bridge ROS <-> OpenCV
        self.bridge = CvBridge()

        # MoveItPy
        self.moveit_py = MoveItPy(node_name="moveit_py")
        self.robot_model = self.moveit_py.get_robot_model()
        self.robot_state = RobotState(self.robot_model)

        # Parametri robot
        self.group_name = "fr3_arm"      # Verificare nel file SRDF
        self.link_name = "camera_link"   # Link di cui usare posa e Jacobiano

        # Variabili interne
        self.pos_d = None
        self.quat_des = None
        self.camera_matrix = None
        self.u = None
        self.v = None
        self.l = 1.0  # profondità fittizia usata nella backprojection

        # Ultimo joint state ricevuto
        self.current_joint_names = None
        self.current_joint_positions = None

        # Subscriber
        self.image_sub = self.create_subscription(
            Image,
            "/camera/image_raw",
            self.camera_callback,
            10,
        )

        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            "/camera/camera_info",
            self.camera_info_callback,
            10,
        )

        self.joint_state_sub = self.create_subscription(
            JointState,
            "/joint_states",
            self.joint_state_callback,
            10,
        )

        # Publisher
        self.cmd_publisher_ = self.create_publisher(
            Float64MultiArray,
            "/forward_position_controller/commands",
            10,
        )

    def camera_info_callback(self, camera_info: CameraInfo):
        if self.camera_matrix is None:
            self.camera_matrix = np.array(camera_info.K, dtype=float).reshape(3, 3)

        if self.quat_des is None:
            r_matrix = np.array(
                [
                    [1.0, 0.0, 0.0],
                    [0.0, -1.0, 0.0],
                    [0.0, 0.0, -1.0],
                ],
                dtype=float,
            )
            self.quat_des = R.from_matrix(r_matrix)

    def camera_callback(self, color_image: Image):
        cv_image = self.bridge.imgmsg_to_cv2(color_image, desired_encoding="bgr8")

        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)

        lower_blue = np.array([110, 100, 100], dtype=np.uint8)
        upper_blue = np.array([130, 255, 255], dtype=np.uint8)

        mask = cv2.inRange(hsv, lower_blue, upper_blue)
        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE,
        )

        if not contours:
            return

        contour = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(contour)

        if area <= 10:
            return

        moments = cv2.moments(contour)
        if moments["m00"] == 0:
            return

        self.u = int(moments["m10"] / moments["m00"])
        self.v = int(moments["m01"] / moments["m00"])

        if self.camera_matrix is None:
            return

        # Backprojection semplice con profondità assegnata
        pixel_h = np.array([[self.u], [self.v], [1.0]], dtype=float)
        ray = np.linalg.inv(self.camera_matrix) @ pixel_h

        depth = self.l
        xw = float(ray[0, 0] * depth)
        yw = float(ray[1, 0] * depth)
        zw = float(depth)

        self.pos_d = np.array([[xw], [yw], [zw]], dtype=float)

    def joint_state_callback(self, joint_msg: JointState):
        self.current_joint_names = list(joint_msg.name)
        self.current_joint_positions = np.array(joint_msg.position, dtype=float)

        if self.pos_d is None or self.quat_des is None:
            return

        try:
            # Aggiorna RobotState con le posizioni correnti
            # Si assume che l'ordine di JointState coincida con quello atteso dal gruppo.
            # Se così non fosse, va effettuato un riordino esplicito per nome.
            self.robot_state.set_joint_group_positions(
                self.group_name,
                self.current_joint_positions,
            )
            self.robot_state.update()

            # Trasformazione globale del link camera
            t_camera = self.robot_state.get_global_link_transform(self.link_name)

            # Jacobiano del gruppo
            jac = self.robot_state.get_jacobian(
                self.group_name,
                np.array([0.0, 0.0, 0.0], dtype=float),
            )

            # Estrazione posa attuale
            p_camera = t_camera[:3, 3].reshape(3, 1)
            r_camera = t_camera[:3, :3]

            # Errore di posizione
            p_err = self.pos_d - p_camera

            # Errore di orientazione
            quat_cur = R.from_matrix(r_camera)
            q_err = self.quat_des * quat_cur.inv()
            e_omega = q_err.as_rotvec().reshape(3, 1)

            # Errore totale
            kp = 1.0
            ko = 1.0
            error = np.vstack((kp * p_err, ko * e_omega))

            # Controllo cinematico via pseudoinversa del Jacobiano
            jac_pinv = np.linalg.pinv(jac)
            q_dot = jac_pinv @ error
            q_dot = q_dot.flatten()

            dt = 0.01
            q_pos = self.current_joint_positions + dt * q_dot

            msg = Float64MultiArray()
            msg.data = q_pos.tolist()
            self.cmd_publisher_.publish(msg)

        except Exception as exc:
            self.get_logger().error(f"Errore nel controllo cinematico: {exc}")


def main(args=None):
    rclpy.init(args=args)

    controller_node = Controller()
    rclpy.spin(controller_node)

    controller_node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()