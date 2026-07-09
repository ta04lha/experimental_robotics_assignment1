import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
import cv2
import numpy as np

from sensor_msgs.msg import CameraInfo, Image
from geometry_msgs.msg import Pose
from aruco_interfaces.msg import ArucoMarkers
from rcl_interfaces.msg import ParameterDescriptor, ParameterType

class ArucoNode(Node):
    def __init__(self):
        super().__init__('aruco_node')

        # --- Parameters ---
        self.declare_parameter("marker_size", 0.4, 
                               ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE))
        self.declare_parameter("aruco_dictionary_id", "DICT_4X4_50", 
                               ParameterDescriptor(type=ParameterType.PARAMETER_STRING))
        self.declare_parameter("image_topic", "/camera/image_raw", 
                               ParameterDescriptor(type=ParameterType.PARAMETER_STRING))
        self.declare_parameter("camera_info_topic", "/camera/camera_info", 
                               ParameterDescriptor(type=ParameterType.PARAMETER_STRING))

        # Fetch parameter values
        self.marker_size = self.get_parameter("marker_size").value
        dictionary_id_name = self.get_parameter("aruco_dictionary_id").value
        image_topic = self.get_parameter("image_topic").value
        info_topic = self.get_parameter("camera_info_topic").value

        # --- Setup Modern Aruco Dictionary (OpenCV 4.x) ---
        self.aruco_dict_map = {
            "DICT_4X4_50": cv2.aruco.DICT_4X4_50,
            "DICT_4X4_100": cv2.aruco.DICT_4X4_100,
            "DICT_4X4_250": cv2.aruco.DICT_4X4_250,
            "DICT_4X4_1000": cv2.aruco.DICT_4X4_1000,
            "DICT_5X5_50": cv2.aruco.DICT_5X5_50,
            "DICT_5X5_100": cv2.aruco.DICT_5X5_100,
            "DICT_5X5_250": cv2.aruco.DICT_5X5_250,
            "DICT_5X5_1000": cv2.aruco.DICT_5X5_1000,
            "DICT_6X6_50": cv2.aruco.DICT_6X6_50,
            "DICT_6X6_100": cv2.aruco.DICT_6X6_100,
            "DICT_6X6_250": cv2.aruco.DICT_6X6_250,
            "DICT_6X6_1000": cv2.aruco.DICT_6X6_1000,
            "DICT_7X7_50": cv2.aruco.DICT_7X7_50,
            "DICT_7X7_100": cv2.aruco.DICT_7X7_100,
            "DICT_7X7_250": cv2.aruco.DICT_7X7_250,
            "DICT_7X7_1000": cv2.aruco.DICT_7X7_1000,
            "DICT_ARUCO_ORIGINAL": cv2.aruco.DICT_ARUCO_ORIGINAL
        }

        if dictionary_id_name not in self.aruco_dict_map:
            self.get_logger().error(f"Unknown dictionary: {dictionary_id_name}. Defaulting to DICT_4X4_50")
            dictionary_id = cv2.aruco.DICT_4X4_50
        else:
            dictionary_id = self.aruco_dict_map[dictionary_id_name]

        # Modern ROS 2 Jazzy OpenCV Object Objectification
        self.aruco_dictionary = cv2.aruco.getPredefinedDictionary(dictionary_id)
        self.aruco_parameters = cv2.aruco.DetectorParameters()
        self.detector = cv2.aruco.ArucoDetector(self.aruco_dictionary, self.aruco_parameters)

        # Define 3D coordinates of marker corners in its own local frame for solvePnP
        half_size = self.marker_size / 2.0
        self.obj_points = np.array([
            [-half_size,  half_size, 0.0],
            [ half_size,  half_size, 0.0],
            [ half_size, -half_size, 0.0],
            [-half_size, -half_size, 0.0]
        ], dtype=np.float32)

        # --- Variables ---
        self.camera_matrix = None
        self.dist_coeffs = None
        self.bridge = CvBridge()

        # --- Subscribers & Publishers ---
        self.info_sub = self.create_subscription(CameraInfo, info_topic, self.info_callback, 10)
        self.img_sub = self.create_subscription(Image, image_topic, self.image_callback, qos_profile_sensor_data)
        self.marker_pub = self.create_publisher(ArucoMarkers, '/aruco_markers', 10)
        
        self.get_logger().info(f"Aruco Detector started. Tracking dictionary: {dictionary_id_name}")

    def info_callback(self, msg):
        """Cache the camera intrinsic parameters."""
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k).reshape((3, 3))
            self.dist_coeffs = np.array(msg.d)
            self.get_logger().info("Camera intrinsic parameters successfully locked.")

    def image_callback(self, msg):
        """Process frame and calculate 3D translation vector transforms using solvePnP."""
        if self.camera_matrix is None:
            return

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            corners, marker_ids, _ = self.detector.detectMarkers(cv_image)

            if marker_ids is not None:
                markers_msg = ArucoMarkers()
                markers_msg.header.stamp = msg.header.stamp
                markers_msg.header.frame_id = msg.header.frame_id

                for i in range(len(marker_ids)):
                    # Modern replacement for the removed estimatePoseSingleMarkers method
                    success, rvec, tvec = cv2.solvePnP(
                        self.obj_points, 
                        corners[i][0], 
                        self.camera_matrix, 
                        self.dist_coeffs, 
                        flags=cv2.SOLVEPNP_ITERATIVE
                    )

                    if success:
                        pose = Pose()
                        # Extract 3D relative positioning metrics
                        pose.position.x = float(tvec[0][0])
                        pose.position.y = float(tvec[1][0])
                        pose.position.z = float(tvec[2][0])

                        # Compute quaternions out of rotation matrix
                        rot_matrix, _ = cv2.Rodrigues(rvec)
                        q = self.rotation_matrix_to_quaternion(rot_matrix)
                        
                        pose.orientation.x = q[0]
                        pose.orientation.y = q[1]
                        pose.orientation.z = q[2]
                        pose.orientation.w = q[3]

                        markers_msg.poses.append(pose)
                        markers_msg.marker_ids.append(int(marker_ids[i][0]))

                self.marker_pub.publish(markers_msg)

        except Exception as e:
            self.get_logger().error(f"Error tracking markers inside image stream: {str(e)}")

    def rotation_matrix_to_quaternion(self, R):
        """Calculates quaternion (x, y, z, w) from 3x3 rotation matrix R."""
        trace = np.trace(R)
        if trace > 0:
            s = 0.5 / np.sqrt(trace + 1.0)
            w = 0.25 / s
            x = (R[2, 1] - R[1, 2]) * s
            y = (R[0, 2] - R[2, 0]) * s
            z = (R[1, 0] - R[0, 1]) * s
        else:
            if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
                s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
                w = (R[2, 1] - R[1, 2]) / s
                x = 0.25 * s
                y = (R[0, 1] + R[1, 0]) / s
                z = (R[0, 2] + R[2, 0]) / s
            elif R[1, 1] > R[2, 2]:
                s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
                w = (R[0, 2] - R[2, 0]) / s
                x = (R[0, 1] + R[1, 0]) / s
                y = 0.25 * s
                z = (R[1, 2] + R[2, 1]) / s
            else:
                s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
                w = (R[1, 0] - R[0, 1]) / s
                x = (R[0, 2] + R[2, 0]) / s
                y = (R[1, 2] + R[2, 1]) / s
                z = 0.25 * s
        return [x, y, z, w]

def main(args=None):
    rclpy.init(args=args)
    node = ArucoNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
