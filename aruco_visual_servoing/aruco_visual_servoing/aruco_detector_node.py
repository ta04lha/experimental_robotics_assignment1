import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
import cv2
import numpy as np

# TF2 Imports for transforming coordinates to base_link
import tf2_ros
from tf2_geometry_msgs import do_transform_pose

from sensor_msgs.msg import CameraInfo, Image
from geometry_msgs.msg import Pose, PoseStamped
from aruco_interfaces.msg import ArucoMarkers
from rcl_interfaces.msg import ParameterDescriptor, ParameterType

class ArucoNode(Node):
    def __init__(self):
        super().__init__('aruco_node')

        self.declare_parameter("marker_size", 0.4, ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE))
        self.declare_parameter("aruco_dictionary_id", "DICT_4X4_50", ParameterDescriptor(type=ParameterType.PARAMETER_STRING))
        self.declare_parameter("target_frame", "base_link", ParameterDescriptor(type=ParameterType.PARAMETER_STRING))
        
        # Dual camera configuration parameters
        self.declare_parameter("front_image_topic", "/front_camera/image_raw", ParameterDescriptor(type=ParameterType.PARAMETER_STRING))
        self.declare_parameter("front_info_topic", "/front_camera/camera_info", ParameterDescriptor(type=ParameterType.PARAMETER_STRING))
        self.declare_parameter("back_image_topic", "/back_camera/image_raw", ParameterDescriptor(type=ParameterType.PARAMETER_STRING))
        self.declare_parameter("back_info_topic", "/back_camera/camera_info", ParameterDescriptor(type=ParameterType.PARAMETER_STRING))

        self.marker_size = self.get_parameter("marker_size").value
        self.target_frame = self.get_parameter("target_frame").value
        dictionary_id_name = self.get_parameter("aruco_dictionary_id").value

        # --- TF2 Buffer & Listener ---
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # --- Classic OpenCV Dictionary Setup ---
        self.aruco_dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.aruco_parameters = cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, 'DetectorParameters_create') else cv2.aruco.DetectorParameters()

        half_size = self.marker_size / 2.0
        self.obj_points = np.array([
            [-half_size,  half_size, 0.0],
            [ half_size,  half_size, 0.0],
            [ half_size, -half_size, 0.0],
            [-half_size, -half_size, 0.0]
        ], dtype=np.float32)

        # Matrices for front & back cameras
        self.front_camera_matrix = None
        self.front_dist_coeffs = None
        self.back_camera_matrix = None
        self.back_dist_coeffs = None
        self.bridge = CvBridge()

        # Subscribers for Front Camera
        self.front_info_sub = self.create_subscription(
            CameraInfo, self.get_parameter("front_info_topic").value, self.front_info_callback, 10
        )
        self.front_img_sub = self.create_subscription(
            Image, self.get_parameter("front_image_topic").value, 
            lambda msg: self.image_callback(msg, "front"), qos_profile_sensor_data
        )

        # Subscribers for Back Camera
        self.back_info_sub = self.create_subscription(
            CameraInfo, self.get_parameter("back_info_topic").value, self.back_info_callback, 10
        )
        self.back_img_sub = self.create_subscription(
            Image, self.get_parameter("back_image_topic").value, 
            lambda msg: self.image_callback(msg, "back"), qos_profile_sensor_data
        )

        # Merged Output Publisher
        self.marker_pub = self.create_publisher(ArucoMarkers, '/aruco_markers', 10)

    def front_info_callback(self, msg):
        if self.front_camera_matrix is None:
            self.front_camera_matrix = np.array(msg.k).reshape((3, 3))
            self.front_dist_coeffs = np.array(msg.d)

    def back_info_callback(self, msg):
        if self.back_camera_matrix is None:
            self.back_camera_matrix = np.array(msg.k).reshape((3, 3))
            self.back_dist_coeffs = np.array(msg.d)

    def image_callback(self, msg, camera_tag):
        # Establish which parameters to load
        if camera_tag == "front":
            camera_matrix = self.front_camera_matrix
            dist_coeffs = self.front_dist_coeffs
        else:
            camera_matrix = self.back_camera_matrix
            dist_coeffs = self.back_dist_coeffs

        if camera_matrix is None: 
            return

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            corners, marker_ids, _ = cv2.aruco.detectMarkers(cv_image, self.aruco_dictionary, parameters=self.aruco_parameters)

            if marker_ids is not None:
                # Try to get the TF relative to base_link at the image capture timestamp
                try:
                    transform = self.tf_buffer.lookup_transform(
                        self.target_frame, 
                        msg.header.frame_id, 
                        msg.header.stamp, 
                        rclpy.duration.Duration(seconds=0.1)
                    )
                except Exception as tf_ex:
                    self.get_logger().warn(f"Could not look up transform to {self.target_frame}: {str(tf_ex)}")
                    return

                markers_msg = ArucoMarkers()
                markers_msg.header.stamp = msg.header.stamp
                markers_msg.header.frame_id = self.target_frame  # Published poses are now in base_link coordinates

                # Temporal dictionary to store and resolve overlap duplicates
                processed_markers = {}

                for i in range(len(marker_ids)):
                    m_id = int(marker_ids[i][0])
                    success, rvec, tvec = cv2.solvePnP(
                        self.obj_points, corners[i][0], camera_matrix, dist_coeffs, flags=cv2.SOLVEPNP_ITERATIVE
                    )
                    if success:
                        # Construct native Pose relative to the camera frame
                        cam_pose = Pose()
                        cam_pose.position.x = float(tvec[0][0])
                        cam_pose.position.y = float(tvec[1][0])
                        cam_pose.position.z = float(tvec[2][0])

                        rot_matrix, _ = cv2.Rodrigues(rvec)
                        q = self.rotation_matrix_to_quaternion(rot_matrix)
                        cam_pose.orientation.x = q[0]
                        cam_pose.orientation.y = q[1]
                        cam_pose.orientation.z = q[2]
                        cam_pose.orientation.w = q[3]

                        # Pack into PoseStamped to transform frames
                        cam_pose_stamped = PoseStamped()
                        cam_pose_stamped.header = msg.header
                        cam_pose_stamped.pose = cam_pose

                        # Transform pose to the target frame (base_link)
                        base_pose_stamped = do_transform_pose(cam_pose_stamped, transform)
                        base_pose = base_pose_stamped.pose

                        # Distance comparison (depth value z) to prioritize closest marker if overlaps occur
                        dist_score = cam_pose.position.z 

                        if m_id not in processed_markers or dist_score < processed_markers[m_id]['dist']:
                            processed_markers[m_id] = {
                                'pose': base_pose,
                                'dist': dist_score
                            }

                for m_id, data in processed_markers.items():
                    markers_msg.poses.append(data['pose'])
                    markers_msg.marker_ids.append(m_id)

                if len(markers_msg.marker_ids) > 0:
                    self.marker_pub.publish(markers_msg)

        except Exception as e:
            self.get_logger().error(f"Detector error ({camera_tag} camera): {str(e)}")

    def rotation_matrix_to_quaternion(self, R):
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
