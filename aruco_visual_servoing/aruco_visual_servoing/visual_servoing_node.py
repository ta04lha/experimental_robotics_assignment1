import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
import cv2
import numpy as np

from geometry_msgs.msg import Twist
from sensor_msgs.msg import CompressedImage, Image
from aruco_interfaces.msg import ArucoMarkers

class SequentialArucoChaser(Node):
    def __init__(self):
        super().__init__('sequential_aruco_chaser')

        # --- Configuration ---
        self.total_markers_expected = 5
        self.rotation_speed = 0.4
        self.center_kp = 0.5        # Steering gain (applied to lateral error y)
        self.distance_kp = 0.4      # Speed gain (applied to longitudinal error x)
        self.target_dist = 1.0      # Stop within this radial distance (meters)
        self.visit_duration = 2.0   

        # --- State Variables ---
        self.found_ids = set()      
        self.target_list = []       
        self.current_target_idx = 0 
        self.current_target_id = None
        
        self.state = "SEARCHING" 
        self.visit_start_time = None 
        self.current_image = None

        # --- Classic OpenCV 4.x Initialization ---
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.aruco_params = cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, 'DetectorParameters_create') else cv2.aruco.DetectorParameters()

        # --- ROS Interfaces ---
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.img_pub = self.create_publisher(Image, '/aruco_target_circled', 10)

        # Uses the unified /aruco_markers topic containing poses already in base_link coordinates
        self.create_subscription(ArucoMarkers, '/aruco_markers', self.aruco_callback, 10)
        self.create_subscription(CompressedImage, '/camera/image_raw/compressed', self.compressed_image_callback, qos_profile_sensor_data)

        self.bridge = CvBridge()
        self.get_logger().info("Sequential Dual-Camera Chaser Started. Rotating to scan environment...")

    def compressed_image_callback(self, msg):
        try:
            np_arr = np.frombuffer(msg.data, np.uint8)
            self.current_image = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
            if self.state == "VISITING" and self.current_target_id is not None:
                self.process_and_publish_image()
        except Exception as e:
            self.get_logger().error(f"Image error: {e}")

    def aruco_callback(self, msg):
        twist = Twist()
        for mid in msg.marker_ids:
            self.found_ids.add(mid)

        if self.state == "SEARCHING":
            if len(self.found_ids) >= self.total_markers_expected:
                self.target_list = sorted(list(self.found_ids))
                self.current_target_idx = 0
                self.current_target_id = self.target_list[0]
                self.get_logger().info(f"Map Complete! Sequence: {self.target_list}")
                self.state = "ALIGNING"
            else:
                self.get_logger().info(f"Scanning... Found {len(self.found_ids)}/{self.total_markers_expected}", throttle_duration_sec=2)
                twist.angular.z = self.rotation_speed

        elif self.state == "ALIGNING":
            if self.current_target_id in msg.marker_ids:
                idx = msg.marker_ids.index(self.current_target_id)
                pose = msg.poses[idx]
                
                # In base_link coordinates:
                # x is longitudinal axis (+ forward, - backward)
                # y is lateral axis (+ left, - right)
                rel_x = pose.position.x
                rel_y = pose.position.y
                
                # Compute Euclidean distance in the x-y ground plane
                ground_dist = np.sqrt(rel_x**2 + rel_y**2)

                if ground_dist > self.target_dist:
                    # Determine whether to execute forward or backward servoing based on target sign
                    direction = 1.0 if rel_x >= 0.0 else -1.0
                    
                    # Compute drive speed relative to the target threshold
                    speed = (ground_dist - self.target_dist) * self.distance_kp
                    twist.linear.x = direction * min(max(speed, 0.1), 0.5) # Bounds velocity to safe rates

                    # Steering logic adjustment:
                    # Steering is proportional to lateral offset y. When reversing, 
                    # the steering signal must be inverted to behave correctly.
                    twist.angular.z = direction * rel_y * self.center_kp
                else:
                    # Target reached within proximity
                    if abs(rel_y) < 0.1:
                        self.get_logger().info(f"Reached Marker {self.current_target_id}. Pausing.")
                        self.state = "VISITING"
                        self.visit_start_time = self.get_clock().now()
            else:
                # Keep turning to look for the target if it falls completely out of sight of both cameras
                twist.angular.z = self.rotation_speed

        elif self.state == "VISITING":
            elapsed = (self.get_clock().now() - self.visit_start_time).nanoseconds / 1e9
            if elapsed > self.visit_duration:
                self.current_target_idx += 1
                if self.current_target_idx < len(self.target_list):
                    self.current_target_id = self.target_list[self.current_target_idx]
                    self.state = "ALIGNING"
                else:
                    self.get_logger().info("All markers visited! Sequence complete.")
                    self.state = "COMPLETED"

        self.cmd_pub.publish(twist)

    def process_and_publish_image(self):
        if self.current_image is None: return
        draw_img = self.current_image.copy()
        
        # Classic OpenCV 4.x detection execution
        corners, ids, _ = cv2.aruco.detectMarkers(draw_img, self.aruco_dict, parameters=self.aruco_params)

        if ids is not None:
            for i, mk_id in enumerate(ids):
                if mk_id[0] == self.current_target_id:
                    c = corners[i][0]
                    cx = int((c[0][0] + c[2][0]) / 2)
                    cy = int((c[0][1] + c[2][1]) / 2)
                    cv2.circle(draw_img, (cx, cy), 75, (0, 255, 0), 4)
                    cv2.putText(draw_img, f"TARGET MATCHED: {self.current_target_id}", (cx - 90, cy - 90),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
     
        out_msg = self.bridge.cv2_to_imgmsg(draw_img, encoding='bgr8')
        self.img_pub.publish(out_msg)

def main(args=None):
    rclpy.init(args=args)
    node = SequentialArucoChaser()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
