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

        # --- 1. Configuration ---
        self.total_markers_expected = 5
        self.rotation_speed = 0.4
        self.center_kp = 0.4        # Proportional gain for centering (turn left/right)
        self.distance_kp = 0.25     # Proportional gain for approach (forward/back)
        self.target_dist = 1.0      # Stop 1.0 meter away from marker
        self.visit_duration = 2.0   # How long to stay at a marker before moving to next

        # --- 2. State Variables ---
        self.found_ids = set()      # Stores all unique IDs seen during search
        self.target_list = []       # Will hold the sorted list of IDs to visit
        self.current_target_idx = 0 # Index of the marker we are currently chasing
        self.current_target_id = None
        
        # States: SEARCHING -> ALIGNING -> VISITING -> COMPLETED
        self.state = "SEARCHING" 
        self.visit_start_time = None 
        self.current_image = None

        # --- 3. Modern OpenCV 4.x ArUco Initialization (Jazzy Compatible) ---
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.aruco_params = cv2.aruco.DetectorParameters()
        self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)

        # --- 4. ROS Interfaces ---
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.img_pub = self.create_publisher(Image, '/aruco_target_circled', 10)

        self.create_subscription(ArucoMarkers, '/aruco_markers', self.aruco_callback, 10)
        
        # Mandatory assignment requirement: subscription to compressed stream
        self.create_subscription(
            CompressedImage, 
            '/camera/image_raw/compressed', 
            self.compressed_image_callback, 
            qos_profile_sensor_data
        )

        self.bridge = CvBridge()
        self.get_logger().info("Sequential Chaser Started. Rotating to build map...")

    def compressed_image_callback(self, msg):
        """Decode incoming compressed JPEG streams safely into standard matrix formats."""
        try:
            np_arr = np.frombuffer(msg.data, np.uint8)
            self.current_image = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
            
            # Process and publish the visual circle overlay frame during the VISITING dwell time
            if self.state == "VISITING" and self.current_target_id is not None:
                self.process_and_publish_image()
                
        except Exception as e:
            self.get_logger().error(f"Compressed image decompression error: {e}")

    def aruco_callback(self, msg):
        """State machine behavior engine execution driven by tracked telemetry entries."""
        twist = Twist()

        # Update tracking database logs
        for mid in msg.marker_ids:
            self.found_ids.add(mid)

        # --- STATE MACHINE ---

        # 1. SEARCHING: Spin until we know about all 5 markers
        if self.state == "SEARCHING":
            if len(self.found_ids) >= self.total_markers_expected:
                self.target_list = sorted(list(self.found_ids))
                self.current_target_idx = 0
                self.current_target_id = self.target_list[0]
                
                self.get_logger().info(f"Map Complete! Sequence: {self.target_list}")
                self.get_logger().info(f"Targeting first marker: ID {self.current_target_id}")
                self.state = "ALIGNING"
                twist.angular.z = 0.0
            else:
                self.get_logger().info(f"Scanning... Found {len(self.found_ids)}/{self.total_markers_expected}", throttle_duration_sec=2)
                twist.angular.z = self.rotation_speed

        # 2. ALIGNING: Close loop visual servoing to center specific target and approach
        elif self.state == "ALIGNING":
            if self.current_target_id in msg.marker_ids:
                idx = msg.marker_ids.index(self.current_target_id)
                pose = msg.poses[idx]
                
                err_x = pose.position.x
                dist = pose.position.z

                # Visual servoing centering controller loop
                twist.angular.z = -1.0 * err_x * self.center_kp

                # Translation forward control loop
                if dist > self.target_dist:
                    twist.linear.x = (dist - self.target_dist) * self.distance_kp
                else:
                    if abs(err_x) < 0.04:
                        self.get_logger().info(f"Reached Marker {self.current_target_id}. Pausing.")
                        self.state = "VISITING"
                        self.visit_start_time = self.get_clock().now()
                        twist.linear.x = 0.0
                        twist.angular.z = 0.0
            else:
                # Target hidden or out of sight? Keep turning to hunt it down
                twist.angular.z = self.rotation_speed

        # 3. VISITING: Stay stationary, continuous frame circle highlighting, then index advancement
        elif self.state == "VISITING":
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            
            elapsed = (self.get_clock().now() - self.visit_start_time).nanoseconds / 1e9

            if elapsed > self.visit_duration:
                self.current_target_idx += 1
                
                if self.current_target_idx < len(self.target_list):
                    self.current_target_id = self.target_list[self.current_target_idx]
                    self.get_logger().info(f"Moving to next target: ID {self.current_target_id}")
                    self.state = "ALIGNING"
                else:
                    self.get_logger().info("All markers visited successfully! Sequence complete.")
                    self.state = "COMPLETED"

        # 4. COMPLETED: Safe idle
        elif self.state == "COMPLETED":
            twist.linear.x = 0.0
            twist.angular.z = 0.0

        self.cmd_pub.publish(twist)

    def process_and_publish_image(self):
        """Draws a target tracker green indicator circle around the active marker center."""
        if self.current_image is None: 
            return

        draw_img = self.current_image.copy()
        corners, ids, _ = self.detector.detectMarkers(draw_img)

        if ids is not None:
            for i, mk_id in enumerate(ids):
                if mk_id[0] == self.current_target_id:
                    c = corners[i][0]
                    # Compute center point coordinates (centroid)
                    cx = int((c[0][0] + c[2][0]) / 2)
                    cy = int((c[0][1] + c[2][1]) / 2)
                    
                    # Overlay target tracking metrics on out stream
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
