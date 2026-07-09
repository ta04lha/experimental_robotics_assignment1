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

        # --- 1. Configurations ---
        self.total_markers_expected = 5 # Assignment specifies 5 Aruco markers
        self.rotation_speed = 0.3
        self.center_kp = 0.4        # Proportional gain for visual servoing alignment
        self.distance_kp = 0.25     # Proportional gain for driving forward
        self.target_dist = 1.0      # Stop distance from the marker (meters)
        self.visit_duration = 2.0   # Dwell time to display the circle highlight

        # --- 2. State Machine Variables ---
        self.found_ids = set()      # Unique IDs seen during the 360-degree scan
        self.target_list = []       # Sorted array of IDs to visit
        self.current_target_idx = 0 
        self.current_target_id = None
        
        # State Machine Trackers: SEARCHING -> ALIGNING -> VISITING -> COMPLETED
        self.state = "SEARCHING" 
        self.visit_start_time = None 
        self.current_image = None

        # --- 3. Modern OpenCV ArUco Initialization ---
        # Crucial for ROS 2 Jazzy compatibility over the deprecated cv2.aruco methods
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.aruco_params = cv2.aruco.DetectorParameters()
        self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)

        # --- 4. ROS 2 Interfaces ---
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.img_pub = self.create_publisher(Image, '/aruco_target_circled', 10) # Custom output topic

        self.create_subscription(ArucoMarkers, '/aruco_markers', self.aruco_callback, 10)
        
        # Explicit assignment requirement: subscribe to the compressed image topic
        self.create_subscription(
            CompressedImage, 
            '/camera/image_raw/compressed', 
            self.compressed_image_callback, 
            qos_profile_sensor_data
        )

        self.bridge = CvBridge()
        self.get_logger().info("Sequential Chaser Node initialized.")

    def compressed_image_callback(self, msg):
        """Decode incoming compressed JPEG/PNG streams into standard BGR format."""
        try:
            # Convert raw compressed bytes to a uint8 NumPy array
            np_arr = np.frombuffer(msg.data, np.uint8)
            # Decode image into matrix form (BGR)
            self.current_image = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
            
            # Per instructions, only process and publish when we have actively reached the marker
            if self.state == "VISITING" and self.current_target_id is not None:
                self.process_and_publish_image()
                
        except Exception as e:
            self.get_logger().error(f"Failed to decode compressed image: {e}")

    def aruco_callback(self, msg):
        """Main state machine behavior engine driven by perceived marker telemetry."""
        twist = Twist()

        # Update tracking log with newly identified markers
        for mid in msg.marker_ids:
            self.found_ids.add(mid)

        # --- STATE MACHINE ---

        # STATE 1: SEARCHING - Spin in place until all expected markers are cataloged
        if self.state == "SEARCHING":
            if len(self.found_ids) >= self.total_markers_expected:
                # Requirement: Sort the identified IDs in ascending order
                self.target_list = sorted(list(self.found_ids))
                self.current_target_idx = 0
                self.current_target_id = self.target_list[0]
                
                self.get_logger().info(f"Scan complete! Sorted Sequence: {self.target_list}")
                self.get_logger().info(f"Targeting lowest ID first: {self.current_target_id}")
                self.state = "ALIGNING"
                twist.angular.z = 0.0
            else:
                self.get_logger().info(f"Scanning... Found {len(self.found_ids)}/{self.total_markers_expected}", throttle_duration_sec=2)
                twist.angular.z = self.rotation_speed

        # STATE 2: ALIGNING - Track and move towards the active target ID via Visual Servoing
        elif self.state == "ALIGNING":
            if self.current_target_id in msg.marker_ids:
                idx = msg.marker_ids.index(self.current_target_id)
                pose = msg.poses[idx]
                
                err_x = pose.position.x
                dist = pose.position.z

                # Visual Servoing: Rotate to keep marker in the horizontal center of the frame
                twist.angular.z = -1.0 * err_x * self.center_kp

                # Translation Controller: Drive forward until target stopping distance is satisfied
                if dist > self.target_dist:
                    twist.linear.x = (dist - self.target_dist) * self.distance_kp
                else:
                    # Target distance met. Check alignment tolerance before shifting states
                    if abs(err_x) < 0.04: 
                        self.get_logger().info(f"Centered on Marker {self.current_target_id}. Pausing to highlight.")
                        self.state = "VISITING"
                        self.visit_start_time = self.get_clock().now()
                        twist.linear.x = 0.0
                        twist.angular.z = 0.0
            else:
                # If target isn't in immediate view, rotate safely to hunt for it
                twist.angular.z = self.rotation_speed

        # STATE 3: VISITING - Hold positions, let image callbacks overlay circles, then cycle target index
        elif self.state == "VISITING":
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            
            elapsed = (self.get_clock().now() - self.visit_start_time).nanoseconds / 1e9

            if elapsed > self.visit_duration:
                self.current_target_idx += 1
                
                if self.current_target_idx < len(self.target_list):
                    self.current_target_id = self.target_list[self.current_target_idx]
                    self.get_logger().info(f"Moving to next marker in ascending order -> ID: {self.current_target_id}")
                    self.state = "ALIGNING"
                else:
                    self.get_logger().info("All markers successfully handled in ascending order!")
                    self.state = "COMPLETED"

        # STATE 4: COMPLETED - Safe idle stop
        elif self.state == "COMPLETED":
            twist.linear.x = 0.0
            twist.angular.z = 0.0

        self.cmd_pub.publish(twist)

    def process_and_publish_image(self):
        """Draws a target indicator circle around the active marker ID and publishes it."""
        if self.current_image is None: 
            return

        draw_img = self.current_image.copy()
        corners, ids, _ = self.detector.detectMarkers(draw_img)

        if ids is not None:
            for i, mk_id in enumerate(ids):
                if mk_id[0] == self.current_target_id:
                    c = corners[i][0]
                    # Compute the center coordinate (centroid) of the 4 marker corners
                    cx = int((c[0][0] + c[2][0]) / 2)
                    cy = int((c[0][1] + c[2][1]) / 2)
                    
                    # Requirement: Draw a green circle around the targeted marker center point
                    cv2.circle(draw_img, (cx, cy), 75, (0, 255, 0), 4)
                    cv2.putText(draw_img, f"TARGET MATCHED: {self.current_target_id}", (cx - 90, cy - 90),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
     
        # Publish the circled matrix frame out to our custom topic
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
