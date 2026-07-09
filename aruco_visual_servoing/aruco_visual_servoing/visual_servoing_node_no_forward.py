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
        self.get_logger().info("Node initialized. Ready to implement state machine...")
        
        # TODO: Define states (SEARCHING, ALIGNING, VISITING)
        # TODO: Add subscribers and publishers

def main(args=None):
    rclpy.init(args=args)
    node = SequentialArucoChaser()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
