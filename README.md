# Assignment 1: Sequential ArUco Visual Servoing
**Course:** Experimental Robotics Laboratory  
**Student Name:** Talha  

## Project Overview
This repository contains a ROS 2 Jazzy implementation for an autonomous mobile robot tasked with navigating an environment containing 5 ArUco markers arranged in a circle. 

The control architecture is designed as an autonomous state machine that completely fulfills the assignment specifications:
1. **Scanning Mode:** Executes a 360-degree rotation to discover and map all 5 ArUco markers in the environment.
2. **Sorting Mode:** Automatically sorts the discovered marker IDs in ascending order.
3. **Visual Servoing Mode:** Sequences through the sorted list, centering each target marker in the frame using visual servoing control loops, drawing a precise tracking circle around it via OpenCV, and publishing the output frame on a custom topic.

## System Highlights & Modifications
* **Modern OpenCV 4.x Integration:** Migrated the deprecated `cv2.aruco` methods to use the modern `cv2.aruco.ArucoDetector` class, ensuring full compilation compatibility with ROS 2 Jazzy.
* **Compressed Image Subscription:** Subscribed directly to the compressed topic (`/camera/image_raw/compressed`) using an optimized `numpy` vector decoder to ensure performance matches both simulation and physical hardware constraints.

## Setup & Execution
1. Compile the workspace:
   ```bash
   cd ~/ros2_ws && colcon build
