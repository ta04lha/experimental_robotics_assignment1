# ArUco Visual Servoing Project

An autonomous, vision-based robotics pipeline developed in ROS 2 Jazzy. This package implements a sequential tracking state machine that enables a differential-drive robot (`aruco_bot`) to systematically scan its environment, map out 5 distinct ArUco markers from the `DICT_4X4_50` dictionary, sort them numerically, and intercept them one by one using a proportional closed-loop velocity controller.

---

## 🛠️ System Architecture

The software architecture decouples simulation asset generation, real-time image transformation/decoding, orientation tracking, and state-machine vehicle control:

+-----------------------------------+
              |        Gazebo Simulation          |
              |  (Publishes: /camera/image/comp)  |
              +-----------------+-----------------+
                                |
                                v (ROS-GZ Bridge)
                                
                                
                                +-----------------------+   +-------+-----------------+
|   aruco_generator     |   | /camera/image_raw/comp  |
| (Pre-bakes 2D tokens) |   +-------+-----------------+
+-----------------------+           |
v (CvBridge)
+-----------------+-----------------+
|     sequential_aruco_chaser       |
|  - State 1: SEARCHING (Build Map) |
|  - State 2: ALIGNING (P-Control)  |
|  - State 3: VISITING (Dwell)      |
+-----------------+-----------------+
|
v
+-----------+-----------+
|        /cmd_vel       |
| (Differential Twist)  |
+-----------------------+


1. **`aruco_generator`**: An execution utility script utilizing OpenCV fallback bindings (`drawMarker`) to physically generate the correct marker texturizations natively matching local workstation builds.
2. **`aruco_detector_node`**: Leverages Perspective-n-Point (`cv2.solvePnP`) alongside Rodrigues transformations to continuously calculate physical 3D spatial coordinate offsets ($X, Y, Z$) and rotational quaternions from detected tokens.
3. **`sequential_aruco_chaser`**: The underlying tracking brain. Handles real-time parsing of the `sensor_msgs/msg/CompressedImage` stream to conserve network resources, drawing targets directly onto the telemetry frame.

---

## 🚀 Getting Started

### 1. Prerequisites & Dependencies
Ensure your ROS 2 workspace contains the accompanying custom interface message tracking definition:
* `aruco_interfaces` (providing the `ArucoMarkers.msg` architecture)

### 2. Compilation and Asset Generation
Before running the simulation environment, clear out legacy artifacts, build the package, and trigger the texturizer script to unpack the 2D marker files:

```bash
cd ~/ros2_ws
rm -rf build/ install/ log/
colcon build --packages-select aruco_visual_servoing
source install/setup.bash

# Generate the marker png images
python3 ~/ros2_ws/src/aruco_visual_servoing/aruco_visual_servoing/aruco_visual_servoing/aruco_generate_markers.py

 3. Launching the Simulation Environment
To start the physics backend (Gazebo), visualization frontend (RViz), the robot publisher tree, and the coordinate mapping node altogether:


 # Link custom model assets to the Gazebo path variables
export GZ_SIM_RESOURCE_PATH=~/ros2_ws/src/aruco_visual_servoing/aruco_visual_servoing/models:$GZ_SIM_RESOURCE_PATH

# Launch simulation backend
ros2 launch aruco_visual_servoing simulation.launch.py


Note: Click the Play button in the bottom-left corner of the Gazebo window to unpause the simulation clock.


4. Running the Autonomous Control Tracking Loop
Open a secondary terminal window to execute the tracking state machine logic using simulation-synchronized time:

cd ~/ros2_ws
source install/setup.bash
ros2 run aruco_visual_servoing visual_servoing_node --ros-args -p use_sim_time:=true




📊 Behavioral States
The autonomous tracking behavior transitions through three sequential execution phases:


State Action DescriptionTransition MetricSEARCHINGRobot rotates clockwise on its axis to map the surroundings.Switches when found_ids count matches expected count (5).ALIGNINGProportional control centers target marker on camera screen ($K_p = 0.4$) and drives forward ($K_p = 0.25$).Switches when alignment error $< 0.05\text{m}$ and distance $\approx 1.0\text{m}$.VISITINGZeroes velocities and dwells at the marker location for verification.Switches after $2.0\text{s}$ elapsed to index the next marker ID.



📺 Verification Topics
You can verify the status of the vision pipeline by tracking the following live ROS 2 channels:

/cmd_vel: Active velocity inputs driving the mobile base.

/aruco_markers: Raw pose and ID lists streaming from the PnP translation engine.

/aruco_target_circled: Visual camera feed overlaying a target indicator circle over the current sequence target.
