
ROS2 SCARA Test Tube Washing Simulation

This project implements a ROS 2 and Gazebo Harmonic simulation of a simplified laboratory test tube handling pipeline using a SCARA robot. The system demonstrates a complete perception–action loop, including camera-based detection, inverse kinematics, joint-space trajectory execution via ros2_control, and logical object manipulation using Gazebo attachment and detachment.

The implementation focuses on validating core robotics concepts in simulation rather than providing a fully autonomous or production-ready laboratory system.

--------------------------------------------------------------------
Environment and Requirements

Operating System:
- Ubuntu 22.04 (native or Docker)

Software Stack:
- ROS 2 Jazzy Jalisco
- Gazebo Harmonic
- Python 3
- OpenCV

ROS Packages and Tools:
- robot_state_publisher
- joint_state_broadcaster
- joint_trajectory_controller
- ros2_control
- ros_gz_bridge

--------------------------------------------------------------------
Project Structure (Relevant Components)

simple_scara_arm/
- launch/sim.launch.py
- urdf/simple_scara.urdf
- config/controllers.yaml
- worlds/inspection.world
- scripts/simple_vision.py
- scripts/scara_brain.py

The vision and controller scripts are not installed via setup.py and must be run manually from separate terminals.

--------------------------------------------------------------------
How to Launch the System

Step 1: Launch simulation and core ROS nodes

In Terminal 1:
ros2 launch simple_scara_arm sim.launch.py

This starts:
- Gazebo Harmonic world
- SCARA robot
- Camera sensor
- ros2_control
- Joint state broadcaster
- Trajectory controller
- Gazebo–ROS bridge

Step 2: Start vision node

In Terminal 2:
python3 simple_vision.py

This node subscribes to the camera image topic and performs color-based segmentation to detect the test tube.

Step 3: Start controller node

In Terminal 3:
python3 scara_brain.py

This node performs inverse kinematics, publishes joint trajectories, and triggers attach/detach logic.

Important runtime note:
On the first execution of scara_brain.py, the robot may move to an incorrect initial location and fail to pick the test tube.

Required workaround:
- Stop the controller with Ctrl+C
- Re-run the controller script

On the second run, the robot consistently moves to the correct location, attaches the test tube, transports it, and detaches it successfully.

--------------------------------------------------------------------
Node Overview

robot_state_publisher
Publishes robot state and transforms based on the URDF and joint states.

joint_state_broadcaster
Publishes joint states required for feedback and visualization.

arm_position_controller
ros2_control joint trajectory controller used to execute joint-space motion.

tube_detector (simple_vision.py)
Subscribes to the camera image stream, performs color segmentation, and outputs the target centroid.

scara_brain (scara_brain.py)
Implements task logic, pixel-to-world mapping, inverse kinematics, trajectory execution, and attach/detach control.

ros_gz_bridge
Bridges Gazebo simulation interfaces and ROS topics, including camera images and attachment services.

--------------------------------------------------------------------
Task Logic Overview

The system executes a single perception-driven pick-and-place cycle:

1. Detect
Camera detects the test tube using color segmentation.

2. Hover
Robot moves to a safe hover pose above the detected location.

3. Attach
End-effector descends and attaches the test tube using Gazebo fixed-joint logic.

4. Transport
Robot lifts and moves the test tube to a predefined drop location.

5. Detach
The fixed joint is removed, releasing the test tube.

The task sequence is implemented procedurally without a finite state machine.

--------------------------------------------------------------------
Known Limitations

- Vision and controller nodes must be launched manually.
- First execution of the controller may produce incorrect motion.
- No finite state machine is implemented.
- Washing station behavior is not fully implemented.
- Pixel-to-world mapping is empirically calibrated and sensitive to camera placement.
- No physical gripper or contact-based grasp validation is used.

--------------------------------------------------------------------
Demonstrations and Supporting Material

Project artifacts include:
- IEEE-style project report (PDF)
- Gazebo simulation screenshots
- rqt_graph node graph
- Controller configuration output
- Task timeline diagram

--------------------------------------------------------------------
Summary

This project demonstrates a complete ROS2 perception–action pipeline in simulation, integrating Gazebo Harmonic, camera-based perception, inverse kinematics, and joint-space control. While simplified and partially manual, the system validates core robotics concepts and provides a foundation for future extensions such as state machines, improved calibration, and full task automation.
