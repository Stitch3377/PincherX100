# PincherX-100 Robot Pick-and-Place Project

A MATLAB-based robotic manipulation system implementing autonomous pick-and-place operations using the PincherX100 robotic arm with computer vision, analytical inverse kinematics, and PID control.

## Project Overview

This project demonstrates a complete robotic manipulation pipeline that:
- Uses computer vision (AprilTag markers) to detect object positions
- Computes analytical inverse kinematics for motion planning
- Generates smooth collision-free trajectories
- Executes multi-joint coordinated movements
- Implements adaptive obstacle avoidance

## Features

### Core Functionality
- **Vision-Based Localization**: Overhead camera with AprilTag detection for pick/drop position identification
- **Analytical Inverse Kinematics**: Closed-form solution for 4-DOF manipulator
- **Trajectory Planning**: Linear interpolation with configurable waypoint density
- **Obstacle Avoidance in Simulation**: Dynamic path planning to avoid collisions
- **PID Control**: Tunable position control for each joint

### Motion Segments
1. Home → Approaching Pick Position
2. Approaching Pick → Pick Position
3. Grasp object (gripper close)
4. Pick → Approaching Pick (lift payload)
5. Approaching Pick → Approaching Drop
6. Approaching Drop → Drop Position
7. Release object (gripper open)
8. Drop → Home Position

### Software Requirements
- MATLAB R2020b or later
- Required Toolboxes:
  - Robotics System Toolbox
  - Computer Vision Toolbox
  - Image Processing Toolbox
- Dynamixel SDK for MATLAB
- Robot URDF file: `px100.urdf` - can be found in `PincherX100` folder

## Installation

1. Clone this repository:
```bash
git clone https://github.com/Stitch3377/PincherX100.git
cd PincherX100
```

2. Install Dynamixel SDK:
   - Download from Dynamixel SDK
   - Follow installation instructions for MATLAB
   - Add SDK to MATLAB path

3. Configure camera calibration (if needed):
   - Update camera intrinsics in `get_pick_and_place_position.m`
   - Calibrate camera-to-base transformation for your system

4. Set COM port:
   - Check Device Manager for your USB2Dynamixel port
   - Update `Px100.DEVICENAME` in `pick_place.m` or `Visual_env.m`

## Usage

### Simulation Mode

Run the simulation environment to test trajectories without hardware in the `Simulation` folder:

```matlab
Visual_env.m
```

Configure pick/drop positions and obstacle settings:
```matlab
pick_trvec = [0.15, 0.10, 0.08];    % [x, y, z] in meters
drop_trvec = [0.15, -0.10, 0.08];
USE_OBSTACLE = true;                 % Enable/disable obstacle avoidance
obstacle_trvec = [0.15, 0.0, 0.0];
```

### Physical Robot

1. Power on the robot and connect via USB
2. Place AprilTag markers in camera view
3. Run the main script in the `Robot` folder:
```matlab
pick_place.m
```

4. When prompted:
   - Enter drop marker ID (2-5)
   - Press Enter when markers are visible

### PID Tuning

To analyze controller performance:

```matlab
pid_checking.m
```

Modify gains in the script:
```matlab
Kp = 100;   % Proportional gain
Ki = 0;     % Integral gain
Kd = 0;  % Derivative gain
```

## Technical Details

### Inverse Kinematics

The analytical IK solution computes joint angles for a desired end-effector pose:

- **Input**: 4×4 homogeneous transformation matrix
- **Output**: Joint angles [θ₁, θ₂, θ₃, θ₄]
- **Configuration**: Elbow-up solution with URDF offsets

Key parameters:
- d₁ = 0.0931 m (base to joint 2)
- L₂ = 0.1059 m (link 2 length)
- L₃ = 0.1000 m (link 3 length)
- Offset = 1.2341 rad (URDF compensation)

### Trajectory Generation

Linear interpolation with adaptive waypoint density:

```matlab
num_waypoints = max(ceil(distance / (movement_thresh * 0.5)), 2)
```

Safety constraints:
- Maximum movement between waypoints: 0.02 m
- Minimum Z-axis threshold: 0.02 m
- Joint limits enforced per joint

### Obstacle Avoidance

When enabled, the system:
1. Checks if linear path intersects obstacle cylinder
2. Generates elevated via points if collision detected
3. Plans 3-segment trajectory around obstacle
4. Accounts for payload dimensions when grasped

## Safety Features

- Joint limit checking before movement execution
- Minimum Z-axis threshold to prevent collisions with base
- Maximum Cartesian distance constraint between waypoints
- Real-time collision detection in simulation
- Emergency stop via error handling

## PID Control Results

Optimal controller configuration (from experimental tuning). See graphs and results in `Media/PID Graphs`

| Controller | Kp   | Ki | Kd   | Overshoot | Settling Time | Steady-State Error |
|-----------|------|----|----- |-----------|---------------|-------------------|
| **Optimal** | 640  | 0  | 4000 | ~1%       | 0.35s         | 0                 |
| Fast      | 640  | 0  | 2000 | ~5%       | 0.50s         | 0                 |
| Smooth    | 100  | 7  | 0    | 0%        | 1.10s         | 0                 |

Key findings:
- **Kp**: Higher values increase speed but cause overshoot
- **Ki**: Eliminates steady-state error but slows response
- **Kd**: Provides damping to reduce overshoot and oscillation

## Video Recordings
Recordings of the simulations and the physical robot completing the pick and place task are found in the `Media` folder.