# Autonomous RC Car | ARRMA SENTON

This project uses ROS 2 Jazzy and Gazebo Harmonic to develop autonomous driving software for a 1/10-scale ARRMA SENTON 223S BLX. The long-term goal is to follow a racing line, avoid obstacles and overtake a moving opponent on a closed course.

**Current status** — I mapped the simulated track with SLAM Toolbox, recorded three manually driven laps and compared the steering response with a kinematic bicycle model. The physical SENTON has arrived. Autonomous laps and physical testing are pending.

[Track map and reference path](#lidar-mapping-and-reference-path) · [Steering results](#gazebo-experiments) · [Run the simulation](#running-the-simulation) · [Roadmap](#roadmap)

## LiDAR mapping and reference path

I drove the simulated car with a PS5 controller. SLAM Toolbox used simulated RPLIDAR S2 scans to build an occupancy grid of the closed course at **5 cm per cell**. The third recording includes laser scans, odometry and transforms. I used the SLAM-based trajectory from that run to prepare a candidate path for Pure Pursuit.

| Recorded third lap | Smoothed reference path |
| --- | --- |
| ![SLAM-based trajectory around the island](docs/images/trajectories/lap_3.png) | ![Recorded trajectory and smoothed path](docs/images/trajectories/lap_3_path.png) |

The processed loop has **272 waypoints over 27.2 m**, spaced about 10 cm apart. Its tightest estimated bend has a radius of 74 cm. Comparing that bend with the steering test requires confirming which point on the car the recorded path represents. The path has yet to be tested under autonomous control.

[Occupancy grid](data/maps/track_map.pgm) · [Map metadata](data/maps/track_map.yaml) · [Recorded positions](data/trajectories/lap_3.csv) · [Reference waypoints](data/trajectories/lap_3_path.csv)

## Gazebo experiments

At a full-left command of 0.400 rad, the front wheels reached the angles predicted by Ackermann geometry. The rear axle followed a **79.28 cm** radius in Gazebo, **2.50% larger** than the ideal 77.34 cm. The measurement covers one settled revolution.

| Experiment | Result |
| --- | --- |
| [Manual laps and reference path](docs/experiments/trajectory_recording.md) | The third of three manually driven laps supplied the reference path. |
| [Steering response](docs/experiments/steering_test_01.md) | Both joints reached and stayed within 2% of their targets after 0.37 s of simulation time. |
| [Turning radius](docs/experiments/steering_test_02.md) | A circle fit to 1,601 Gazebo poses revealed the difference that controller odometry missed. |

![Predicted and simulated rear axle circles for the SENTON](docs/experiments/steering_test_02.png)

Controller odometry gave 77.34 cm. For an independent measurement, I moved each Gazebo pose 16.35 cm back along the vehicle heading to locate the rear axle midpoint, then fitted a circle to those points. This single left turn does not establish the cause of the difference or the physical car’s steering limits.

---

## Overview

The planned autonomy pipeline connects LiDAR mapping and localisation to trajectory planning, path tracking and low-level control. The next milestone is a C++ Pure Pursuit controller that follows the recorded path in Gazebo.

---

## Platform

### Vehicle

| Component | Specification |
|---|---|
| Chassis | ARRMA SENTON 223S BLX |
| Scale | 1/10 |
| Drivetrain | 4WD |
| Steering | Ackermann-style front steering |
| Motor | Spektrum 3100Kv brushless |
| Vehicle mass | 3.55 kg |

### Hardware targets and sensor plans

| Component | Hardware |
|---|---|
| Compute | NVIDIA Jetson Orin Nano Super |
| LiDAR | Slamtec RPLIDAR S2 |
| Depth Camera | Luxonis OAK-D S2 |
| IMU | Bosch BNO085 |
| Motor Control | VESC-compatible ESC |
| Power | Main LiPo with regulated DC-DC supply for compute/sensors |

The mounting design calls for a rigid bracket to maintain the relative alignment of the LiDAR and camera. Hardware integration and calibration are pending.

---

## Vehicle Parameters

| Parameter | Value |
|---|---:|
| Vehicle length | 558 mm |
| Vehicle width | 305 mm |
| Vehicle height | 210 mm |
| Wheelbase | 327 mm |
| Track width in Gazebo | 255 mm |
| Wheel diameter | 104 mm |
| Wheel width | 42 mm |
| Vehicle mass | 3.55 kg |

The [Xacro parameters](src/senton_description/urdf/senton_properties.xacro) and [controller settings](src/senton_description/config/controllers.yaml) both use a 255 mm track width. Physical measurements and steering limits still need verification.

---

## Current Robot Model

![ARRMA SENTON ROS 2 vehicle model in RViz with front steering joints](docs/images/senton_rviz.png)

*Current Xacro vehicle model visualised in RViz with TF frames, front steering assemblies and independently rotating wheels.*

## Gazebo Simulation

![ARRMA SENTON simulation model in Gazebo Harmonic](docs/images/senton_gazebo.png)

*ARRMA SENTON model running in Gazebo Harmonic with collision geometry, inertial properties and ROS 2 vehicle control.*

### Closed-Course Test Environment

![SENTON closed-course environment in Gazebo](docs/images/senton_closed_course_gazebo.png)

*Custom closed-course Gazebo environment with perimeter walls and a central island for LiDAR, SLAM, localisation and planning experiments.*

![RPLIDAR scan of the closed course in RViz](docs/images/senton_closed_course_rviz.png)

*Simulated RPLIDAR S2 scan visualised in RViz, showing the course boundaries and central island from the `/scan` topic.*

### Implemented features

- `base_footprint` ground reference frame
- `base_link` positioned at wheel-axis height
- Four wheel links generated from a reusable Xacro macro
- Separate front steering knuckle links and steering joints
- Collision geometry for the chassis and wheels
- Inertial properties for the chassis, wheels and steering knuckles
- Gazebo Harmonic vehicle spawning
- `ros2_control` integration through `gz_ros2_control`
- Simulated joint-state feedback through `joint_state_broadcaster`
- Ackermann steering control
- Rear-wheel traction in simulation
- Passive front wheel rotation
- Vehicle-level velocity commands using `TwistStamped`
- Controller-generated vehicle odometry
- Gazebo simulation clock bridged into ROS 2
- Automatic controller spawning from the Gazebo launch file

The simulation uses a rear-wheel-drive Ackermann abstraction even though the physical SENTON is mechanically 4WD. This provides a close match to the kinematic bicycle model used by the planned path-tracking and trajectory-planning stack while avoiding unnecessary drivetrain complexity at the targeted operating speeds.

---

## Software Stack

| Component | Technology | Status |
|---|---|---|
| Middleware | ROS 2 Jazzy | Implemented |
| Transform system | TF2 | Implemented |
| Simulation | Gazebo Harmonic | Implemented |
| Vehicle control | `ros2_control` + `ackermann_steering_controller` | Implemented |
| Vehicle odometry | Ackermann controller odometry | Implemented |
| Mapping | SLAM Toolbox | Demonstrated in Gazebo |
| Saved-map localisation | SLAM Toolbox | Pending |
| Bicycle model | Standalone C++ | Implemented with six test cases |
| Obstacle representation | `nav2_costmap_2d` | Planned |
| Local trajectory planning | Frenet-frame trajectory generation | Planned |
| Path tracking | Regulated Pure Pursuit | Planned |
| Opponent tracking | LiDAR clustering + state estimation | Planned |
| Compute target | NVIDIA Jetson Orin Nano Super | Target platform |

---

## Design Decisions

### Custom Frenet-frame planner

The planned local planner is a custom Frenet-frame trajectory generator. Candidate trajectories will be sampled as lateral offsets from a reference racing line and scored on lateral deviation, curvature, smoothness, obstacle clearance, vehicle constraints and duration.

This representation is well suited to racing because trajectories are expressed relative to the track rather than as arbitrary motions through a global Cartesian map. The time component of each trajectory will also provide the foundation for dynamic-opponent avoidance and overtaking.

### Obstacle representation

The planned obstacle layer uses `nav2_costmap_2d`. A custom planner will score candidate paths against this representation. Keeping the tracking controller separate allows it to be tested against a fixed reference path first.

### Classical robotics first

The first version uses geometric tracking and explicit vehicle constraints so that I can evaluate localisation, planning and steering separately. A later phase will investigate learned perception.

---

## Repository Structure

| Directory | Contents |
| --- | --- |
| [senton_description](src/senton_description/) | Vehicle model, controllers, launch files and Gazebo world |
| [senton_control](src/senton_control/) | C++ bicycle model, standalone simulation and tests |
| [Teleoperation](tools/teleop/) | PS5 driving interface |
| [Trajectory tools](tools/trajectory/) | ROS bag processing, plotting and path smoothing |
| [Data](data/) | Track map, recorded laps and processed reference path |
| [Experiments](docs/experiments/) | Methods, measurements, charts and CSV files |

## Running the Simulation

### Installation on Ubuntu 24.04

Start with [ROS 2 Jazzy Desktop and development tools](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) installed. The simulator uses Gazebo Harmonic. Use a new terminal and a fresh workspace directory.

```bash
source /opt/ros/jazzy/setup.bash
git clone https://github.com/J-A-K-E-S/senton-autonomous-rc.git ~/senton_ws
cd ~/senton_ws
# Run sudo rosdep init once if rosdep is not initialised yet.
rosdep update
rosdep install --from-paths src/senton_description --ignore-src --rosdistro jazzy -y
colcon build --packages-select senton_description --symlink-install
source install/setup.bash
```

In each additional terminal, source `/opt/ros/jazzy/setup.bash` and `~/senton_ws/install/setup.bash`. The commands above cover the vehicle simulation and RViz. Running SLAM Toolbox and the standalone analysis tools is separate.

### Launch the simulation

```bash
ros2 launch senton_description gazebo.launch.xml
```

This starts Gazebo Harmonic, spawns the vehicle, brings up the controllers and opens RViz.

### Test the standalone bicycle model

From the repository root, run the six C++ checks without launching Gazebo.

```bash
g++ -std=c++20 -Isrc/senton_control/include \
  src/senton_control/src/bicycle_model.cpp \
  src/senton_control/test/test_bicycle_model.cpp -o test_bicycle_model
./test_bicycle_model
```

### Drive the simulated vehicle

In a second terminal with the ROS environment sourced, send a velocity and yaw-rate command. Stop the publisher with Ctrl+C before using the PS5 interface.

```bash
ros2 topic pub -r 20 /ackermann_controller/reference geometry_msgs/msg/TwistStamped \
"{header: {frame_id: base_link}, twist: {linear: {x: 0.5}, angular: {z: 0.5}}}"
```

The controller converts this into per-wheel steering angles and rear-wheel velocities, and publishes odometry on `/ackermann_controller/odometry`.

### Visualise the kinematic model only

To inspect the URDF and TF tree in RViz without simulation:

```bash
ros2 launch senton_description display.launch.py
```

The Joint State Publisher GUI exposes the wheel and front steering joints, allowing the kinematic structure and TF tree to be verified manually.

---

## Roadmap

### V1 — Autonomous Racing (LiDAR)

**Vehicle model**

- [x] Create ROS 2 description package
- [x] Parameterise vehicle dimensions using Xacro
- [x] Model four wheels with a reusable macro
- [x] Add `base_footprint` and `base_link`
- [x] Add front steering knuckles
- [x] Verify steering and wheel joints in RViz
- [x] Add simplified chassis geometry
- [x] Add collision geometry and inertial properties
- [x] Add the LiDAR frame
- [ ] Add camera and IMU frames
- [ ] Refine chassis dimensions from physical measurements

**Simulation and vehicle control**

- [x] Create Gazebo world and spawn vehicle
- [x] Integrate `ros2_control` with Gazebo
- [x] Publish simulated joint-state feedback
- [x] Integrate the ROS 2 Ackermann steering controller
- [x] Implement rear-wheel traction model
- [x] Add vehicle-level velocity interface
- [x] Generate vehicle odometry
- [x] Bridge Gazebo simulation clock into ROS 2
- [x] Publish `odom -> base_footprint` transform
- [ ] Replace TF relay with native controller TF publishing
- [x] Simulate LiDAR and bridge scans into ROS 2
- [x] Drive the vehicle with a PS5 controller
- [x] Implement the C++ bicycle model and write six tests
- [x] Compare front steering angles with Ackermann predictions
- [ ] Add simulated camera and IMU

**Mapping and localisation**

- [x] Compare odometry and Gazebo turning radii for one full-left turn
- [x] Build track map using SLAM Toolbox
- [x] Extract and smooth a manually recorded reference path
- [ ] Verify localisation against a saved map
- [ ] Optimise the racing line and speed profile

**Planning and control**

- [ ] Implement Frenet trajectory generator and scoring
- [ ] Implement regulated pure pursuit controller
- [ ] Integrate obstacle costmap
- [ ] Static obstacle avoidance

**Dynamic racing**

- [ ] Detect and cluster moving opponent from LiDAR
- [ ] Track opponent state with a Kalman filter
- [ ] Predict opponent trajectory
- [ ] Incorporate dynamic obstacles into trajectory scoring
- [ ] Implement overtaking behaviour

**Physical deployment**

- [x] Receive the ARRMA SENTON 223S BLX platform
- [ ] Measure physical chassis and update simulation geometry
- [ ] Finalise sensor mounting and 3D-printed electronics deck
- [ ] Integrate Jetson compute platform
- [ ] Integrate motor and steering control
- [ ] Design regulated power distribution for compute and sensors
- [ ] Calibrate sensors and transforms
- [ ] Transfer autonomy stack from simulation
- [ ] Closed-course testing and sim-to-real tuning

### V2 — Vision Layer

- [ ] OAK-D stereo depth integration
- [ ] RTAB-Map visual SLAM
- [ ] Object detection on the OAK-D VPU
- [ ] Detection-to-costmap integration
- [ ] Sensor fusion evaluation

---

## References

- F1TENTH autonomous racing research and educational material
- Werling et al., *Optimal Trajectory Generation for Dynamic Street Scenarios in a Frenet Frame*, IEEE ICRA, 2010
- SLAM Toolbox
- ROS 2 and Navigation2 documentation

---

## AI-Assisted Development

**My contributions**

- URDF/Xacro vehicle modelling and configuration.
- Ackermann steering controller integration and ros2_control configuration.
- C++ kinematic bicycle model implementation.
- Simulation experiments and ROS 2 data collection.
- Interpretation and validation of experimental results.

**AI-assisted development**

ChatGPT and Claude helped with the following tasks.

- Gazebo track world creation.
- Bicycle model unit tests.
- Python teleoperation and trajectory processing scripts.
- Experimental data analysis and visualisation.
- Mathematical explanations, debugging and technical documentation.

---

## Author

**Jakes Jacob Mathew**<br>
BSc (Hons) Artificial Intelligence
