# SENTON steering test 02 | Gazebo turning radius

26 December 2026 · ROS 2 Jazzy · Gazebo Harmonic

At the teleoperation limit of 0.400 rad, the simulated rear axle traced a circle **1.94 cm larger in radius (+2.50%)** than the ideal bicycle model predicted. The individual steering joints reached their predicted angles.

![Full left turn and radius over one revolution](steering_test_02.png)

| Quantity | Predicted | Observed |
| --- | ---: | ---: |
| Mean inner front angle | 0.46863 rad | 0.46863 rad |
| Mean outer front angle | 0.34817 rad | 0.34817 rad |
| Controller odometry circle | 77.34 cm | 77.34 cm |
| Gazebo rear axle circle | 77.34 cm | 79.28 cm |
| Gazebo vehicle midpoint circle | 79.05 cm | 81.08 cm |

## Measurement

The recording steering_test_02_0.mcap contains 16,603 messages across reference, joint states, controller odometry and Gazebo dynamic poses. The bridge omits entity names. All 4,277 pose arrays had eight entries. The first entry moved through the world and the remaining positions stayed within 0.000001 m of the expected local layout, consistent with the named Gazebo snapshot.

After allowing one simulation second for steering to settle, I selected one revolution by accumulating heading changes. The 1,601 poses span 2929.550 to 2949.919 simulation seconds and 359.97 degrees. Forward commands ranged from 0.154 to 0.336 m/s. The equivalent angle calculated from the reference stayed at 0.400 rad.

- Ideal radius in metres = 0.327 / tan(0.400).
- For each model pose (x, y, yaw), subtract 0.1635 × (cos(yaw), sin(yaw)) from (x, y) to locate the rear axle midpoint.
- Fit a circle by algebraic least squares to each trajectory separately. Average the distances to each fitted centre. The Gazebo rear axle centre of rotation was approximately (−4.33474, −0.66466) m. RMS radial variation was 1.61 mm. The plot centres both paths for radius comparison.
- Controller odometry and Gazebo use different origins. Each fit uses its own coordinate frame. The [analysis CSV](steering_test_02.csv) pairs each Gazebo sample with the latest command and nearest joint and odometry samples using simulation stamps. The reported joint and odometry summaries use their native samples within the same interval.

## Interpretation

The agreement of the two steering joints validates the angle calculation for this input. Controller odometry follows the ideal circle more closely than the simulated vehicle does. One variable-speed left turn cannot identify the cause of this difference, establish repeatability or determine the physical vehicle's limits.

The steering limits remain unchanged. For Pure Pursuit, the first comparison should use the same reference point for the [recorded path](trajectory_recording.md) and the controller. The measured radius applies to this full-left command in simulation.
