# SENTON steering validation | Test 01

26 December 2026 · Gazebo · ROS 2 Jazzy

**Question** — At full left input, do the two simulated steering joints reach the angles predicted by ideal Ackermann geometry?

![Steering command, front wheel response and odometry radius](steering_test_01.png)

## Findings

The first uninterrupted 0.400 rad command lasted 1.759 simulation seconds. Both joints entered and stayed within 2% of their respective targets after 0.366 s, until the command changed. This measures the response from the first full command. A smaller steering input began 0.037 s earlier.

| Quantity | Prediction | Mean from the recording |
| --- | ---: | ---: |
| Left (inner) wheel | 0.46863 rad | 0.46847 rad |
| Right (outer) wheel | 0.34817 rad | 0.34806 rad |
| Rear-axle radius | 77.34 cm | 77.39 cm from controller odometry |

The 0.400 rad command explains the steering reached during this run. Both simulated front wheels remained below their configured 0.500 rad joint limits. The brief fall in both wheel angles near 1.8 s followed a dip in the input.

## Method

- Input file was steering_test_01_0.mcap with 926 references, 3,381 joint samples and 3,388 odometry messages. Use ROS header stamps for simulation time. Zero on the chart is 1174.634 s on that clock.
- For forward motion, reconstruct equivalent steering as atan(0.327 × yaw rate / speed). At a stop the angle cannot be recovered from zero speed and zero yaw rate.
- For this left turn, the predicted rear-axle midpoint radius R is 0.327 / tan(0.400) metres. The left wheel target is atan(0.327 / (R − 0.1275)). The right wheel target is atan(0.327 / (R + 0.1275)).
- Average from 0.500 s after full input until the command first drops at 1.759 s. This includes 126 samples each for joint state and odometry. Compute the odometry radius as the mean of the individual forward speed / yaw rate ratios.
- The [aligned CSV](steering_test_01.csv) uses one row per joint sample, the last reference at or before it and the nearest odometry stamp. The analysis_window column marks the averaging interval with 1. Blank radius cells exclude low forward speed or low absolute yaw rate (at most 0.05 in SI units).

## Interpretation

Controller odometry uses vehicle kinematics, so its close agreement is an internal consistency check. [Test 02](steering_test_02.md) measures the rear axle path independently using Gazebo poses.
