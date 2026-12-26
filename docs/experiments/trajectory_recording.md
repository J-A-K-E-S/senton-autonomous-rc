# SENTON | Recording a reference path in Gazebo

26 December 2026 · ROS 2 Jazzy · Gazebo Harmonic

## What I tested

I drove the simulated SENTON around the island with a PS5 controller and recorded three runs. The goal was to produce a closed reference path for a future Pure Pursuit controller. All three runs were manually driven. Autonomous tracking remains untested.

## What changed between runs

| Run | Observation |
| --- | --- |
| [Lap 1](../images/trajectories/first_lap.png) | The plotted path comes close to the lower wall. |
| [Lap 2](../images/trajectories/lap_2.png) | The bag contains only controller odometry. The plot comes close to the upper-left corner of the island. |
| [Lap 3](../images/trajectories/lap_3.png) | The bag includes odometry, LiDAR scans and transforms. I selected the SLAM-based trace for smoothing. |

These were separate drives, so the plots alone cannot establish how much SLAM improved accuracy.

## Candidate path

![Orange recorded trace and blue smoothed path](../images/trajectories/lap_3_path.png)

The script reported 272 points over approximately 27.2 m, about 10 cm apart. The closest path points were 0.84 m from the outer wall and 0.68 m from the island in the plotted geometry. The vehicle body extends beyond those points.

The tightest estimated radius was **0.74 m**. The script flagged this because a 0.40 rad bicycle steering limit gives a minimum rear-axle radius of about **0.773 m** with a 0.327 m wheelbase. The warning depends on the steering limit and which point the recorded coordinates represent.

## Why the reference point matters

![Top view of the SENTON taking a left turn](../images/senton_turn.png)

In this example, A is halfway between the rear wheels. B is halfway between the axles, where the URDF places the ground frame named *base_footprint*. B is 16.35 cm ahead of A. If A traces a circle of radius 74 cm, B traces a circle of radius 75.78 cm. The diagram illustrates the geometry. It does not assign the recorded 74 cm to either point.

The URDF allows each front steering joint to turn up to 0.50 rad. During a turn the two wheels steer by different amounts, so the individual joint limit cannot be substituted directly for the bicycle steering angle.

## Reproduce the path check

From the workspace root, run the following in the original Python environment. The temporary directory keeps newly generated outputs separate from the committed files.

~~~bash
workdir=$(mktemp -d)
cp data/trajectories/lap_3.csv "$workdir/"
python3 tools/trajectory/clean_path.py "$workdir/lap_3.csv"
echo "$workdir"
~~~

The [recorded CSV](../../data/trajectories/lap_3.csv), [processed path](../../data/trajectories/lap_3_path.csv) and [map metadata](../../data/maps/track_map.yaml) are included in the repository. The raw ROS bags are stored locally.

## Steering validation

[Wheel angle measurements](steering_test_01.md) confirmed the expected steering response. [Gazebo pose measurements](steering_test_02.md) gave a rear axle radius of 79.28 cm at 0.400 rad. The comparison with the 74 cm bend remains provisional until the path reference point is confirmed.
