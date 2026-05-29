# drone_control

This package contains the MRS control-side utilities for the workspace. It does not implement the RTAB-Map SLAM pipeline or the C++ view planner. Its role is to take motion plans, recorded paths, or `/best_view_point` outputs and convert them into commands that the UAV can execute through the MRS control manager.

## Main Role

Use this package when you need to:

```text
generate simple loop motion
mix motion with planner yaw from /best_view_point
record MRS flight data to CSV
replay recorded CSV motion
bridge active_3d_planning trajectories into MRS references
publish odometry/TF adapters for planner-control integration
```

Do not run more than one command source publishing to the same MRS command topic at the same time.

Important command topics:

```text
/uav1/control_manager/reference
/uav1/control_manager/trajectory_reference
```

## Three Flight Modes

The package is used in three main ways:

```text
1. Predefined trajectory:
   mrs_planner_loop.launch generates a loop trajectory and uses /best_view_point for yaw.

2. Recorded trajectory:
   record_mrs_flight.launch records a joystick/keyboard/manual flight, then replay launch files run the saved CSV trajectory again.

3. Active 3D path planner:
   active_3d_planning_mrs.launch runs the active_3d_planning path planner and converts its trajectory to MRS references.
```

The active 3D path planner is experimental in this workspace. It has not been tuned enough to be the main reliable flight mode, but it is useful for tests where random/exploratory trajectories are needed.

## Launch Files

```text
launch/mrs_planner_loop.launch
```

Clean predefined loop-motion test with planner-controlled yaw. It runs:

```text
mrs_loop_trajectory.py
mrs_loop_iglov_mixer.py
mrs_pause_toggle.py
optional mrs_pause_keyboard.py
```

It expects `/best_view_point` from the current view planner and publishes:

```text
/uav1/control_manager/trajectory_reference
```

Run:

```bash
roslaunch drone_control mrs_planner_loop.launch
```

```text
launch/iglov_control.launch
```

Simple loop-motion command without planner yaw. It publishes directly to:

```text
/uav1/control_manager/reference
```

Use it only as a basic MRS motion test.

```text
launch/record_mrs_flight.launch
```

Records an MRS flight to CSV files under:

```text
/workspaces/View_planning_ws/flight_records
```

Run:

```bash
roslaunch drone_control record_mrs_flight.launch run_name:=test_01
```

```text
launch/replay_mrs_flight.launch
```

Generic CSV replay. It can replay recorded MRS references or trajectory references, with optional filtering/smoothing/retiming.

Run:

```bash
roslaunch drone_control replay_mrs_flight.launch input_file:=/path/to/tf_pose.csv
```

```text
launch/replay_filtered_path_yaw.launch
```

Replays a CSV path directly to MRS reference commands and computes yaw from the replayed path direction. It does not need `/best_view_point`.

```text
launch/replay_motion_with_planner_yaw.launch
```

Replays recorded x/y/z motion from CSV, but uses `/best_view_point` to control yaw through `mrs_loop_iglov_mixer.py`.

Data flow:

```text
CSV path -> /uav1/motion/reference
/best_view_point -> yaw target
mrs_loop_iglov_mixer.py -> /uav1/control_manager/trajectory_reference
```

```text
launch/active_3d_planning_mrs.launch
```

Integration launch for `active_3d_planning_app_reconstruction`. It adapts MRS odometry into the planner frame, starts the active 3D planner, converts its `MultiDOFJointTrajectory` output to MRS references, and can optionally defer launching RTAB-Map and the view planner.

Important note: this launch is separate from the current C++ `view_planning_node` workflow. Use it only when you intentionally want the active_3d_planning stack. In this workspace it is better treated as a random/exploratory trajectory test source than as the final polished flight planner.

## Scripts Kept

```text
scripts/mrs_loop_trajectory.py
```

Generates a simple loop/reference motion for MRS.

```text
scripts/mrs_loop_iglov_mixer.py
```

Combines a motion reference with `/best_view_point` and publishes an MRS `TrajectoryReference` with yaw aimed at the best view point.

```text
scripts/mrs_pause_toggle.py
scripts/mrs_pause_keyboard.py
```

Pause/resume helpers for loop-motion tests.

```text
scripts/mrs_flight_recorder.py
scripts/mrs_flight_replay.py
scripts/flight_record_filter.py
```

CSV record/replay/filter utilities. See `README_flight_record_replay.md` for the detailed workflow.

```text
scripts/odometry_frame_adapter.py
scripts/odometry_to_tf.py
```

Odometry frame adapter and TF publisher used by `active_3d_planning_mrs.launch`.

```text
scripts/multidof_to_mrs_reference.py
```

Converts `trajectory_msgs/MultiDOFJointTrajectory` commands into MRS `ReferenceStamped` commands.

```text
scripts/deferred_stack_launcher.py
scripts/planner_autostart.py
```

Optional startup helpers for the active_3d_planning integration.

## Removed Legacy Pieces

The package was cleaned to remove scripts and launch files that were not connected to the remaining launch workflows:

```text
Gazebo ground-truth trajectory launcher/script
PX4/MAVROS offboard test scripts
old pointcloud bridge script
unused MultiDOF-to-trajectory bridge
old standalone motion controller
legacy launch that started an old Python view planner
```

The current planner yaw source should be the C++ `view_planning_node` publishing:

```text
/best_view_point
```

## Build

From the workspace root:

```bash
source /opt/ros/noetic/setup.zsh
catkin build drone_control
source devel/setup.zsh
```

## Quick Checks

Before running a control launch, check that MRS is ready and that the UAV is in the expected frame:

```text
/uav1/estimation_manager/odom_main
/uav1/control_manager/reference
/uav1/control_manager/trajectory_reference
```

For planner-yaw launches, also check:

```text
/best_view_point
```

If the UAV does not move, verify that no other node is publishing to the same MRS command topic.
