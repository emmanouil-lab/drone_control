# Flight record/replay workflow

This package keeps one clean workflow for repeatable MRS simulation tests:

- `record_mrs_flight.launch`: records a flight without commanding the UAV.
- `replay_mrs_flight.launch`: replays a recorded trajectory directly.
- `replay_filtered_path_yaw.launch`: filters a recorded CSV and replays it with passive yaw along the path.
- `replay_motion_with_planner_yaw.launch`: replays recorded motion while another planner controls yaw through `/best_view_point`.

Do not run more than one command source publishing to `/uav1/control_manager/reference` or `/uav1/control_manager/trajectory_reference` at the same time.

## 1. Record a random/manual/planner flight

Start the simulation, arm/offboard/takeoff, then start the recorder before flying manually or before starting the random planner:

```bash
roslaunch drone_control record_mrs_flight.launch \
  duration_sec:=300 \
  output_dir:=/workspaces/View_planning_ws/flight_records \
  run_name:=manual_or_random_01
```

Then fly with joystick/manual control, or run any planner that creates random motion.

The recorder writes:

```text
/workspaces/View_planning_ws/flight_records/manual_or_random_01/
  executed_odom.csv
  tf_pose.csv
  control_manager_reference.csv
  loop_reference.csv
  trajectory_reference.csv
  metadata.json
```

For repeatable motion replay, prefer `tf_pose.csv`. It is the actual UAV pose in `uav1/local_origin`.

## 2. Filter joystick/manual stops before replay

Manual joystick flights often contain short holds when the UAV cannot execute a complex low-speed motion. If those samples are replayed with their original timestamps, the UAV will hold again at the same places.

Use filtered replay to:

- drop near-duplicate/stationary positions,
- simplify almost-straight segments,
- smooth the remaining position points,
- retime the path from distance and nominal speed so recorded pauses are not replayed.

Direct filtered replay:

```bash
roslaunch drone_control replay_mrs_flight.launch \
  input_file:=/workspaces/View_planning_ws/flight_records/manual_or_random_01/tf_pose.csv \
  mode:=reference \
  topic:=/uav1/control_manager/reference \
  frame_id:=uav1/local_origin \
  filter_enabled:=true \
  filter_min_distance:=0.25 \
  filter_simplify_tolerance:=0.10 \
  filter_max_distance:=0.50 \
  filter_smoothing_window:=3 \
  filter_speed_mps:=0.5
```

Or write a filtered CSV first and inspect/reuse it:

```bash
rosrun drone_control flight_record_filter.py \
  --input /workspaces/View_planning_ws/flight_records/manual_or_random_01/tf_pose.csv \
  --output /workspaces/View_planning_ws/flight_records/manual_or_random_01/tf_pose_filtered.csv \
  --min-distance 0.25 \
  --simplify-tolerance 0.10 \
  --max-distance 0.50 \
  --smoothing-window 3 \
  --speed 0.5
```

Then replay the filtered file normally:

```bash
roslaunch drone_control replay_mrs_flight.launch \
  input_file:=/workspaces/View_planning_ws/flight_records/manual_or_random_01/tf_pose_filtered.csv \
  mode:=reference \
  topic:=/uav1/control_manager/reference \
  frame_id:=uav1/local_origin
```

Tuning:

- Increase `filter_min_distance` to remove more stop/noise samples.
- Increase `filter_simplify_tolerance` to use fewer points on straight parts.
- Decrease `filter_max_distance` if the UAV still moves point-to-point or hesitates between sparse references.
- Increase `filter_smoothing_window` or `filter_smoothing_passes` for smoother turns.
- Increase `filter_speed_mps` for faster replay after retiming.
- `speed_scale` still applies after retiming; effective speed is `filter_speed_mps * speed_scale`.
- Set `heading_mode:=path` if direct reference replay should point yaw along the replay path. `filter_heading_mode:=path` is still accepted for in-memory filtered replay when `filter_enabled:=true`. Keep the default `preserve` when yaw is handled elsewhere.

## 3. Replay filtered motion with passive path yaw

Use this when the recorded CSV should provide the motion and the UAV should simply face the direction it is moving, like the predefined loop in `iglov_control.launch`, but sourced from a saved CSV.

```bash
roslaunch drone_control replay_filtered_path_yaw.launch \
  input_file:=/workspaces/View_planning_ws/flight_records/manual_or_random_01/tf_pose.csv \
  frame_id:=uav1/local_origin \
  filter_enabled:=true \
  filter_min_distance:=0.25 \
  filter_simplify_tolerance:=0.10 \
  filter_max_distance:=0.50 \
  filter_smoothing_window:=3 \
  filter_speed_mps:=0.5 \
  heading_rate_limit:=1.5
```

This launch publishes directly to:

```text
/uav1/control_manager/reference
```

It does not need `/best_view_point`. Yaw is recomputed from the final replay path after filtering and after any `relative_to_current` offset. If you already wrote a filtered CSV first, run the same launch with `filter_enabled:=false`; `heading_mode:=path` still makes yaw follow the CSV path.

To keep recorded `x/y` but force a fixed altitude:

```bash
roslaunch drone_control replay_filtered_path_yaw.launch \
  input_file:=/workspaces/View_planning_ws/flight_records/manual_or_random_01/tf_pose.csv \
  altitude_source:=fixed \
  fixed_altitude:=1.5
```

## 4. Replay the same recorded flight

After restarting the same simulation world and completing takeoff/offboard, replay the recorded motion:

```bash
roslaunch drone_control replay_mrs_flight.launch \
  input_file:=/workspaces/View_planning_ws/flight_records/manual_or_random_01/tf_pose.csv \
  mode:=reference \
  topic:=/uav1/control_manager/reference \
  frame_id:=uav1/local_origin
```

If the UAV does not start from the same spawn pose, use relative replay:

```bash
roslaunch drone_control replay_mrs_flight.launch \
  input_file:=/workspaces/View_planning_ws/flight_records/manual_or_random_01/tf_pose.csv \
  mode:=reference \
  topic:=/uav1/control_manager/reference \
  frame_id:=uav1/local_origin \
  relative_to_current:=true
```

## 5. Replay recorded motion with planner yaw

Use this when you want the recorded path to provide only motion direction/position, while your planner controls yaw by publishing a best-view point.

First start the planner that publishes:

```text
/best_view_point
```

Then replay the recorded motion through the planner-yaw mixer:

```bash
roslaunch drone_control replay_motion_with_planner_yaw.launch \
  input_file:=/workspaces/View_planning_ws/flight_records/manual_or_random_01/tf_pose.csv \
  best_view_topic:=/best_view_point \
  filter_enabled:=true \
  filter_min_distance:=0.25 \
  filter_simplify_tolerance:=0.10 \
  filter_max_distance:=0.50 \
  filter_smoothing_window:=3 \
  filter_speed_mps:=0.5 \
  relative_to_current:=false
```

By default, replayed altitude comes from the CSV `z` column. To keep the recorded `x/y` motion but force a fixed altitude, use:

```bash
roslaunch drone_control replay_motion_with_planner_yaw.launch \
  input_file:=/workspaces/View_planning_ws/flight_records/manual_or_random_01/tf_pose.csv \
  best_view_topic:=/best_view_point \
  altitude_source:=fixed \
  fixed_altitude:=1.5
```

Use `altitude_source:=csv` to use the recorded altitude. With `altitude_source:=fixed`, the fixed value overrides the replayed CSV altitude even if `relative_to_current:=true`.

If starting from a different initial pose:

```bash
roslaunch drone_control replay_motion_with_planner_yaw.launch \
  input_file:=/workspaces/View_planning_ws/flight_records/manual_or_random_01/tf_pose.csv \
  best_view_topic:=/best_view_point \
  relative_to_current:=true
```

This flow publishes:

```text
tf_pose.csv -> /uav1/motion/reference
/best_view_point -> planner yaw source
planner_yaw_mixer -> /uav1/control_manager/trajectory_reference
```

## Which CSV to use

- `tf_pose.csv`: replay what the UAV actually did. Best default for fair comparisons.
- `control_manager_reference.csv`: replay direct `ReferenceStamped` commands if that was the original control input.
- `trajectory_reference.csv`: replay `TrajectoryReference` commands if the tested planner produced them.
- `executed_odom.csv`: raw odometry log; useful for analysis, but usually not the replay input.
