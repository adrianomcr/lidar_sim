# ROS interface

All topic names are relative, so they resolve in the node's namespace (the global namespace with
`example.launch`) and can be remapped. Parameters are private (`~`); see
[Configuration](configuration.md#parameters). Stamps come from `ros::Time::now()`, so
`/use_sim_time` is honored.

## Nodes

### `sim_lidar`

Simulates the LiDAR against the world file. A `world_file` ending in `.ply` or `.obj` is a triangle
mesh ray-cast on the GPU; the cloud, TF and stamps are unchanged
([triangle mesh](configuration.md#triangle-mesh)).

| Direction | Topic | Type | Notes |
| --- | --- | --- | --- |
| Subscribes | `lidar_odom_gt` | `nav_msgs/Odometry` | Sensor pose in `world_frame`. Poses are buffered over the revolution and interpolated per column. Twist is ignored. |
| Publishes | `velodyne_points` | `sensor_msgs/PointCloud2` | One cloud per revolution at `scan_rate`, in `lidar_frame`. The timestamp field follows `point_time` ([format](lidar_model.md#point-cloud-format)) |
| Publishes | `/tf` | `lidar_frame -> world_frame` | Ground-truth pose of the scan, inverted, because `tf_inverse` defaults to true. Set it to false to publish `world_frame -> tf_child_frame` instead (`tf_child_frame` defaults to `lidar_frame`) |

Until the first odometry message arrives the sensor stays at `initial_position` /
`initial_rpy_deg`.

### `sim_motion`

Moves the LiDAR along a circle ([Motion models](motion_models.md#circle-motionsimulator)).

| Direction | Topic | Type | Notes |
| --- | --- | --- | --- |
| Publishes | `lidar_odom_gt` | `nav_msgs/Odometry` | LiDAR pose, `world_frame` to `lidar_frame` |
| Publishes | `imu/data` | `sensor_msgs/Imu` | Ground-truth orientation, plus angular velocity and specific force in `lidar_frame` |
| Publishes | `marker_lidar` | `visualization_msgs/Marker` | Cylinder at the LiDAR pose |

All at `update_rate`. The angular velocity and the specific force include `imu/gyro_bias`,
`imu/accel_bias` and the Gaussian noise of `imu/gyro_noise_stddev` and `imu/accel_noise_stddev`.
The covariance diagonals of those two fields are the noise variances, and zero when the standard
deviation is zero. `sim_drone` publishes the same `imu/data`.

### `sim_drone`

Flies a quadrotor carrying the LiDAR ([Motion models](motion_models.md#quadrotor-dronesimulator)).
Publishes the three topics of `sim_motion`, plus:

| Direction | Topic | Type | Notes |
| --- | --- | --- | --- |
| Subscribes | `drone_goal` | `geometry_msgs/PoseStamped` | Fly to this position and yaw instead of the mission. The frame must be `world_frame` or empty |
| Publishes | `drone_odom_gt` | `nav_msgs/Odometry` | Drone body pose, `world_frame` to `drone_frame` |
| Publishes | `marker_setpoint` | `visualization_msgs/Marker` | Sphere at the goal or the active waypoint |
| Server | `drone_goal_marker` | interactive marker | RViz "Drone goal" display. Dragging it sets the goal ([live goal](motion_models.md#live-goal)) |

### `investigate`

Debugging tool. Subscribes to `velodyne_points` and prints `num_samples` evenly spread points of
every cloud with all their fields.

## Message contents

- **Odometry**: only the pose is filled. The twist and all covariances are zero.
- **IMU**: ideal measurements ([IMU model](motion_models.md#imu-model)). Covariances are zero.
- **Markers**: namespace `lidar_marker` or `setpoint_marker`, id 0, in `world_frame`. Size and
  color come from the parameters.

## Frames and TF

```mermaid
flowchart LR
  lidar -- "TF from sim_lidar, at scan_rate" --> world
  world -. "drone_odom_gt only, no TF" .-> drone
```

- The ground-truth transform is broadcast by `sim_lidar`, not by the motion node, at the scan
  rate. Its pose is the sensor at the start of the revolution and its stamp is that start time,
  matching the cloud stamp. A point with `time` $\tau$ was measured at `stamp + τ`, in the
  sensor frame at that instant, so the whole cloud placed by this one transform still carries
  the motion skew.
- By default `tf_inverse` is true, so the transform is `lidar -> world` with the inverse pose.
  A SLAM that publishes `map -> lidar` keeps `lidar`, and the tree is `map -> lidar -> world`.
  RViz with Fixed Frame `world` still places the cloud, since the lookup runs back along that chain.
- Set `tf_inverse: false` to publish `world -> tf_child_frame` instead. That child is `lidar`
  unless you rename it. A SLAM that also parents `lidar` then conflicts with it; set
  `tf_child_frame: lidar_gt` so the trees stay separate. With the SLAM map frame named `world`,
  RViz shows `lidar_gt` at the true pose and `lidar` at the estimated one.
- No TF is published for the `drone` frame. Publish one from `drone_odom_gt` if you need it.

## Publishing from the viewer

The viewer of a catkin build can stand in for `sim_lidar` plus `sim_motion` or `sim_drone`. Check
"Publish on ROS" in its ROS box, or start it with `--ros`. It becomes the node `lidar_sim_viewer`
and publishes the simulation it draws. It does not read its own topics back.

| Viewer motion | Stands in for | Published |
| --- | --- | --- |
| Static | `sim_lidar` with a fixed pose | `velodyne_points`, `/tf`, `lidar_odom_gt`, `imu/data`, `marker_lidar` (100 Hz) |
| Circle | `sim_lidar` + `sim_motion` | The same, at the `sim_motion` `update_rate` |
| Drone | `sim_lidar` + `sim_drone` | The same, plus `drone_odom_gt` and `marker_setpoint`. Subscribes to `drone_goal` |

- Frames, `point_time`, `tf_child_frame` and `tf_inverse` come from the parameter file, as for
  the nodes.
- The simulation runs in real time while publishing: the speed is locked to 1x. Stamps are wall
  clock, and Pause stops the messages; after a pause or Reset, the stamps continue from "now".
- A pose on `drone_goal` checks the viewer's Goal box and moves its sliders. There is no interactive
  marker, so RViz has no "Drone goal" handle here.
- If no master answers, the viewer offers to start `roscore`. If another node is already called
  `lidar_sim_viewer`, it refuses; start it with `__name:=<other name>`.
- Do not run it together with `example.launch`: both publish the same topics.

## Driving the LiDAR from another source

`sim_lidar` only needs poses on `lidar_odom_gt`, so the motion nodes can be replaced by anything
that publishes `nav_msgs/Odometry`: a bag file, another simulator, or a single message for a
static sensor:

```bash
rostopic pub -1 /lidar_odom_gt nav_msgs/Odometry \
  "{header: {frame_id: world}, pose: {pose: {position: {x: -12, y: 3, z: 6}, orientation: {w: 1}}}}"
```

To publish the cloud somewhere else, remap it in a launch file:

```xml
<node pkg="lidar_sim" type="sim_lidar" name="sim_lidar">
  <remap from="velodyne_points" to="/sensors/lidar/points"/>
  <param name="world_file" value="$(find lidar_sim)/config/worlds/hangar_airplane.yaml"/>
  <param name="lidar_file" value="$(find lidar_sim)/config/lidars/velodyne_vlp16.yaml"/>
</node>
```
