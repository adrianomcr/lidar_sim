#ifndef LIDAR_SIM_SIM_CONFIG_H
#define LIDAR_SIM_SIM_CONFIG_H

#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "lidar_sim/lidar_scanner.h"
#include "lidar_sim/return_channel.h"
#include "lidar_sim/motion/drone_simulator.h"
#include "lidar_sim/motion/motion_simulator.h"

namespace YAML {
class Node;
}

namespace lidar_sim {

/// RViz marker size and color stored in params.yaml. The viewer does not draw these; they are kept
/// so saving the file does not drop the values the ROS nodes read.
struct MarkerStyle {
  Eigen::Vector3d scale = Eigen::Vector3d(0.8, 0.8, 0.35);
  Eigen::Vector4d color = Eigen::Vector4d(0.3, 0.3, 1.0, 0.5);
};

/// One waypoint as written in params.yaml. `yaw_deg` is degrees; `DroneSimulator` wants radians.
/// `hold` is how long to stay after the drone arrives, before the next waypoint.
struct WaypointSpec {
  double hold = 0.0;
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  double yaw_deg = 0.0;
};

/// Contents of a LiDAR model file (config/lidars/*.yaml): the sensor itself, independent of
/// where it is mounted and of how the simulation runs. Angles are in degrees, as in the file.
struct LidarModel {
  std::string name;  ///< Display name, such as "Ouster OS1-64". Optional in the file.
  double scan_rate = 10.0;
  int num_azimuth_steps = 1024;
  /// Evenly spaced rings. With a beam table these mirror it: its size, first and last angle.
  int num_rings = 64;
  double min_elevation_deg = -45.0;
  double max_elevation_deg = 45.0;
  /// Elevation of each ring, from the lowest up. Empty means evenly spaced rings.
  std::vector<double> elevations_deg;
  double min_range = 1.0;
  double max_range = 100.0;
  double range_noise_stddev = 0.0;
  bool counterclockwise = false;
  double azimuth_offset_deg = 180.0;
  ReturnChannel signal;
  ReturnChannel reflectivity;
  bool publish_ring = true;
};

/// Contents of config/params.yaml.
///
/// The same file feeds the ROS launch file and the standalone viewer. Mounts and waypoint
/// headings stay in degrees here, matching the file, and are converted when a simulator config
/// is built. The LiDAR model is a separate file, see LidarModel.
struct SimulationConfig {
  struct Lidar {
    std::string world_frame = "world";
    std::string lidar_frame = "lidar";
    /// Child frame of the ground-truth TF. Empty means the same as `lidar_frame`.
    std::string tf_child_frame = "lidar";
    /// Publish `lidar_frame` -> `world_frame` with the inverse pose, so a SLAM can parent
    /// `lidar_frame`. `tf_child_frame` is then unused.
    bool tf_inverse = true;
    /// Per-point timestamp layout: `sim`, `velodyne`, or `ouster`.
    std::string point_time = "sim";
    bool disable_skew = false;
    /// Constant `intensity` field, used only when the model defines neither signal nor reflectivity.
    double intensity = 60.0;
    /// ρ of a mesh hit that has no texture, face color, vertex color, or material color.
    /// 1 is a 100% Lambertian target. Above 1 is a retroreflector.
    double default_reflectivity = 1.0;
    int num_threads = 8;
    ReturnChannel signal;
    ReturnChannel reflectivity;
    bool publish_ring = true;
    Eigen::Vector3d initial_position = Eigen::Vector3d(0.0, 0.0, 2.0);
    Eigen::Vector3d initial_rpy_deg = Eigen::Vector3d::Zero();

    /// Scanner for `model` run with these settings.
    LidarConfig scannerConfig(const LidarModel& model) const;
    Eigen::Quaterniond initialOrientation() const;
  } lidar;

  struct Motion {
    std::string world_frame = "world";
    std::string lidar_frame = "lidar";
    double update_rate = 50.0;
    double gravity = 9.81;
    double start_delay = 0.0;
    Eigen::Vector3d initial_position = Eigen::Vector3d::Zero();
    Eigen::Vector3d initial_rpy_deg = Eigen::Vector3d::Zero();
    Eigen::Vector3d lidar_mount_rpy_deg = Eigen::Vector3d::Zero();
    ImuError imu;  ///< Gyro and accelerometer bias and noise. Zero is an ideal IMU.
    Eigen::Vector3d trajectory_center = Eigen::Vector3d::Zero();
    double trajectory_radius = 1.0;
    double trajectory_linear_speed = 0.0;  ///< Tangential speed [m/s]. Divided by the radius for rad/s.
    Eigen::Vector3d trajectory_normal = Eigen::Vector3d::UnitZ();  ///< (0, 0, 1) is parallel to xy.
    double position_gain = 0.0;
    double velocity_gain = 0.0;
    MarkerStyle lidar_marker;

    MotionSimulator::Config simulatorConfig() const;
  } motion;

  struct Drone {
    std::string world_frame = "world";
    std::string lidar_frame = "lidar";
    std::string drone_frame = "drone";
    double update_rate = 50.0;
    double gravity = 9.81;
    double drag_coefficient = 0.0;
    double hover_duration = 0.0;
    double min_attitude_control_altitude = 0.0;
    Eigen::Vector3d initial_position = Eigen::Vector3d::Zero();
    Eigen::Vector3d initial_rpy_deg = Eigen::Vector3d::Zero();
    Eigen::Vector3d lidar_mount_rpy_deg = Eigen::Vector3d::Zero();
    ImuError imu;  ///< Gyro and accelerometer bias and noise. Zero is an ideal IMU.
    double cruise_speed = 1.0;
    double distance_gain = 1.0;
    double velocity_gain = 1.0;
    double attitude_gain = 1.0;
    double max_thrust_to_weight = 1.3;
    double max_yaw_rate = 0.3;
    /// Distance at which a waypoint counts as reached [m].
    double arrival_distance = 0.5;
    std::vector<WaypointSpec> waypoints;
    MarkerStyle lidar_marker;
    MarkerStyle setpoint_marker;

    DroneSimulator::Config simulatorConfig() const;
  } drone;
};

/// Parse one top-level section of params.yaml, given the map under that key. `path` prefixes the
/// keys in error messages, for example "sim_lidar/". The ROS nodes call these on their private
/// namespace, so the nodes and the viewer accept exactly the same parameters.
/// @throws std::runtime_error if a required value is absent or mistyped.
SimulationConfig::Lidar parseLidarParams(const YAML::Node& node, const std::string& path);
SimulationConfig::Motion parseMotionParams(const YAML::Node& node, const std::string& path);
SimulationConfig::Drone parseDroneParams(const YAML::Node& node, const std::string& path);

/// Reads the sections `sim_lidar`, `sim_motion` and `sim_drone` of a parameter file.
/// @throws std::runtime_error if the file is missing or a required value is absent or mistyped.
SimulationConfig loadSimulationConfig(const std::string& path);

/// Writes `config` as params.yaml. The file is replaced only after the new contents are complete.
/// @throws std::runtime_error if the path cannot be written.
void saveSimulationConfig(const std::string& path, const SimulationConfig& config);

/// Parse a LiDAR model, given the root map of its file. `path` prefixes keys in error messages.
/// @throws std::runtime_error if a required value is absent or mistyped.
LidarModel parseLidarModel(const YAML::Node& node, const std::string& path);

/// Reads a LiDAR model file.
/// @throws std::runtime_error if the file is missing or a required value is absent or mistyped.
LidarModel loadLidarModel(const std::string& path);

/// Writes `model` as a LiDAR model file, replacing it only once the new contents are complete.
/// @throws std::runtime_error if the path cannot be written.
void saveLidarModel(const std::string& path, const LidarModel& model);

}  // namespace lidar_sim

#endif  // LIDAR_SIM_SIM_CONFIG_H
