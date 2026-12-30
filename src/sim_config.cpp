#include "lidar_sim/sim_config.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <utility>

#include <yaml-cpp/yaml.h>

#include <Eigen/Geometry>

#include "lidar_sim/math_utils.h"

namespace lidar_sim {
namespace {

std::string join(const std::string& path, const char* key) { return path + key; }

YAML::Node requireMap(const YAML::Node& parent, const char* key, const std::string& path) {
  const YAML::Node node = parent[key];
  if (!node || !node.IsMap()) {
    throw std::runtime_error("Missing '" + join(path, key) + "'");
  }
  return node;
}

double readDouble(const YAML::Node& parent, const char* key, const std::string& path) {
  const YAML::Node node = parent[key];
  const std::string name = join(path, key);
  if (!node) {
    throw std::runtime_error("Missing '" + name + "'");
  }
  try {
    return node.as<double>();
  } catch (const YAML::Exception&) {
    throw std::runtime_error("'" + name + "' must be a number");
  }
}

bool readBool(const YAML::Node& parent, const char* key, const std::string& path) {
  const YAML::Node node = parent[key];
  const std::string name = join(path, key);
  if (!node) {
    throw std::runtime_error("Missing '" + name + "'");
  }
  try {
    return node.as<bool>();
  } catch (const YAML::Exception&) {
    throw std::runtime_error("'" + name + "' must be a boolean");
  }
}

int readInt(const YAML::Node& parent, const char* key, const std::string& path) {
  const YAML::Node node = parent[key];
  const std::string name = join(path, key);
  if (!node) {
    throw std::runtime_error("Missing '" + name + "'");
  }
  try {
    return node.as<int>();
  } catch (const YAML::Exception&) {
    try {
      return static_cast<int>(std::lround(node.as<double>()));
    } catch (const YAML::Exception&) {
      throw std::runtime_error("'" + name + "' must be an integer");
    }
  }
}

std::string readString(const YAML::Node& parent, const char* key, const std::string& path) {
  const YAML::Node node = parent[key];
  const std::string name = join(path, key);
  if (!node) {
    throw std::runtime_error("Missing '" + name + "'");
  }
  try {
    return node.as<std::string>();
  } catch (const YAML::Exception&) {
    throw std::runtime_error("'" + name + "' must be a string");
  }
}

Eigen::VectorXd readVector(const YAML::Node& parent, const char* key, const std::string& path,
                           int size) {
  const YAML::Node node = parent[key];
  const std::string name = join(path, key);
  if (!node || !node.IsSequence() || static_cast<int>(node.size()) != size) {
    throw std::runtime_error("'" + name + "' must be a list of " + std::to_string(size) +
                             " numbers");
  }
  Eigen::VectorXd values(size);
  for (int i = 0; i < size; ++i) {
    try {
      values[i] = node[i].as<double>();
    } catch (const YAML::Exception&) {
      throw std::runtime_error("'" + name + "' must be a list of " + std::to_string(size) +
                               " numbers");
    }
  }
  return values;
}

std::vector<double> readNumberList(const YAML::Node& parent, const char* key,
                                   const std::string& path) {
  const YAML::Node node = parent[key];
  const std::string name = join(path, key);
  if (!node || !node.IsSequence() || node.size() == 0) {
    throw std::runtime_error("'" + name + "' must be a non-empty list of numbers");
  }
  std::vector<double> values;
  values.reserve(node.size());
  for (std::size_t i = 0; i < node.size(); ++i) {
    try {
      values.push_back(node[i].as<double>());
    } catch (const YAML::Exception&) {
      throw std::runtime_error("'" + name + "[" + std::to_string(i) + "]' must be a number");
    }
  }
  return values;
}

Eigen::Vector3d readVector3(const YAML::Node& parent, const char* key, const std::string& path) {
  return readVector(parent, key, path, 3);
}

Eigen::Vector4d readVector4(const YAML::Node& parent, const char* key, const std::string& path) {
  return readVector(parent, key, path, 4);
}

MarkerStyle readMarker(const YAML::Node& parent, const char* key, const std::string& path) {
  const YAML::Node node = requireMap(parent, key, path);
  const std::string nested = join(path, key) + "/";
  MarkerStyle marker;
  marker.scale = readVector3(node, "scale", nested);
  marker.color = readVector4(node, "color", nested);
  return marker;
}

std::vector<WaypointSpec> readWaypoints(const YAML::Node& parent, const std::string& path) {
  const YAML::Node list = parent["waypoints"];
  if (!list || !list.IsSequence()) {
    throw std::runtime_error("'" + path + "waypoints' must be a list");
  }
  std::vector<WaypointSpec> waypoints;
  for (std::size_t i = 0; i < list.size(); ++i) {
    const YAML::Node entry = list[i];
    const std::string name = path + "waypoints[" + std::to_string(i) + "]/";
    if (!entry.IsMap()) {
      throw std::runtime_error("'" + name + "' must be {hold, position, yaw_deg}");
    }
    if (entry["time"] && !entry["hold"]) {
      throw std::runtime_error("'" + name +
                               "time' is no longer used. Replace it with 'hold', the seconds to "
                               "stay after the drone arrives");
    }
    WaypointSpec waypoint;
    waypoint.hold = readDouble(entry, "hold", name);
    if (!(waypoint.hold >= 0.0) || !std::isfinite(waypoint.hold)) {
      throw std::runtime_error("'" + name + "hold' must be zero or positive");
    }
    waypoint.position = readVector3(entry, "position", name);
    waypoint.yaw_deg = readDouble(entry, "yaw_deg", name);
    waypoints.push_back(waypoint);
  }
  return waypoints;
}

std::string formatNumber(double value) {
  std::ostringstream out;
  out.setf(std::ios::fmtflags(0), std::ios::floatfield);
  out.precision(10);
  out << value;
  return out.str();
}

template <typename Derived>
std::string formatVector(const Eigen::MatrixBase<Derived>& values) {
  std::ostringstream out;
  out << "[";
  for (int i = 0; i < values.size(); ++i) {
    if (i > 0) {
      out << ", ";
    }
    out << formatNumber(values(i));
  }
  out << "]";
  return out.str();
}

/// Flow list wrapped every `per_line` values, continuation lines indented by `indent`.
std::string formatList(const std::vector<double>& values, int per_line, const std::string& indent) {
  std::ostringstream out;
  out << "[";
  for (std::size_t i = 0; i < values.size(); ++i) {
    if (i > 0) {
      out << (i % per_line == 0 ? ",\n" + indent : ", ");
    }
    out << formatNumber(values[i]);
  }
  out << "]";
  return out.str();
}

void writeFileAtomically(const std::string& path, const std::string& contents) {
  const std::string temporary = path + ".tmp";
  {
    std::ofstream file(temporary);
    if (!file) {
      throw std::runtime_error("Cannot write '" + temporary + "'");
    }
    file << contents;
    if (!file) {
      throw std::runtime_error("Cannot write '" + temporary + "'");
    }
  }
  if (std::rename(temporary.c_str(), path.c_str()) != 0) {
    std::remove(temporary.c_str());
    throw std::runtime_error("Cannot replace '" + path + "'");
  }
}

YAML::Node loadYamlFile(const std::string& path, const char* what) {
  try {
    return YAML::LoadFile(path);
  } catch (const YAML::Exception& e) {
    throw std::runtime_error(std::string("Cannot read ") + what + " '" + path + "': " + e.what());
  }
}

// Keys of a LiDAR model file. sim_lidar rejects them, so a params.yaml written before the model
// moved to its own file fails with a clear message instead of silently ignoring them.
const char* const kLidarModelKeys[] = {"scan_rate",          "num_azimuth_steps",
                                       "num_rings",          "min_elevation_deg",
                                       "max_elevation_deg",  "elevations_deg",
                                       "min_range",          "max_range",
                                       "range_noise_stddev", "counterclockwise",
                                       "azimuth_offset_deg"};

void writeMarker(std::ostream& out, const std::string& indent, const std::string& name,
                 const MarkerStyle& marker) {
  out << indent << name << ":\n";
  out << indent << "  scale: " << formatVector(marker.scale) << "\n";
  out << indent << "  color: " << formatVector(marker.color) << "\n";
}

bool hasKey(const YAML::Node& node, const char* key) {
  const YAML::Node child = node[key];
  return child && !child.IsNull();
}

/// Absent `imu` keeps an ideal measurement. A present block requires every field.
ImuError readImu(const YAML::Node& parent, const std::string& path) {
  ImuError imu;
  if (!hasKey(parent, "imu")) {
    return imu;
  }
  const YAML::Node node = requireMap(parent, "imu", path);
  const std::string imu_path = path + "imu/";
  imu.gyro_noise_stddev = readDouble(node, "gyro_noise_stddev", imu_path);
  imu.accel_noise_stddev = readDouble(node, "accel_noise_stddev", imu_path);
  imu.gyro_bias = readVector3(node, "gyro_bias", imu_path);
  imu.accel_bias = readVector3(node, "accel_bias", imu_path);
  if (imu.gyro_noise_stddev < 0.0 || imu.accel_noise_stddev < 0.0) {
    throw std::runtime_error("'" + imu_path +
                             "gyro_noise_stddev' and 'accel_noise_stddev' must not be negative");
  }
  return imu;
}

void writeImu(std::ostream& out, const ImuError& imu) {
  out << "  imu:\n";
  out << "    gyro_noise_stddev: " << formatNumber(imu.gyro_noise_stddev) << "\n";
  out << "    accel_noise_stddev: " << formatNumber(imu.accel_noise_stddev) << "\n";
  out << "    gyro_bias: " << formatVector(imu.gyro_bias) << "\n";
  out << "    accel_bias: " << formatVector(imu.accel_bias) << "\n";
}

// The circle used to be two axes plus an angular speed. A file from before that change still loads:
// linear_speed = angular_speed * radius, and the normal is first_axis × second_axis.
void readTrajectory(const YAML::Node& trajectory, const std::string& path,
                    SimulationConfig::Motion& motion) {
  motion.trajectory_center = readVector3(trajectory, "center", path);
  motion.trajectory_radius = readDouble(trajectory, "radius", path);
  if (hasKey(trajectory, "linear_speed") && hasKey(trajectory, "normal")) {
    motion.trajectory_linear_speed = readDouble(trajectory, "linear_speed", path);
    motion.trajectory_normal = readVector3(trajectory, "normal", path);
    return;
  }
  if (hasKey(trajectory, "angular_speed") && hasKey(trajectory, "first_axis") &&
      hasKey(trajectory, "second_axis")) {
    const double angular_speed = readDouble(trajectory, "angular_speed", path);
    const Eigen::Vector3d first_axis = readVector3(trajectory, "first_axis", path);
    const Eigen::Vector3d second_axis = readVector3(trajectory, "second_axis", path);
    const Eigen::Vector3d normal = first_axis.cross(second_axis);
    if (normal.norm() == 0.0) {
      throw std::runtime_error(
          "'" + path + "first_axis' and '" + path + "second_axis' must not be parallel");
    }
    motion.trajectory_linear_speed = angular_speed * motion.trajectory_radius;
    motion.trajectory_normal = normal;
    return;
  }
  throw std::runtime_error(
      "'" + path + "' needs linear_speed and normal. An older file can instead give "
      "angular_speed, first_axis and second_axis");
}

}  // namespace

LidarConfig SimulationConfig::Lidar::scannerConfig(const LidarModel& model) const {
  LidarConfig config;
  config.scan_rate = model.scan_rate;
  config.num_azimuth_steps = model.num_azimuth_steps;
  config.num_rings = model.num_rings;
  config.min_elevation = degToRad(model.min_elevation_deg);
  config.max_elevation = degToRad(model.max_elevation_deg);
  for (double elevation_deg : model.elevations_deg) {
    config.elevations.push_back(degToRad(elevation_deg));
  }
  config.min_range = model.min_range;
  config.max_range = model.max_range;
  config.range_noise_stddev = model.range_noise_stddev;
  config.counterclockwise = model.counterclockwise;
  config.azimuth_offset = degToRad(model.azimuth_offset_deg);
  config.disable_skew = disable_skew;
  config.intensity = static_cast<float>(intensity);
  config.num_threads = num_threads;
  config.signal = model.signal;
  config.reflectivity = model.reflectivity;
  config.publish_ring = model.publish_ring;
  return config;
}

Eigen::Quaterniond SimulationConfig::Lidar::initialOrientation() const {
  return quaternionFromRpyDegrees(initial_rpy_deg);
}

MotionSimulator::Config SimulationConfig::Motion::simulatorConfig() const {
  MotionSimulator::Config config;
  config.gravity = gravity;
  config.start_delay = start_delay;
  config.position_gain = position_gain;
  config.velocity_gain = velocity_gain;
  config.initial_position = initial_position;
  config.initial_orientation = quaternionFromRpyDegrees(initial_rpy_deg);
  config.lidar_mount = quaternionFromRpyDegrees(lidar_mount_rpy_deg);
  config.imu = imu;
  config.trajectory.center = trajectory_center;
  config.trajectory.radius = trajectory_radius;
  config.trajectory.angular_speed =
      angularSpeedFromLinear(trajectory_linear_speed, trajectory_radius);
  circleAxesFromNormal(trajectory_normal, config.trajectory.first_axis,
                       config.trajectory.second_axis);
  return config;
}

DroneSimulator::Config SimulationConfig::Drone::simulatorConfig() const {
  DroneSimulator::Config config;
  config.gravity = gravity;
  config.drag_coefficient = drag_coefficient;
  config.hover_duration = hover_duration;
  config.min_attitude_control_altitude = min_attitude_control_altitude;
  config.initial_position = initial_position;
  config.initial_orientation = quaternionFromRpyDegrees(initial_rpy_deg);
  config.lidar_mount = quaternionFromRpyDegrees(lidar_mount_rpy_deg);
  config.imu = imu;
  config.controller.gravity = gravity;
  config.controller.cruise_speed = cruise_speed;
  config.controller.distance_gain = distance_gain;
  config.controller.velocity_gain = velocity_gain;
  config.controller.attitude_gain = attitude_gain;
  config.controller.max_thrust_to_weight = max_thrust_to_weight;
  config.controller.max_yaw_rate = max_yaw_rate;
  config.arrival_distance = arrival_distance;
  config.waypoints.reserve(waypoints.size());
  for (const WaypointSpec& spec : waypoints) {
    Waypoint waypoint;
    waypoint.hold = spec.hold;
    waypoint.position = spec.position;
    waypoint.yaw = degToRad(spec.yaw_deg);
    config.waypoints.push_back(waypoint);
  }
  return config;
}

SimulationConfig::Lidar parseLidarParams(const YAML::Node& node, const std::string& path) {
  for (const char* key : kLidarModelKeys) {
    if (hasKey(node, key)) {
      throw std::runtime_error("'" + join(path, key) +
                               "' belongs in the LiDAR model file (config/lidars/), not in the "
                               "parameters. Remove it here");
    }
  }
  SimulationConfig::Lidar lidar;
  lidar.world_frame = readString(node, "world_frame", path);
  lidar.lidar_frame = readString(node, "lidar_frame", path);
  lidar.tf_child_frame = lidar.lidar_frame;
  if (hasKey(node, "tf_child_frame")) {
    lidar.tf_child_frame = readString(node, "tf_child_frame", path);
  }
  if (lidar.tf_child_frame.empty()) {
    lidar.tf_child_frame = lidar.lidar_frame;
  }
  if (hasKey(node, "tf_inverse")) {
    lidar.tf_inverse = readBool(node, "tf_inverse", path);
  }
  if (lidar.tf_inverse && lidar.world_frame == lidar.lidar_frame) {
    throw std::runtime_error("'" + path +
                             "': tf_inverse needs world_frame and lidar_frame to differ");
  }
  if (hasKey(node, "point_time")) {
    lidar.point_time = readString(node, "point_time", path);
  }
  if (lidar.point_time != "sim" && lidar.point_time != "velodyne" &&
      lidar.point_time != "ouster") {
    throw std::runtime_error("'" + path + "point_time' must be 'sim', 'velodyne', or 'ouster'");
  }
  lidar.disable_skew = readBool(node, "disable_skew", path);
  lidar.intensity = readDouble(node, "intensity", path);
  if (hasKey(node, "default_reflectivity")) {
    lidar.default_reflectivity = readDouble(node, "default_reflectivity", path);
  }
  if (!(lidar.default_reflectivity >= 0.0) || !std::isfinite(lidar.default_reflectivity)) {
    throw std::runtime_error("'" + path + "default_reflectivity' must be zero or positive");
  }
  lidar.num_threads = readInt(node, "num_threads", path);
  lidar.initial_position = readVector3(node, "initial_position", path);
  lidar.initial_rpy_deg = readVector3(node, "initial_rpy_deg", path);
  return lidar;
}

SimulationConfig::Motion parseMotionParams(const YAML::Node& node, const std::string& path) {
  SimulationConfig::Motion motion;
  motion.world_frame = readString(node, "world_frame", path);
  motion.lidar_frame = readString(node, "lidar_frame", path);
  motion.update_rate = readDouble(node, "update_rate", path);
  motion.gravity = readDouble(node, "gravity", path);
  motion.start_delay = readDouble(node, "start_delay", path);
  motion.initial_position = readVector3(node, "initial_position", path);
  motion.initial_rpy_deg = readVector3(node, "initial_rpy_deg", path);
  motion.lidar_mount_rpy_deg = readVector3(node, "lidar_mount_rpy_deg", path);
  motion.imu = readImu(node, path);
  const YAML::Node trajectory = requireMap(node, "trajectory", path);
  readTrajectory(trajectory, path + "trajectory/", motion);
  const YAML::Node tracking = requireMap(node, "tracking", path);
  motion.position_gain = readDouble(tracking, "position_gain", path + "tracking/");
  motion.velocity_gain = readDouble(tracking, "velocity_gain", path + "tracking/");
  motion.lidar_marker = readMarker(node, "lidar_marker", path);
  return motion;
}

SimulationConfig::Drone parseDroneParams(const YAML::Node& node, const std::string& path) {
  SimulationConfig::Drone drone;
  drone.world_frame = readString(node, "world_frame", path);
  drone.lidar_frame = readString(node, "lidar_frame", path);
  drone.drone_frame = readString(node, "drone_frame", path);
  drone.update_rate = readDouble(node, "update_rate", path);
  drone.gravity = readDouble(node, "gravity", path);
  drone.drag_coefficient = readDouble(node, "drag_coefficient", path);
  drone.hover_duration = readDouble(node, "hover_duration", path);
  drone.min_attitude_control_altitude = readDouble(node, "min_attitude_control_altitude", path);
  drone.initial_position = readVector3(node, "initial_position", path);
  drone.initial_rpy_deg = readVector3(node, "initial_rpy_deg", path);
  drone.lidar_mount_rpy_deg = readVector3(node, "lidar_mount_rpy_deg", path);
  drone.imu = readImu(node, path);
  const YAML::Node controller = requireMap(node, "controller", path);
  const std::string controller_path = path + "controller/";
  drone.cruise_speed = readDouble(controller, "cruise_speed", controller_path);
  drone.distance_gain = readDouble(controller, "distance_gain", controller_path);
  drone.velocity_gain = readDouble(controller, "velocity_gain", controller_path);
  drone.attitude_gain = readDouble(controller, "attitude_gain", controller_path);
  drone.max_thrust_to_weight = readDouble(controller, "max_thrust_to_weight", controller_path);
  drone.max_yaw_rate = readDouble(controller, "max_yaw_rate", controller_path);
  if (hasKey(node, "arrival_distance")) {
    drone.arrival_distance = readDouble(node, "arrival_distance", path);
  }
  if (!(drone.arrival_distance > 0.0) || !std::isfinite(drone.arrival_distance)) {
    throw std::runtime_error("'" + path + "arrival_distance' must be positive");
  }
  drone.waypoints = readWaypoints(node, path);
  drone.lidar_marker = readMarker(node, "lidar_marker", path);
  drone.setpoint_marker = readMarker(node, "setpoint_marker", path);
  return drone;
}

ReturnChannel readReturnChannel(const YAML::Node& parent, const char* key, const std::string& path,
                                bool signal) {
  ReturnChannel channel;
  if (!hasKey(parent, key)) {
    return channel;
  }
  const YAML::Node node = requireMap(parent, key, path);
  const std::string nested = path + key + "/";
  channel.enabled = true;
  channel.field = readString(node, "field", nested);
  if (channel.field.empty() || channel.field == "x" || channel.field == "y" || channel.field == "z" ||
      channel.field == "ring" || channel.field == "time" || channel.field == "t" ||
      channel.field == "azimuth" || channel.field == "distance" || channel.field == "return_number") {
    throw std::runtime_error("'" + nested + "field' cannot be '" + channel.field + "'");
  }
  channel.datatype = readInt(node, "datatype", nested);
  if (channel.datatype < 1 || channel.datatype > 8) {
    throw std::runtime_error("'" + nested + "datatype' must be a PointField code from 1 to 8");
  }
  channel.scale = readDouble(node, "scale", nested);
  channel.minimum = readDouble(node, "minimum", nested);
  channel.maximum = readDouble(node, "maximum", nested);
  if (!(channel.maximum >= channel.minimum)) {
    throw std::runtime_error("'" + nested + "maximum' must be at least 'minimum'");
  }
  if (signal) {
    channel.reference_range = readDouble(node, "reference_range", nested);
    if (!(channel.reference_range > 0.0)) {
      throw std::runtime_error("'" + nested + "reference_range' must be positive");
    }
  }
  return channel;
}

void writeReturnChannel(std::ostream& out, const char* key, const ReturnChannel& channel, bool signal) {
  if (!channel.enabled) {
    return;
  }
  out << key << ":\n";
  out << "  field: " << channel.field << "\n";
  out << "  datatype: " << channel.datatype << "\n";
  out << "  scale: " << formatNumber(channel.scale) << "\n";
  if (signal) {
    out << "  reference_range: " << formatNumber(channel.reference_range) << "\n";
  }
  out << "  minimum: " << formatNumber(channel.minimum) << "\n";
  out << "  maximum: " << formatNumber(channel.maximum) << "\n";
}

LidarModel parseLidarModel(const YAML::Node& node, const std::string& path) {
  if (!node.IsMap()) {
    throw std::runtime_error("A LiDAR model must be a map of parameters");
  }
  LidarModel model;
  if (hasKey(node, "name")) {
    model.name = readString(node, "name", path);
  }
  model.scan_rate = readDouble(node, "scan_rate", path);
  model.num_azimuth_steps = readInt(node, "num_azimuth_steps", path);
  if (hasKey(node, "elevations_deg")) {
    for (const char* key : {"num_rings", "min_elevation_deg", "max_elevation_deg"}) {
      if (hasKey(node, key)) {
        throw std::runtime_error("'" + join(path, key) +
                                 "' conflicts with 'elevations_deg'. Give either the beam table "
                                 "or num_rings, min_elevation_deg and max_elevation_deg");
      }
    }
    model.elevations_deg = readNumberList(node, "elevations_deg", path);
    if (!std::is_sorted(model.elevations_deg.begin(), model.elevations_deg.end())) {
      throw std::runtime_error("'" + join(path, "elevations_deg") +
                               "' must be sorted from the lowest ring up");
    }
    model.num_rings = static_cast<int>(model.elevations_deg.size());
    model.min_elevation_deg = model.elevations_deg.front();
    model.max_elevation_deg = model.elevations_deg.back();
  } else {
    model.num_rings = readInt(node, "num_rings", path);
    model.min_elevation_deg = readDouble(node, "min_elevation_deg", path);
    model.max_elevation_deg = readDouble(node, "max_elevation_deg", path);
  }
  model.min_range = readDouble(node, "min_range", path);
  model.max_range = readDouble(node, "max_range", path);
  model.range_noise_stddev = readDouble(node, "range_noise_stddev", path);
  model.counterclockwise = readBool(node, "counterclockwise", path);
  model.azimuth_offset_deg = readDouble(node, "azimuth_offset_deg", path);
  model.signal = readReturnChannel(node, "signal", path, true);
  model.reflectivity = readReturnChannel(node, "reflectivity", path, false);
  if (model.signal.enabled && model.reflectivity.enabled && model.signal.field == model.reflectivity.field) {
    throw std::runtime_error("'" + path + "signal' and 'reflectivity' cannot share a field name");
  }
  if (hasKey(node, "publish_ring")) {
    model.publish_ring = readBool(node, "publish_ring", path);
  }
  return model;
}

LidarModel loadLidarModel(const std::string& path) {
  const YAML::Node root = loadYamlFile(path, "LiDAR model");
  try {
    return parseLidarModel(root, "");
  } catch (const YAML::Exception& e) {
    throw std::runtime_error("Invalid LiDAR model '" + path + "': " + e.what());
  } catch (const std::runtime_error& e) {
    throw std::runtime_error("Invalid LiDAR model '" + path + "': " + e.what());
  }
}

void saveLidarModel(const std::string& path, const LidarModel& model) {
  std::ostringstream out;
  out << "# LiDAR model for lidar_sim. Units are SI (m, s); keys ending in _deg are in degrees.\n";
  out << "# Mounting, frames and threads are in params.yaml, not here.\n\n";
  if (!model.name.empty()) {
    out << "name: " << YAML::Node(model.name) << "\n";
  }
  out << "scan_rate: " << formatNumber(model.scan_rate) << "\n";
  out << "num_azimuth_steps: " << model.num_azimuth_steps << "\n";
  if (model.elevations_deg.empty()) {
    out << "num_rings: " << model.num_rings << "\n";
    out << "min_elevation_deg: " << formatNumber(model.min_elevation_deg) << "\n";
    out << "max_elevation_deg: " << formatNumber(model.max_elevation_deg) << "\n";
  } else {
    out << "elevations_deg: " << formatList(model.elevations_deg, 8, "  ") << "\n";
  }
  out << "min_range: " << formatNumber(model.min_range) << "\n";
  out << "max_range: " << formatNumber(model.max_range) << "\n";
  out << "range_noise_stddev: " << formatNumber(model.range_noise_stddev) << "\n";
  out << "counterclockwise: " << (model.counterclockwise ? "true" : "false") << "\n";
  out << "azimuth_offset_deg: " << formatNumber(model.azimuth_offset_deg) << "\n";
  writeReturnChannel(out, "signal", model.signal, true);
  writeReturnChannel(out, "reflectivity", model.reflectivity, false);
  out << "publish_ring: " << (model.publish_ring ? "true" : "false") << "\n";
  writeFileAtomically(path, out.str());
}

SimulationConfig loadSimulationConfig(const std::string& path) {
  const YAML::Node root = loadYamlFile(path, "parameters");

  SimulationConfig config;
  try {
    config.lidar = parseLidarParams(requireMap(root, "sim_lidar", ""), "sim_lidar/");
    config.motion = parseMotionParams(requireMap(root, "sim_motion", ""), "sim_motion/");
    config.drone = parseDroneParams(requireMap(root, "sim_drone", ""), "sim_drone/");
  } catch (const YAML::Exception& e) {
    throw std::runtime_error("Invalid parameters '" + path + "': " + e.what());
  } catch (const std::runtime_error& e) {
    throw std::runtime_error("Invalid parameters '" + path + "': " + e.what());
  }
  return config;
}

void saveSimulationConfig(const std::string& path, const SimulationConfig& config) {
  std::ostringstream out;
  out << "# Runtime parameters of the lidar_sim nodes and of lidar_sim_viewer.\n";
  out << "#\n";
  out << "# Each top-level key is the private namespace of one ROS node. Units are SI\n";
  out << "# (m, s, rad/s); parameters ending in _deg are in degrees. Orientations are\n";
  out << "# [roll, pitch, yaw] applied as Rz(yaw) * Ry(pitch) * Rx(roll).\n";
  out << "# The world file and the LiDAR model file are chosen separately (launch arguments\n";
  out << "# `world` and `lidar`, or the viewer).\n\n";

  const SimulationConfig::Lidar& lidar = config.lidar;
  out << "sim_lidar:\n";
  out << "  world_frame: " << lidar.world_frame << "\n";
  out << "  lidar_frame: " << lidar.lidar_frame << "\n";
  out << "  tf_child_frame: " << lidar.tf_child_frame << "\n";
  out << "  tf_inverse: " << (lidar.tf_inverse ? "true" : "false") << "\n";
  out << "  point_time: " << lidar.point_time << "\n\n";
  out << "  disable_skew: " << (lidar.disable_skew ? "true" : "false") << "\n";
  out << "  intensity: " << formatNumber(lidar.intensity) << "\n";
  out << "  default_reflectivity: " << formatNumber(lidar.default_reflectivity) << "\n";
  out << "  num_threads: " << lidar.num_threads << "\n\n";
  out << "  initial_position: " << formatVector(lidar.initial_position) << "\n";
  out << "  initial_rpy_deg: " << formatVector(lidar.initial_rpy_deg) << "\n\n";

  const SimulationConfig::Motion& motion = config.motion;
  out << "sim_motion:\n";
  out << "  world_frame: " << motion.world_frame << "\n";
  out << "  lidar_frame: " << motion.lidar_frame << "\n";
  out << "  update_rate: " << formatNumber(motion.update_rate) << "\n";
  out << "  gravity: " << formatNumber(motion.gravity) << "\n\n";
  out << "  start_delay: " << formatNumber(motion.start_delay) << "\n";
  out << "  initial_position: " << formatVector(motion.initial_position) << "\n";
  out << "  initial_rpy_deg: " << formatVector(motion.initial_rpy_deg) << "\n";
  out << "  lidar_mount_rpy_deg: " << formatVector(motion.lidar_mount_rpy_deg) << "\n";
  writeImu(out, motion.imu);
  out << "\n";
  out << "  trajectory:\n";
  out << "    center: " << formatVector(motion.trajectory_center) << "\n";
  out << "    radius: " << formatNumber(motion.trajectory_radius) << "\n";
  out << "    linear_speed: " << formatNumber(motion.trajectory_linear_speed) << "\n";
  out << "    normal: " << formatVector(motion.trajectory_normal) << "\n\n";
  out << "  tracking:\n";
  out << "    position_gain: " << formatNumber(motion.position_gain) << "\n";
  out << "    velocity_gain: " << formatNumber(motion.velocity_gain) << "\n\n";
  writeMarker(out, "  ", "lidar_marker", motion.lidar_marker);
  out << "\n";

  const SimulationConfig::Drone& drone = config.drone;
  out << "sim_drone:\n";
  out << "  world_frame: " << drone.world_frame << "\n";
  out << "  lidar_frame: " << drone.lidar_frame << "\n";
  out << "  drone_frame: " << drone.drone_frame << "\n";
  out << "  update_rate: " << formatNumber(drone.update_rate) << "\n";
  out << "  gravity: " << formatNumber(drone.gravity) << "\n";
  out << "  drag_coefficient: " << formatNumber(drone.drag_coefficient) << "\n\n";
  out << "  hover_duration: " << formatNumber(drone.hover_duration) << "\n";
  out << "  min_attitude_control_altitude: " << formatNumber(drone.min_attitude_control_altitude)
      << "\n";
  out << "  initial_position: " << formatVector(drone.initial_position) << "\n";
  out << "  initial_rpy_deg: " << formatVector(drone.initial_rpy_deg) << "\n";
  out << "  lidar_mount_rpy_deg: " << formatVector(drone.lidar_mount_rpy_deg) << "\n";
  writeImu(out, drone.imu);
  out << "\n";
  out << "  controller:\n";
  out << "    cruise_speed: " << formatNumber(drone.cruise_speed) << "\n";
  out << "    distance_gain: " << formatNumber(drone.distance_gain) << "\n";
  out << "    velocity_gain: " << formatNumber(drone.velocity_gain) << "\n";
  out << "    attitude_gain: " << formatNumber(drone.attitude_gain) << "\n";
  out << "    max_thrust_to_weight: " << formatNumber(drone.max_thrust_to_weight) << "\n";
  out << "    max_yaw_rate: " << formatNumber(drone.max_yaw_rate) << "\n\n";
  out << "  arrival_distance: " << formatNumber(drone.arrival_distance) << "\n";
  out << "  waypoints:\n";
  for (const WaypointSpec& waypoint : drone.waypoints) {
    out << "    - {hold: " << formatNumber(waypoint.hold)
        << ", position: " << formatVector(waypoint.position)
        << ", yaw_deg: " << formatNumber(waypoint.yaw_deg) << "}\n";
  }
  out << "\n";
  writeMarker(out, "  ", "lidar_marker", drone.lidar_marker);
  writeMarker(out, "  ", "setpoint_marker", drone.setpoint_marker);
  writeFileAtomically(path, out.str());
}

}  // namespace lidar_sim
