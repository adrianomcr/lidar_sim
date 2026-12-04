#ifndef LIDAR_SIM_VIEWER_SIMULATION_SINK_H
#define LIDAR_SIM_VIEWER_SIMULATION_SINK_H

#include <vector>

#include <Eigen/Geometry>

#include "lidar_sim/lidar_scanner.h"
#include "lidar_sim/motion/rigid_body.h"
#include "lidar_sim/motion/waypoint_mission.h"
#include "lidar_sim/sim_config.h"

namespace lidar_sim {

enum class MotionMode { Static, Circle, Drone };

/// State of the rig after one motion step.
struct MotionSample {
  double time = 0.0;  ///< Simulation seconds since the start or the last reset.
  Eigen::Vector3d position = Eigen::Vector3d::Zero();  ///< LiDAR position in the world frame.
  ImuMeasurement imu;  ///< Its orientation is the LiDAR orientation.
  bool has_drone = false;
  Eigen::Vector3d drone_position = Eigen::Vector3d::Zero();
  Eigen::Quaterniond drone_orientation = Eigen::Quaterniond::Identity();
  Waypoint target;  ///< Goal or active waypoint, when `has_drone`.
};

/// Receives the simulation while it plays, on the simulation thread. Nothing is sent while
/// paused. Lets the viewer feed ROS without the session depending on it.
class SimulationSink {
 public:
  virtual ~SimulationSink() = default;

  /// Before the first sample of a run, and again when the sink is attached to a running one.
  virtual void onStart(const SimulationConfig& config, MotionMode mode) = 0;
  virtual void onMotion(const MotionSample& sample) = 0;
  /// One revolution that started at `start_time` from `reference`. Each return is in the sensor
  /// frame at its firing, `time` after the start.
  virtual void onScan(double start_time, const TimedPose& reference,
                      const std::vector<LidarReturn>& returns) = 0;
};

}  // namespace lidar_sim

#endif  // LIDAR_SIM_VIEWER_SIMULATION_SINK_H
