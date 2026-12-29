#ifndef LIDAR_SIM_MOTION_DRONE_SIMULATOR_H
#define LIDAR_SIM_MOTION_DRONE_SIMULATOR_H

#include <random>
#include <vector>

#include <Eigen/Geometry>

#include "lidar_sim/motion/quadrotor_controller.h"
#include "lidar_sim/motion/rigid_body.h"
#include "lidar_sim/motion/waypoint_mission.h"

namespace lidar_sim {

/// Quadrotor carrying a LiDAR, flying a waypoint mission.
///
/// Take-off: the drone hovers in place for `hover_duration`, then climbs straight up with the
/// attitude frozen until `min_attitude_control_altitude`, then follows the mission. The climb is
/// skipped when the target is lower than that altitude. After take-off the drone flies at any
/// height. A goal set with setGoal() replaces the mission until clearGoal() and ends take-off.
/// Dynamics: thrust along body z, gravity and linear drag; body rates are tracked perfectly.
class DroneSimulator {
 public:
  struct Config {
    double gravity = 9.81;                      ///< [m/s^2]
    double drag_coefficient = 0.0;              ///< Linear drag per unit mass [1/s].
    double hover_duration = 0.0;                ///< [s]
    double min_attitude_control_altitude = 0.0;  ///< [m]
    Eigen::Vector3d initial_position = Eigen::Vector3d::Zero();
    Eigen::Quaterniond initial_orientation = Eigen::Quaterniond::Identity();
    Eigen::Quaterniond lidar_mount = Eigen::Quaterniond::Identity();  ///< LiDAR to body.
    ImuError imu;  ///< Bias and Gaussian noise on the gyro and the accelerometer.
    QuadrotorController::Config controller;
    std::vector<Waypoint> waypoints;
  };

  explicit DroneSimulator(const Config& config);

  /// Advances the simulation by `dt`, with `t` the time elapsed since the start.
  void step(double t, double dt);

  /// Flies to `goal` from the next step on. Its `time` is ignored.
  void setGoal(const Waypoint& goal);
  /// Returns to the mission waypoint active at the current time.
  void clearGoal();
  bool hasGoal() const { return has_goal_; }

  const RigidBodyState& state() const { return state_; }
  const ImuMeasurement& imu() const { return imu_; }
  /// The goal when one is set, the active mission waypoint otherwise.
  const Waypoint& target() const { return target_; }

 private:
  void measure(const Eigen::Vector3d& specific_force_world);

  Config config_;
  std::mt19937 imu_rng_;
  WaypointMission mission_;
  QuadrotorController controller_;
  RigidBodyState state_;
  ImuMeasurement imu_;
  Waypoint target_;
  Waypoint goal_;
  bool has_goal_ = false;
  bool taken_off_ = false;  ///< Hover and climb are over, for the rest of the flight.
  double time_ = 0.0;       ///< `t` of the last step.
};

}  // namespace lidar_sim

#endif  // LIDAR_SIM_MOTION_DRONE_SIMULATOR_H
