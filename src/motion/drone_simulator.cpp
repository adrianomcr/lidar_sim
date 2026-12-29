#include "lidar_sim/motion/drone_simulator.h"

#include <cmath>
#include <stdexcept>

namespace lidar_sim {

DroneSimulator::DroneSimulator(const Config& config)
    : config_(config),
      imu_rng_(std::random_device{}()),
      mission_(config.waypoints),
      controller_(config.controller) {
  if (!(config_.arrival_distance > 0.0) || !std::isfinite(config_.arrival_distance)) {
    throw std::invalid_argument("arrival_distance must be positive");
  }
  state_.position = config_.initial_position;
  state_.orientation = config_.initial_orientation.normalized();
  target_ = mission_.at(0);
  measure(state_.orientation * Eigen::Vector3d(0.0, 0.0, config_.gravity));
}

void DroneSimulator::step(double t, double dt) {
  time_ = t;
  target_ = has_goal_ ? goal_ : mission_.at(index_);

  // The climb is take-off only. Frozen later, the attitude would let a tilted drone drift away,
  // and a target lower than the climb altitude could never be reached sideways.
  const double climb_altitude = config_.min_attitude_control_altitude;
  if (has_goal_ ||
      (t >= config_.hover_duration &&
       (state_.position.z() >= climb_altitude || target_.position.z() < climb_altitude))) {
    taken_off_ = true;
  }
  // The hold starts only once the drone is free to fly. During the hover it is sitting at the
  // initial pose, which must not spend the wait at the first waypoint.
  if (!has_goal_ && taken_off_) {
    followMission(t);
    target_ = mission_.at(index_);
  }

  QuadrotorCommand command = controller_.compute(state_, target_);
  if (!taken_off_) {
    if (t < config_.hover_duration) {
      command.thrust = config_.gravity;
    }
    command.body_rates.setZero();
  }

  const Eigen::Vector3d thrust_acceleration =
      state_.orientation * Eigen::Vector3d(0.0, 0.0, command.thrust);
  const Eigen::Vector3d drag_acceleration = -config_.drag_coefficient * state_.velocity;
  const Eigen::Vector3d acceleration =
      thrust_acceleration + Eigen::Vector3d(0.0, 0.0, -config_.gravity) + drag_acceleration;
  // An accelerometer feels thrust and drag, not gravity.
  const Eigen::Vector3d specific_force = thrust_acceleration + drag_acceleration;

  state_.angular_velocity = command.body_rates;
  state_.integrate(acceleration, dt);
  measure(specific_force);
}

void DroneSimulator::measure(const Eigen::Vector3d& specific_force_world) {
  imu_ = measureImu(state_, specific_force_world, config_.lidar_mount);
  corruptImu(imu_, config_.imu, imu_rng_);
}

void DroneSimulator::followMission(double t) {
  if (index_ + 1 >= mission_.size()) {
    return;
  }
  const Waypoint& current = mission_.at(index_);
  const double distance = (state_.position - current.position).norm();
  if (!holding_ && distance <= config_.arrival_distance) {
    holding_ = true;
    hold_started_ = t;
  }
  if (holding_ && t - hold_started_ >= current.hold) {
    ++index_;
    holding_ = false;
  }
}

void DroneSimulator::setGoal(const Waypoint& goal) {
  goal_ = goal;
  has_goal_ = true;
  holding_ = false;
  target_ = goal_;
}

void DroneSimulator::clearGoal() {
  has_goal_ = false;
  holding_ = false;
  target_ = mission_.at(index_);
}

void DroneSimulator::setMission(std::vector<Waypoint> waypoints) {
  mission_ = WaypointMission(std::move(waypoints));
  if (index_ >= mission_.size()) {
    index_ = mission_.size() - 1;
  }
  holding_ = false;
  if (!has_goal_) {
    target_ = mission_.at(index_);
  }
}

}  // namespace lidar_sim
