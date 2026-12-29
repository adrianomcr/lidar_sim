#ifndef LIDAR_SIM_MOTION_RIGID_BODY_H
#define LIDAR_SIM_MOTION_RIGID_BODY_H

#include <random>

#include <Eigen/Geometry>

namespace lidar_sim {

/// Kinematic state of a rigid body.
struct RigidBodyState {
  Eigen::Vector3d position = Eigen::Vector3d::Zero();          ///< World frame [m].
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();          ///< World frame [m/s].
  Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();  ///< Body to world.
  Eigen::Vector3d angular_velocity = Eigen::Vector3d::Zero();  ///< Body frame [rad/s].

  /// Advances the state by one explicit Euler step, holding the world-frame `acceleration` and
  /// the current body angular velocity constant over `dt`.
  void integrate(const Eigen::Vector3d& acceleration, double dt);
};

/// Reading of an IMU rigidly attached to a body.
struct ImuMeasurement {
  Eigen::Quaterniond orientation;       ///< IMU to world. Ground truth, never noised.
  Eigen::Vector3d angular_velocity;     ///< IMU frame [rad/s].
  Eigen::Vector3d linear_acceleration;  ///< Specific force in the IMU frame [m/s^2].
  double gyro_noise_stddev = 0.0;       ///< Stddev used for `angular_velocity` [rad/s].
  double accel_noise_stddev = 0.0;      ///< Stddev used for `linear_acceleration` [m/s^2].
};

/// Constant bias and optional Gaussian noise added to a measured IMU.
/// The noise is independent on each axis and shares one standard deviation. Zero disables it.
struct ImuError {
  double gyro_noise_stddev = 0.0;   ///< [rad/s]
  double accel_noise_stddev = 0.0;  ///< [m/s^2]
  Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();   ///< IMU frame [rad/s].
  Eigen::Vector3d accel_bias = Eigen::Vector3d::Zero();  ///< IMU frame [m/s^2].
};

/// Ideal IMU mounted on the body with the rotation `mount` (IMU to body), at the body origin.
/// @param specific_force_world Non-gravitational acceleration of the body, in the world frame.
ImuMeasurement measureImu(const RigidBodyState& body, const Eigen::Vector3d& specific_force_world,
                          const Eigen::Quaterniond& mount);

/// Adds `error` to the gyro and the accelerometer. The orientation is left as measured.
/// @throws std::invalid_argument when a standard deviation is negative.
void corruptImu(ImuMeasurement& imu, const ImuError& error, std::mt19937& rng);

}  // namespace lidar_sim

#endif  // LIDAR_SIM_MOTION_RIGID_BODY_H
