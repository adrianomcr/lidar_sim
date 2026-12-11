#include "lidar_sim/motion/rigid_body.h"

#include <stdexcept>

namespace lidar_sim {

void RigidBodyState::integrate(const Eigen::Vector3d& acceleration, double dt) {
  position += velocity * dt;
  velocity += acceleration * dt;

  // q_dot = 0.5 * q * (0, w), with w in the body frame.
  const Eigen::Quaterniond omega(0.0, angular_velocity.x(), angular_velocity.y(),
                                 angular_velocity.z());
  const Eigen::Quaterniond q_dot = orientation * omega;
  orientation.coeffs() += 0.5 * dt * q_dot.coeffs();
  orientation.normalize();
}

ImuMeasurement measureImu(const RigidBodyState& body, const Eigen::Vector3d& specific_force_world,
                          const Eigen::Quaterniond& mount) {
  ImuMeasurement imu;
  imu.orientation = body.orientation * mount;
  imu.angular_velocity = mount.conjugate() * body.angular_velocity;
  imu.linear_acceleration = imu.orientation.conjugate() * specific_force_world;
  return imu;
}

void corruptImu(ImuMeasurement& imu, const ImuError& error, std::mt19937& rng) {
  if (error.gyro_noise_stddev < 0.0 || error.accel_noise_stddev < 0.0) {
    throw std::invalid_argument("IMU noise standard deviation must not be negative");
  }
  imu.angular_velocity += error.gyro_bias;
  imu.linear_acceleration += error.accel_bias;
  if (error.gyro_noise_stddev > 0.0) {
    std::normal_distribution<double> normal(0.0, error.gyro_noise_stddev);
    imu.angular_velocity.x() += normal(rng);
    imu.angular_velocity.y() += normal(rng);
    imu.angular_velocity.z() += normal(rng);
  }
  if (error.accel_noise_stddev > 0.0) {
    std::normal_distribution<double> normal(0.0, error.accel_noise_stddev);
    imu.linear_acceleration.x() += normal(rng);
    imu.linear_acceleration.y() += normal(rng);
    imu.linear_acceleration.z() += normal(rng);
  }
  imu.gyro_noise_stddev = error.gyro_noise_stddev;
  imu.accel_noise_stddev = error.accel_noise_stddev;
}

}  // namespace lidar_sim
