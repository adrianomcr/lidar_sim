#include "lidar_sim/lidar_scanner.h"

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>
#include <thread>

namespace lidar_sim {

LidarScanner::LidarScanner(const LidarConfig& config)
    : config_(config), range_noise_rng_(std::random_device{}()) {
  if (config_.scan_rate <= 0.0) {
    throw std::invalid_argument("scan_rate must be positive");
  }
  if (config_.num_azimuth_steps < 1 || config_.num_rings < 1) {
    throw std::invalid_argument("num_azimuth_steps and num_rings must be at least 1");
  }
  if (config_.max_elevation < config_.min_elevation) {
    throw std::invalid_argument("max_elevation must not be smaller than min_elevation");
  }
  if (config_.min_range < 0.0 || config_.max_range <= config_.min_range) {
    throw std::invalid_argument("ranges must satisfy 0 <= min_range < max_range");
  }
  if (config_.range_noise_stddev < 0.0) {
    throw std::invalid_argument("range_noise_stddev must not be negative");
  }
  config_.num_threads = std::max(1, std::min(config_.num_threads, config_.num_rings));

  const int num_azimuth = config_.num_azimuth_steps;
  const int num_rings = config_.num_rings;
  const double scan_period = 1.0 / config_.scan_rate;
  const double elevation_step =
      num_rings > 1 ? (config_.max_elevation - config_.min_elevation) / (num_rings - 1) : 0.0;

  azimuths_.resize(num_azimuth);
  firing_times_.resize(num_azimuth);
  // Column spacing dt = T / N_a. Rings inside a column are spaced by dt / N_r, so ring 0 of
  // the next column follows the last ring of this one by one ring step.
  const double column_dt = scan_period / num_azimuth;
  ring_time_step_ = column_dt / num_rings;
  beam_directions_.resize(static_cast<std::size_t>(num_azimuth) * num_rings);
  // Clockwise is Rz(-azimuth): +x turns toward -y. Counterclockwise is Rz(+azimuth).
  const double yaw_sign = config_.counterclockwise ? 1.0 : -1.0;
  // Column 0 fires at azimuth_offset. The default, pi, aims it along -x (the back).
  const auto wrapTwoPi = [](double angle) {
    const double turn = 2.0 * M_PI;
    double wrapped = std::fmod(angle, turn);
    if (wrapped < 0.0) {
      wrapped += turn;
    }
    return wrapped;
  };
  for (int i = 0; i < num_azimuth; ++i) {
    const double azimuth = wrapTwoPi(config_.azimuth_offset + 2.0 * M_PI * i / num_azimuth);
    azimuths_[i] = static_cast<float>(azimuth);
    firing_times_[i] = column_dt * i;
    for (int ring = 0; ring < num_rings; ++ring) {
      const double elevation = config_.min_elevation + ring * elevation_step;
      const double horizontal = std::cos(elevation);
      beam_directions_[i * num_rings + ring] =
          Eigen::Vector3d(horizontal * std::cos(azimuth), yaw_sign * horizontal * std::sin(azimuth),
                          std::sin(elevation));
    }
  }

  // Drawn once. Scans only reshuffle these values onto the beams.
  if (config_.range_noise_stddev > 0.0) {
    std::normal_distribution<double> normal(0.0, config_.range_noise_stddev);
    range_noise_.resize(beam_directions_.size());
    double sum = 0.0;
    for (double& sample : range_noise_) {
      sample = normal(range_noise_rng_);
      sum += sample;
    }
    // A finite draw has a nonzero mean. Removing it makes the values average to zero,
    // so a scan does not shift the whole cloud in range.
    const double mean = sum / static_cast<double>(range_noise_.size());
    for (double& sample : range_noise_) {
      sample -= mean;
    }
  }
}

void LidarScanner::permuteRangeNoise() const {
  if (range_noise_.size() > 1) {
    std::shuffle(range_noise_.begin(), range_noise_.end(), range_noise_rng_);
  }
}

namespace {

Eigen::Quaterniond unitQuaternion(const Eigen::Quaterniond& orientation) {
  if (orientation.norm() < 1e-8) {
    return Eigen::Quaterniond::Identity();
  }
  return orientation.normalized();
}

/// Last sample at or before `time`, and the next one when the query falls between two samples.
void bracketPose(const std::vector<TimedPose>& poses, double time, std::size_t& lower) {
  while (lower + 1 < poses.size() && poses[lower + 1].time <= time) {
    ++lower;
  }
}

TimedPose poseAt(const std::vector<TimedPose>& poses, double time, std::size_t lower) {
  const TimedPose& start = poses[lower];
  TimedPose pose;
  pose.time = time;
  if (lower + 1 >= poses.size() || time <= start.time) {
    pose.position = start.position;
    pose.orientation = unitQuaternion(start.orientation);
    return pose;
  }

  const TimedPose& end = poses[lower + 1];
  const double span = end.time - start.time;
  const double u = span > 1e-15 ? std::clamp((time - start.time) / span, 0.0, 1.0) : 0.0;
  pose.position = start.position + u * (end.position - start.position);
  pose.orientation = unitQuaternion(start.orientation).slerp(u, unitQuaternion(end.orientation));
  return pose;
}

}  // namespace

void LidarScanner::scan(const World& world, const std::vector<TimedPose>& poses,
                        std::vector<LidarReturn>& returns) const {
  if (poses.empty()) {
    throw std::invalid_argument("scan requires at least one pose");
  }
  for (std::size_t i = 1; i < poses.size(); ++i) {
    if (poses[i].time < poses[i - 1].time) {
      throw std::invalid_argument("scan poses must be ordered by time");
    }
  }
  // disable_skew holds the pose from the start of the revolution for every firing.
  if (poses.size() == 1 || config_.disable_skew) {
    const TimedPose frozen = config_.disable_skew ? poseAt(poses, 0.0, 0) : poses.front();
    scan(world, frozen.position, frozen.orientation, returns);
    return;
  }
  permuteRangeNoise();

  // One pose per column. Rings inside a column share it: they are microseconds apart.
  // The point stored for a hit stays in this firing frame (range times the beam). Putting the
  // whole cloud in the time-0 frame without using these poses is what skews it.
  std::vector<ColumnFrame> columns(static_cast<std::size_t>(config_.num_azimuth_steps));
  std::size_t lower = 0;
  for (int i = 0; i < config_.num_azimuth_steps; ++i) {
    bracketPose(poses, firing_times_[i], lower);
    const TimedPose firing = poseAt(poses, firing_times_[i], lower);
    ColumnFrame& column = columns[static_cast<std::size_t>(i)];
    column.world_origin = firing.position;
    column.world_rotation = firing.orientation.toRotationMatrix();
  }

  returns.resize(beam_directions_.size());
  const int num_threads = config_.num_threads;
  std::vector<std::thread> workers;
  workers.reserve(num_threads - 1);
  for (int t = 1; t < num_threads; ++t) {
    const int first = t * config_.num_rings / num_threads;
    const int last = (t + 1) * config_.num_rings / num_threads;
    workers.emplace_back(&LidarScanner::scanMovingRings, this, std::cref(world),
                         std::cref(columns), first, last, std::ref(returns));
  }
  scanMovingRings(world, columns, 0, config_.num_rings / num_threads, returns);
  for (std::thread& worker : workers) {
    worker.join();
  }
}

void LidarScanner::scan(const World& world, const Eigen::Vector3d& position,
                        const Eigen::Quaterniond& orientation,
                        std::vector<LidarReturn>& returns) const {
  permuteRangeNoise();
  returns.resize(beam_directions_.size());
  const Eigen::Matrix3d rotation = orientation.normalized().toRotationMatrix();

  // Each thread writes a disjoint set of rings, so the output needs no synchronization.
  const int num_threads = config_.num_threads;
  std::vector<std::thread> workers;
  workers.reserve(num_threads - 1);
  for (int t = 1; t < num_threads; ++t) {
    const int first = t * config_.num_rings / num_threads;
    const int last = (t + 1) * config_.num_rings / num_threads;
    workers.emplace_back(&LidarScanner::scanRings, this, std::cref(world), std::cref(position),
                         std::cref(rotation), first, last, std::ref(returns));
  }
  scanRings(world, position, rotation, 0, config_.num_rings / num_threads, returns);
  for (std::thread& worker : workers) {
    worker.join();
  }
}

void LidarScanner::scanRings(const World& world, const Eigen::Vector3d& position,
                             const Eigen::Matrix3d& rotation, int first_ring, int last_ring,
                             std::vector<LidarReturn>& returns) const {
  const int num_rings = config_.num_rings;
  for (int i = 0; i < config_.num_azimuth_steps; ++i) {
    for (int ring = first_ring; ring < last_ring; ++ring) {
      const std::size_t index = static_cast<std::size_t>(i) * num_rings + ring;
      const Eigen::Vector3d& beam = beam_directions_[index];
      const double distance = world.castRay(position, rotation * beam);

      LidarReturn& hit = returns[index];
      hit.valid = distance > config_.min_range && distance < config_.max_range;
      if (!hit.valid) {
        continue;
      }
      double range = distance;
      if (!range_noise_.empty()) {
        range += range_noise_[index];
        if (!(range > config_.min_range && range < config_.max_range)) {
          hit.valid = false;
          continue;
        }
      }
      hit.point = range * beam;
      hit.distance = static_cast<float>(range);
      hit.azimuth = azimuths_[i];
      hit.intensity = config_.intensity;
      hit.ring = static_cast<std::uint16_t>(ring);
      // The whole cloud was measured from the pose at the start of the revolution.
      hit.time = config_.disable_skew ? 0.0 : firing_times_[i] + ring * ring_time_step_;
    }
  }
}

void LidarScanner::scanMovingRings(const World& world, const std::vector<ColumnFrame>& columns,
                                   int first_ring, int last_ring,
                                   std::vector<LidarReturn>& returns) const {
  const int num_rings = config_.num_rings;
  for (int i = 0; i < config_.num_azimuth_steps; ++i) {
    const ColumnFrame& column = columns[static_cast<std::size_t>(i)];
    for (int ring = first_ring; ring < last_ring; ++ring) {
      const std::size_t index = static_cast<std::size_t>(i) * num_rings + ring;
      const Eigen::Vector3d& beam = beam_directions_[index];
      // The ray leaves the sensor where it actually is at this column.
      const double distance = world.castRay(column.world_origin, column.world_rotation * beam);

      LidarReturn& hit = returns[index];
      hit.valid = distance > config_.min_range && distance < config_.max_range;
      if (!hit.valid) {
        continue;
      }
      double range = distance;
      if (!range_noise_.empty()) {
        range += range_noise_[index];
        if (!(range > config_.min_range && range < config_.max_range)) {
          hit.valid = false;
          continue;
        }
      }
      // Instantaneous sensor frame. Ego-motion is not removed here.
      hit.point = range * beam;
      hit.distance = static_cast<float>(range);
      hit.azimuth = azimuths_[i];
      hit.intensity = config_.intensity;
      hit.ring = static_cast<std::uint16_t>(ring);
      hit.time = firing_times_[i] + ring * ring_time_step_;
    }
  }
}

}  // namespace lidar_sim
