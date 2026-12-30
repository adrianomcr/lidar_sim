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
  if (config_.elevations.empty()) {
    if (config_.num_rings < 1) {
      throw std::invalid_argument("num_rings must be at least 1");
    }
    if (config_.max_elevation < config_.min_elevation) {
      throw std::invalid_argument("max_elevation must not be smaller than min_elevation");
    }
    const int num_rings = config_.num_rings;
    const double step =
        num_rings > 1 ? (config_.max_elevation - config_.min_elevation) / (num_rings - 1) : 0.0;
    for (int ring = 0; ring < num_rings; ++ring) {
      config_.elevations.push_back(config_.min_elevation + ring * step);
    }
  } else {
    if (!std::is_sorted(config_.elevations.begin(), config_.elevations.end())) {
      throw std::invalid_argument("elevations must be sorted from the lowest ring up");
    }
    config_.num_rings = static_cast<int>(config_.elevations.size());
    config_.min_elevation = config_.elevations.front();
    config_.max_elevation = config_.elevations.back();
  }
  for (double elevation : config_.elevations) {
    if (!(std::abs(elevation) <= M_PI / 2.0)) {
      throw std::invalid_argument("elevations must be within [-90, 90] deg");
    }
  }
  if (config_.num_azimuth_steps < 1) {
    throw std::invalid_argument("num_azimuth_steps must be at least 1");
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
      const double elevation = config_.elevations[ring];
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

void LidarScanner::permuteRangeNoise() {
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

/// Advances `lower` to the last sample at or before `time`. Queries must not go back in time.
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

void LidarScanner::firingColumns(const std::vector<TimedPose>& poses,
                                 std::vector<FiringColumn>& columns) const {
  if (poses.empty()) {
    throw std::invalid_argument("scan requires at least one pose");
  }
  for (std::size_t i = 1; i < poses.size(); ++i) {
    if (poses[i].time < poses[i - 1].time) {
      throw std::invalid_argument("scan poses must be ordered by time");
    }
  }
  columns.resize(static_cast<std::size_t>(config_.num_azimuth_steps));
  std::size_t lower = 0;
  // disable_skew holds the pose from the start of the revolution for every firing.
  if (poses.size() == 1 || config_.disable_skew) {
    bracketPose(poses, 0.0, lower);
    const TimedPose start = poseAt(poses, 0.0, lower);
    FiringColumn frame;
    frame.origin = start.position;
    frame.rotation = start.orientation.toRotationMatrix();
    std::fill(columns.begin(), columns.end(), frame);
    return;
  }

  // One pose per column. Rings inside a column share it: they are microseconds apart.
  // The point stored for a hit stays in this firing frame (range times the beam). Putting the
  // whole cloud in the time-0 frame without using these poses is what skews it.
  for (int i = 0; i < config_.num_azimuth_steps; ++i) {
    bracketPose(poses, firing_times_[i], lower);
    const TimedPose firing = poseAt(poses, firing_times_[i], lower);
    FiringColumn& column = columns[static_cast<std::size_t>(i)];
    column.origin = firing.position;
    column.rotation = firing.orientation.toRotationMatrix();
  }
}

void LidarScanner::scan(const World& world, const std::vector<TimedPose>& poses,
                        std::vector<LidarReturn>& returns) {
  std::vector<FiringColumn> columns;
  firingColumns(poses, columns);
  castColumns(world, columns, returns);
}

void LidarScanner::scan(const World& world, const Eigen::Vector3d& position,
                        const Eigen::Quaterniond& orientation,
                        std::vector<LidarReturn>& returns) {
  TimedPose pose;
  pose.position = position;
  pose.orientation = orientation;
  scan(world, std::vector<TimedPose>{pose}, returns);
}

void LidarScanner::writeReturns(const std::vector<double>& ranges, std::vector<LidarReturn>& returns,
                                const std::vector<double>* surface_reflectivity) {
  if (ranges.size() != beam_directions_.size()) {
    throw std::invalid_argument("range count does not match the LiDAR beams");
  }
  permuteRangeNoise();
  returns.resize(beam_directions_.size());
  const int num_rings = config_.num_rings;
  for (int i = 0; i < config_.num_azimuth_steps; ++i) {
    for (int ring = 0; ring < num_rings; ++ring) {
      const std::size_t index = static_cast<std::size_t>(i) * num_rings + ring;
      LidarReturn& hit = returns[index];
      double range = ranges[index];
      hit.valid = range > config_.min_range && range < config_.max_range;
      if (!hit.valid) {
        continue;
      }
      if (!range_noise_.empty()) {
        range += range_noise_[index];
        if (!(range > config_.min_range && range < config_.max_range)) {
          hit.valid = false;
          continue;
        }
      }
      // Instantaneous sensor frame. Ego-motion is not removed here.
      hit.point = range * beam_directions_[index];
      hit.distance = static_cast<float>(range);
      hit.azimuth = azimuths_[i];
      hit.intensity = config_.intensity;
      if (surface_reflectivity != nullptr && index < surface_reflectivity->size()) {
        hit.surface_reflectivity = static_cast<float>((*surface_reflectivity)[index]);
      } else {
        hit.surface_reflectivity = 1.0f;
      }
      hit.ring = static_cast<std::uint16_t>(ring);
      // disable_skew measures the whole cloud from the pose at the start of the revolution.
      hit.time = config_.disable_skew ? 0.0 : firing_times_[i] + ring * ring_time_step_;
    }
  }
}

void LidarScanner::castColumns(const World& world, const std::vector<FiringColumn>& columns,
                               std::vector<LidarReturn>& returns) {
  std::vector<double> ranges(beam_directions_.size(), kNoHit);
  std::vector<double> reflectivities(beam_directions_.size(), 1.0);

  // Each thread writes a disjoint set of rings, so the output needs no synchronization.
  const int num_threads = config_.num_threads;
  const int num_rings = config_.num_rings;
  std::vector<std::thread> workers;
  workers.reserve(static_cast<std::size_t>(num_threads - 1));
  for (int t = 1; t < num_threads; ++t) {
    const int first = t * num_rings / num_threads;
    const int last = (t + 1) * num_rings / num_threads;
    workers.emplace_back(&LidarScanner::castRings, this, std::cref(world), std::cref(columns), first,
                         last, std::ref(ranges), std::ref(reflectivities));
  }
  castRings(world, columns, 0, num_rings / num_threads, ranges, reflectivities);
  for (std::thread& worker : workers) {
    worker.join();
  }
  writeReturns(ranges, returns, &reflectivities);
}

void LidarScanner::castRings(const World& world, const std::vector<FiringColumn>& columns,
                             int first_ring, int last_ring, std::vector<double>& ranges,
                             std::vector<double>& reflectivities) const {
  const int num_rings = config_.num_rings;
  for (int i = 0; i < config_.num_azimuth_steps; ++i) {
    const FiringColumn& column = columns[static_cast<std::size_t>(i)];
    for (int ring = first_ring; ring < last_ring; ++ring) {
      const std::size_t index = static_cast<std::size_t>(i) * num_rings + ring;
      // The ray leaves the sensor where it actually is at this column.
      const World::RayHit hit =
          world.closestHit(column.origin, column.rotation * beam_directions_[index]);
      ranges[index] = hit.distance;
      reflectivities[index] = hit.reflectivity;
    }
  }
}

}  // namespace lidar_sim
