#ifndef LIDAR_SIM_LIDAR_SCANNER_H
#define LIDAR_SIM_LIDAR_SCANNER_H

#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

#include <Eigen/Geometry>

#include "lidar_sim/return_channel.h"
#include "lidar_sim/world.h"

namespace lidar_sim {

/// Geometry and timing of a spinning multi-beam LiDAR.
struct LidarConfig {
  double scan_rate = 10.0;        ///< Revolutions per second [Hz].
  int num_azimuth_steps = 1800;   ///< Firings per revolution.
  int num_rings = 16;             ///< Number of beams stacked in elevation.
  double min_elevation = 0.0;     ///< Elevation of ring 0 [rad].
  double max_elevation = 0.0;     ///< Elevation of the last ring [rad].
  /// Elevation of each ring [rad], non-decreasing, ring 0 first. When not empty it replaces the
  /// evenly spaced rings: num_rings, min_elevation and max_elevation are then ignored.
  std::vector<double> elevations;
  double min_range = 1.0;         ///< Hits closer than this are dropped [m].
  double max_range = 100.0;       ///< Hits farther than this are dropped [m].
  double range_noise_stddev = 0.0;  ///< Gaussian stddev on measured range [m]. 0 disables it.
  /// Spin direction seen from above. False is clockwise, a negative rotation about +z.
  bool counterclockwise = false;
  /// Azimuth of the first firing [rad]. 0 is +x (forward), pi is -x (the back).
  double azimuth_offset = M_PI;
  /// When set, every beam is cast from the pose at time 0 and every point time is 0.
  bool disable_skew = false;
  float intensity = 60.0f;        ///< Constant intensity when the model defines no return channel.
  int num_threads = 1;            ///< Worker threads used to cast the rays.
  /// Raw return, before the range correction. Empty `field` means the model does not publish it.
  ReturnChannel signal;
  /// Return corrected for distance. Empty `field` means the model does not publish it.
  ReturnChannel reflectivity;
  /// Publish field `ring` as uint16 (PointField datatype 4).
  bool publish_ring = true;
};

/// Sensor pose in the world at one instant of a revolution.
/// `time` is seconds after the start of that revolution. `orientation` rotates sensor to world.
struct TimedPose {
  double time = 0.0;
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
};

/// One firing of one beam. Geometric fields are only meaningful when `valid` is true.
struct LidarReturn {
  bool valid = false;
  Eigen::Vector3d point;  ///< Hit point in the sensor frame [m].
  float distance = 0.0f;  ///< Range to the hit [m].
  /// Firing azimuth [rad], in [0, 2*pi), increasing in the spin direction.
  ///
  /// Zero is the sensor +x axis. In this frame x points forward, y to the left and z along the
  /// spin axis, so 0 is the front and pi is the back (-x). The first column is fired at time 0
  /// at `LidarConfig::azimuth_offset`, which defaults to pi, so the sweep starts on the back and
  /// ends as it returns there. A beam aimed straight ahead still has azimuth 0.
  float azimuth = 0.0f;
  float intensity = 0.0f;
  /// Hit surface: 1 is a 100% Lambertian target, above 1 is a retroreflector. A mesh uses 1.
  float surface_reflectivity = 1.0f;
  std::uint16_t ring = 0;  ///< Beam index, 0 is the lowest beam.
  double time = 0.0;       ///< Firing time of this beam, from the start of the revolution [s].
};

/// Sensor pose used to cast one azimuth column. `rotation` takes sensor coordinates to the world.
struct FiringColumn {
  Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
};

/// Simulates full LiDAR revolutions by casting one ray per beam and firing against a World.
///
/// By default the beams sweep clockwise when seen from above, a negative rotation about +z.
/// `LidarConfig::counterclockwise` reverses that. Returns are ordered by azimuth step first and
/// ring second: index = azimuth_step * num_rings + ring.
///
/// `scan` is not const: every call reshuffles the range noise. Use one scanner per thread.
class LidarScanner {
 public:
  /// @throws std::invalid_argument if the configuration is inconsistent.
  explicit LidarScanner(const LidarConfig& config);

  /// Simulates one revolution with the sensor frozen at the given pose.
  /// @param position    Sensor position in the world frame.
  /// @param orientation Rotation from the sensor frame to the world frame.
  /// @param returns     Resized to num_azimuth_steps * num_rings and overwritten.
  void scan(const World& world, const Eigen::Vector3d& position,
            const Eigen::Quaterniond& orientation, std::vector<LidarReturn>& returns);

  /// Simulates one revolution whose pose changes with time.
  ///
  /// `poses` are samples of the sensor pose over this revolution, ordered by non-decreasing
  /// `time` (seconds from the start). Each column is cast from the pose interpolated at its
  /// firing time: position is linear, orientation is a slerp. Times before the first sample and
  /// after the last sample hold that endpoint, so a beam is never cast from a pose the caller
  /// did not record. One sample, or `LidarConfig::disable_skew`, casts the whole revolution
  /// from the pose at time 0.
  ///
  /// Each return is the hit in the sensor frame at that firing, `distance * beam`. The poses
  /// are not baked into the coordinates: reading every point as if it belonged to the pose at
  /// time 0 is the motion skew. A deskew rebuilds the world hit as
  /// `x(time) + R(time) * point` and expresses it in one frame.
  /// @throws std::invalid_argument if `poses` is empty or not ordered by time.
  void scan(const World& world, const std::vector<TimedPose>& poses,
            std::vector<LidarReturn>& returns);

  const LidarConfig& config() const { return config_; }

  /// Unit beam directions in the sensor frame, azimuth step first and ring second.
  const std::vector<Eigen::Vector3d>& beamDirections() const { return beam_directions_; }

  /// Pose of each azimuth column. One sample, or `disable_skew`, repeats the pose at time 0.
  /// @throws std::invalid_argument if `poses` is empty or not ordered by time.
  void firingColumns(const std::vector<TimedPose>& poses, std::vector<FiringColumn>& columns) const;

  /// Fills one return per beam from a geometric range. A range outside
  /// `(min_range, max_range)`, including a miss, is invalid. Range noise is applied here.
  /// `surface_reflectivity`, when set, is the ρ of each hit; a mesh leaves it null and every
  /// hit uses 1.
  void writeReturns(const std::vector<double>& ranges, std::vector<LidarReturn>& returns,
                    const std::vector<double>* surface_reflectivity = nullptr);

 private:
  void permuteRangeNoise();

  /// Casts every beam, column i from `columns[i]`, split across the worker threads.
  void castColumns(const World& world, const std::vector<FiringColumn>& columns,
                   std::vector<LidarReturn>& returns);

  void castRings(const World& world, const std::vector<FiringColumn>& columns, int first_ring,
                 int last_ring, std::vector<double>& ranges,
                 std::vector<double>& reflectivities) const;

  LidarConfig config_;
  /// One Gaussian sample per beam, drawn at construction. Each scan shuffles it.
  std::vector<double> range_noise_;
  std::mt19937 range_noise_rng_;
  std::vector<Eigen::Vector3d> beam_directions_;  ///< Unit beam directions in the sensor frame.
  std::vector<float> azimuths_;                   ///< Azimuth of each azimuth step.
  std::vector<double> firing_times_;              ///< Time of ring 0 at each azimuth step [s].
  double ring_time_step_ = 0.0;                   ///< Extra delay of each successive ring [s].
};

}  // namespace lidar_sim

#endif  // LIDAR_SIM_LIDAR_SCANNER_H
