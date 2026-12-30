#ifndef LIDAR_SIM_RETURN_CHANNEL_H
#define LIDAR_SIM_RETURN_CHANNEL_H

#include <algorithm>
#include <cmath>
#include <string>

namespace lidar_sim {

/// One extra value published on each return, named and typed for a ROS PointCloud2 field.
///
/// `datatype` is a `sensor_msgs/PointField` code: 1 int8, 2 uint8, 3 int16, 4 uint16, 5 int32,
/// 6 uint32, 7 float32, 8 float64.
///
/// The surface reflectivity ρ is 1 for a 100% Lambertian target and above 1 for a retroreflector.
/// A reflectivity channel publishes `scale * ρ`. A signal channel publishes that times
/// `(reference_range / range)²`, the raw return before the range correction.
struct ReturnChannel {
  bool enabled = false;
  std::string field;
  int datatype = 7;
  double scale = 1.0;
  double reference_range = 1.0;  ///< [m]. Used by the signal channel only.
  double minimum = 0.0;
  double maximum = 1.0;
};

/// `scale * ρ`, then the inverse-square falloff when `falloff` is set, clamped to the channel.
inline double channelValue(const ReturnChannel& channel, double reflectivity, double range_m,
                           bool falloff) {
  double value = reflectivity * channel.scale;
  if (falloff) {
    const double reference = std::max(channel.reference_range, 1e-6);
    const double range = std::max(range_m, 1e-3);
    const double ratio = reference / range;
    value *= ratio * ratio;
  }
  return std::min(channel.maximum, std::max(channel.minimum, value));
}

}  // namespace lidar_sim

#endif  // LIDAR_SIM_RETURN_CHANNEL_H
