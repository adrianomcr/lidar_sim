#include "lidar_sim/ros/conversions.h"

#include <cmath>
#include <cstring>
#include <cstdint>
#include <stdexcept>
#include <vector>

#include <sensor_msgs/PointField.h>

#include "lidar_sim/math_utils.h"
#include "lidar_sim/return_channel.h"

namespace lidar_sim {

namespace {

// The simulated sensor reports a single (first) return per firing.
constexpr std::uint8_t kReturnNumber = 1;

std::size_t datatypeSize(int datatype) {
  switch (datatype) {
    case 1:
    case 2:
      return 1;
    case 3:
    case 4:
      return 2;
    case 5:
    case 6:
    case 7:
      return 4;
    case 8:
      return 8;
    default:
      throw std::runtime_error("Point field datatype must be a PointField code from 1 to 8");
  }
}

std::size_t alignOffset(std::size_t offset, std::size_t size) {
  const std::size_t mask = size - 1;
  return (offset + mask) & ~mask;
}

sensor_msgs::PointField makeField(const std::string& name, std::size_t offset,
                                  std::uint8_t datatype) {
  sensor_msgs::PointField field;
  field.name = name;
  field.offset = static_cast<std::uint32_t>(offset);
  field.datatype = datatype;
  field.count = 1;
  return field;
}

template <typename T>
void writeValue(std::uint8_t* point, std::size_t offset, T value) {
  std::memcpy(point + offset, &value, sizeof(T));
}

void writeChannel(std::uint8_t* point, std::size_t offset, int datatype, double value) {
  switch (datatype) {
    case 1: {
      const auto stored =
          static_cast<std::int8_t>(std::llround(std::min(127.0, std::max(-128.0, value))));
      writeValue(point, offset, stored);
      break;
    }
    case 2: {
      const auto stored =
          static_cast<std::uint8_t>(std::llround(std::min(255.0, std::max(0.0, value))));
      writeValue(point, offset, stored);
      break;
    }
    case 3: {
      const auto stored =
          static_cast<std::int16_t>(std::llround(std::min(32767.0, std::max(-32768.0, value))));
      writeValue(point, offset, stored);
      break;
    }
    case 4: {
      const auto stored =
          static_cast<std::uint16_t>(std::llround(std::min(65535.0, std::max(0.0, value))));
      writeValue(point, offset, stored);
      break;
    }
    case 5: {
      const auto stored = static_cast<std::int32_t>(
          std::llround(std::min(2147483647.0, std::max(-2147483648.0, value))));
      writeValue(point, offset, stored);
      break;
    }
    case 6: {
      const auto stored =
          static_cast<std::uint32_t>(std::llround(std::min(4294967295.0, std::max(0.0, value))));
      writeValue(point, offset, stored);
      break;
    }
    case 7:
      writeValue(point, offset, static_cast<float>(value));
      break;
    case 8:
      writeValue(point, offset, value);
      break;
    default:
      throw std::runtime_error("Point field datatype must be a PointField code from 1 to 8");
  }
}

geometry_msgs::Quaternion toQuaternionMsg(const Eigen::Quaterniond& q) {
  geometry_msgs::Quaternion msg;
  msg.w = q.w();
  msg.x = q.x();
  msg.y = q.y();
  msg.z = q.z();
  return msg;
}

geometry_msgs::Vector3 toVector3Msg(const Eigen::Vector3d& v) {
  geometry_msgs::Vector3 msg;
  msg.x = v.x();
  msg.y = v.y();
  msg.z = v.z();
  return msg;
}

geometry_msgs::Point toPointMsg(const Eigen::Vector3d& v) {
  geometry_msgs::Point msg;
  msg.x = v.x();
  msg.y = v.y();
  msg.z = v.z();
  return msg;
}

}  // namespace

PointTimeFormat pointTimeFormatFromName(const std::string& name) {
  if (name == "sim") {
    return PointTimeFormat::Sim;
  }
  if (name == "velodyne") {
    return PointTimeFormat::Velodyne;
  }
  if (name == "ouster") {
    return PointTimeFormat::Ouster;
  }
  throw std::runtime_error("point_time must be 'sim', 'velodyne', or 'ouster'");
}

void toPointCloud2(const std::vector<LidarReturn>& returns, const std::string& frame_id,
                   const ros::Time& stamp, sensor_msgs::PointCloud2& cloud,
                   PointTimeFormat time_format, const ReturnChannel& signal,
                   const ReturnChannel& reflectivity, bool publish_ring, float constant_intensity) {
  using sensor_msgs::PointField;
  const char* time_name = "time";
  int time_type = PointField::FLOAT64;
  if (time_format == PointTimeFormat::Velodyne) {
    time_type = PointField::FLOAT32;
  } else if (time_format == PointTimeFormat::Ouster) {
    time_name = "t";
    time_type = PointField::UINT32;
  }

  struct Slot {
    std::string name;
    int datatype = 0;
    std::size_t offset = 0;
    enum class Source { X, Y, Z, Signal, Reflectivity, Time, Ring, Azimuth, Distance, ReturnNumber } source;
  };
  std::vector<Slot> slots;
  auto add = [&](const std::string& name, int datatype, Slot::Source source) {
    const std::size_t size = datatypeSize(datatype);
    const std::size_t offset = slots.empty() ? 0 : alignOffset(slots.back().offset + datatypeSize(slots.back().datatype), size);
    slots.push_back(Slot{name, datatype, offset, source});
  };
  add("x", PointField::FLOAT32, Slot::Source::X);
  add("y", PointField::FLOAT32, Slot::Source::Y);
  add("z", PointField::FLOAT32, Slot::Source::Z);
  if (signal.enabled) {
    add(signal.field, signal.datatype, Slot::Source::Signal);
  }
  if (reflectivity.enabled) {
    add(reflectivity.field, reflectivity.datatype, Slot::Source::Reflectivity);
  }
  if (!signal.enabled && !reflectivity.enabled) {
    add("intensity", PointField::FLOAT32, Slot::Source::Signal);
  }
  add(time_name, time_type, Slot::Source::Time);
  if (publish_ring) {
    add("ring", PointField::UINT16, Slot::Source::Ring);
  }
  add("azimuth", PointField::FLOAT32, Slot::Source::Azimuth);
  add("distance", PointField::FLOAT32, Slot::Source::Distance);
  add("return_number", PointField::UINT8, Slot::Source::ReturnNumber);
  const std::size_t point_step = alignOffset(slots.back().offset + datatypeSize(slots.back().datatype), 4);

  cloud.header.frame_id = frame_id;
  cloud.header.stamp = stamp;
  cloud.fields.clear();
  cloud.fields.reserve(slots.size());
  for (const Slot& slot : slots) {
    cloud.fields.push_back(makeField(slot.name, slot.offset, static_cast<std::uint8_t>(slot.datatype)));
  }

  std::size_t num_points = 0;
  for (const LidarReturn& hit : returns) {
    num_points += hit.valid ? 1 : 0;
  }

  cloud.height = 1;
  cloud.width = static_cast<std::uint32_t>(num_points);
  cloud.point_step = static_cast<std::uint32_t>(point_step);
  cloud.row_step = static_cast<std::uint32_t>(num_points * point_step);
  cloud.is_bigendian = false;
  cloud.is_dense = true;
  cloud.data.assign(num_points * point_step, 0);

  std::uint8_t* point = cloud.data.data();
  for (const LidarReturn& hit : returns) {
    if (!hit.valid) {
      continue;
    }
    const double rho = hit.surface_reflectivity;
    for (const Slot& slot : slots) {
      switch (slot.source) {
        case Slot::Source::X:
          writeValue(point, slot.offset, static_cast<float>(hit.point.x()));
          break;
        case Slot::Source::Y:
          writeValue(point, slot.offset, static_cast<float>(hit.point.y()));
          break;
        case Slot::Source::Z:
          writeValue(point, slot.offset, static_cast<float>(hit.point.z()));
          break;
        case Slot::Source::Signal:
          if (signal.enabled) {
            writeChannel(point, slot.offset, slot.datatype,
                         channelValue(signal, rho, hit.distance, true));
          } else {
            writeValue(point, slot.offset, constant_intensity);
          }
          break;
        case Slot::Source::Reflectivity:
          writeChannel(point, slot.offset, slot.datatype,
                       channelValue(reflectivity, rho, hit.distance, false));
          break;
        case Slot::Source::Time:
          if (time_format == PointTimeFormat::Velodyne) {
            writeValue(point, slot.offset, static_cast<float>(hit.time));
          } else if (time_format == PointTimeFormat::Ouster) {
            const double nanos = hit.time * 1.0e9;
            const std::uint32_t ticks =
                nanos <= 0.0 ? 0u
                             : nanos >= 4294967295.0 ? 4294967295u
                                                     : static_cast<std::uint32_t>(std::llround(nanos));
            writeValue(point, slot.offset, ticks);
          } else {
            writeValue(point, slot.offset, hit.time);
          }
          break;
        case Slot::Source::Ring:
          writeValue(point, slot.offset, hit.ring);
          break;
        case Slot::Source::Azimuth:
          writeValue(point, slot.offset, hit.azimuth);
          break;
        case Slot::Source::Distance:
          writeValue(point, slot.offset, hit.distance);
          break;
        case Slot::Source::ReturnNumber:
          writeValue(point, slot.offset, kReturnNumber);
          break;
      }
    }
    point += point_step;
  }
}

sensor_msgs::Imu toImuMsg(const ImuMeasurement& imu, const std::string& frame_id,
                          const ros::Time& stamp) {
  sensor_msgs::Imu msg;
  msg.header.frame_id = frame_id;
  msg.header.stamp = stamp;
  msg.orientation = toQuaternionMsg(imu.orientation);
  msg.angular_velocity = toVector3Msg(imu.angular_velocity);
  msg.linear_acceleration = toVector3Msg(imu.linear_acceleration);
  // Orientation is ground truth. The rate and specific-force diagonals are the noise variances.
  const double gyro_variance = imu.gyro_noise_stddev * imu.gyro_noise_stddev;
  const double accel_variance = imu.accel_noise_stddev * imu.accel_noise_stddev;
  msg.angular_velocity_covariance[0] = gyro_variance;
  msg.angular_velocity_covariance[4] = gyro_variance;
  msg.angular_velocity_covariance[8] = gyro_variance;
  msg.linear_acceleration_covariance[0] = accel_variance;
  msg.linear_acceleration_covariance[4] = accel_variance;
  msg.linear_acceleration_covariance[8] = accel_variance;
  return msg;
}

nav_msgs::Odometry toOdometryMsg(const Eigen::Vector3d& position,
                                 const Eigen::Quaterniond& orientation,
                                 const std::string& frame_id, const std::string& child_frame_id,
                                 const ros::Time& stamp) {
  nav_msgs::Odometry msg;
  msg.header.frame_id = frame_id;
  msg.header.stamp = stamp;
  msg.child_frame_id = child_frame_id;
  msg.pose.pose.position = toPointMsg(position);
  msg.pose.pose.orientation = toQuaternionMsg(orientation);
  return msg;
}

geometry_msgs::TransformStamped toTransformMsg(const Eigen::Vector3d& position,
                                               const Eigen::Quaterniond& orientation,
                                               const std::string& frame_id,
                                               const std::string& child_frame_id,
                                               const ros::Time& stamp) {
  geometry_msgs::TransformStamped msg;
  msg.header.frame_id = frame_id;
  msg.header.stamp = stamp;
  msg.child_frame_id = child_frame_id;
  msg.transform.translation = toVector3Msg(position);
  msg.transform.rotation = toQuaternionMsg(orientation);
  return msg;
}

geometry_msgs::TransformStamped toGroundTruthTransform(const Eigen::Vector3d& position,
                                                       const Eigen::Quaterniond& orientation,
                                                       const SimulationConfig::Lidar& params,
                                                       const ros::Time& stamp) {
  if (params.tf_inverse) {
    const Eigen::Quaterniond rotation = orientation.normalized().inverse();
    return toTransformMsg(-(rotation * position), rotation, params.lidar_frame,
                          params.world_frame, stamp);
  }
  return toTransformMsg(position, orientation, params.world_frame, params.tf_child_frame, stamp);
}

geometry_msgs::Pose toPoseMsg(const Waypoint& waypoint) {
  geometry_msgs::Pose pose;
  pose.position.x = waypoint.position.x();
  pose.position.y = waypoint.position.y();
  pose.position.z = waypoint.position.z();
  pose.orientation = toQuaternionMsg(quaternionFromRpy(0.0, 0.0, waypoint.yaw));
  return pose;
}

Waypoint toWaypoint(const geometry_msgs::Pose& pose) {
  Waypoint waypoint;
  waypoint.position = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
  Eigen::Quaterniond q(pose.orientation.w, pose.orientation.x, pose.orientation.y,
                       pose.orientation.z);
  if (q.norm() > 1e-9) {
    q.normalize();
    waypoint.yaw = std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                              1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
  }
  return waypoint;
}

visualization_msgs::Marker makeMarker(const MarkerStyle& style, const std::string& name, int type,
                                      const std::string& frame_id) {
  visualization_msgs::Marker marker;
  marker.header.frame_id = frame_id;
  marker.ns = name;
  marker.id = 0;
  marker.type = type;
  marker.action = visualization_msgs::Marker::MODIFY;
  marker.scale = toVector3Msg(style.scale);
  marker.color.r = static_cast<float>(style.color[0]);
  marker.color.g = static_cast<float>(style.color[1]);
  marker.color.b = static_cast<float>(style.color[2]);
  marker.color.a = static_cast<float>(style.color[3]);
  marker.pose.orientation.w = 1.0;
  return marker;
}

void setMarkerPose(const Eigen::Vector3d& position, const Eigen::Quaterniond& orientation,
                   visualization_msgs::Marker& marker) {
  marker.pose.position = toPointMsg(position);
  marker.pose.orientation = toQuaternionMsg(orientation);
}

}  // namespace lidar_sim
