#ifndef LIDAR_SIM_ROS_CONVERSIONS_H
#define LIDAR_SIM_ROS_CONVERSIONS_H

#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <visualization_msgs/Marker.h>

#include "lidar_sim/lidar_scanner.h"
#include "lidar_sim/motion/rigid_body.h"
#include "lidar_sim/motion/waypoint_mission.h"
#include "lidar_sim/sim_config.h"

namespace lidar_sim {

/// How the per-point timestamp is written into the cloud.
/// `Sim` is this simulator's original field. `Velodyne` and `Ouster` follow those ROS drivers.
enum class PointTimeFormat {
  Sim,       ///< Field `time`, float64, seconds from the start of the revolution.
  Velodyne,  ///< Field `time`, float32, seconds. Matches ros-drivers/velodyne PointcloudXYZIRT.
  Ouster,    ///< Field `t`, uint32, nanoseconds. Matches ouster_ros::Point.
};

/// @throws std::runtime_error if `name` is not `sim`, `velodyne`, or `ouster`.
PointTimeFormat pointTimeFormatFromName(const std::string& name);

/// Packs the valid returns into an unorganized cloud.
///
/// Fields, in order: x, y, z, the signal channel, the reflectivity channel, the timestamp
/// selected by `time_format`, `ring` when `publish_ring` is set, then azimuth, distance and
/// return_number. Offsets follow each field's alignment. With neither channel enabled the cloud
/// publishes `constant_intensity` as float32 `intensity`.
void toPointCloud2(const std::vector<LidarReturn>& returns, const std::string& frame_id,
                   const ros::Time& stamp, sensor_msgs::PointCloud2& cloud,
                   PointTimeFormat time_format, const ReturnChannel& signal,
                   const ReturnChannel& reflectivity, bool publish_ring, float constant_intensity);

sensor_msgs::Imu toImuMsg(const ImuMeasurement& imu, const std::string& frame_id,
                          const ros::Time& stamp);

/// Ground-truth pose of `child_frame_id` in `frame_id`; the twist is left at zero.
nav_msgs::Odometry toOdometryMsg(const Eigen::Vector3d& position,
                                 const Eigen::Quaterniond& orientation,
                                 const std::string& frame_id, const std::string& child_frame_id,
                                 const ros::Time& stamp);

geometry_msgs::TransformStamped toTransformMsg(const Eigen::Vector3d& position,
                                               const Eigen::Quaterniond& orientation,
                                               const std::string& frame_id,
                                               const std::string& child_frame_id,
                                               const ros::Time& stamp);

/// Ground-truth TF of a scan from the sensor pose in the world: `world_frame` ->
/// `tf_child_frame`, or `lidar_frame` -> `world_frame` with the inverse pose when `tf_inverse`.
geometry_msgs::TransformStamped toGroundTruthTransform(const Eigen::Vector3d& position,
                                                       const Eigen::Quaterniond& orientation,
                                                       const SimulationConfig::Lidar& params,
                                                       const ros::Time& stamp);

/// Position and yaw of `waypoint`; its time is dropped.
geometry_msgs::Pose toPoseMsg(const Waypoint& waypoint);

/// Position and yaw of `pose`. An all-zero orientation, as sent by a message that only sets the
/// position, is yaw 0.
Waypoint toWaypoint(const geometry_msgs::Pose& pose);

/// Marker in namespace `name` with the scale and color of `style`.
visualization_msgs::Marker makeMarker(const MarkerStyle& style, const std::string& name, int type,
                                      const std::string& frame_id);

void setMarkerPose(const Eigen::Vector3d& position, const Eigen::Quaterniond& orientation,
                   visualization_msgs::Marker& marker);

}  // namespace lidar_sim

#endif  // LIDAR_SIM_ROS_CONVERSIONS_H
