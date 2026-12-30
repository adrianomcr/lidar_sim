#ifndef LIDAR_SIM_ROS_LIDAR_SIM_NODE_H
#define LIDAR_SIM_ROS_LIDAR_SIM_NODE_H

#include <deque>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf2_ros/transform_broadcaster.h>

#include "lidar_sim/gpu_mesh_scanner.h"
#include "lidar_sim/lidar_scanner.h"
#include "lidar_sim/ros/conversions.h"
#include "lidar_sim/sim_config.h"
#include "lidar_sim/triangle_mesh.h"
#include "lidar_sim/world.h"

namespace lidar_sim {

/// ROS front end of the LiDAR simulator.
///
/// Follows the sensor pose received on `lidar_odom_gt`, simulates one revolution per scan
/// period against the world file, and publishes the cloud on `velodyne_points` together with
/// the ground-truth transform `world_frame` -> `tf_child_frame` (or `lidar_frame` ->
/// `world_frame` with the inverse pose when `tf_inverse` is set). The cloud stays in
/// `lidar_frame`. Each point is in the sensor frame at its firing, and the transform is the
/// pose at the start of that revolution.
/// Parameters are the `sim_lidar` section of config/params.yaml plus `lidar_file` (a LiDAR model
/// in config/lidars/) and `world_file`, read from the private namespace. A `.ply` or `.obj` world
/// file is a triangle mesh ray-cast on the GPU; any other file is a YAML world ray-cast on the CPU.
class LidarSimNode {
 public:
  /// @throws std::runtime_error on missing parameters or an invalid model or world file.
  LidarSimNode(ros::NodeHandle& nh, const ros::NodeHandle& pnh);

  /// Blocks until ROS shuts down.
  void run();

 private:
  struct StampedPose {
    ros::Time stamp;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
  };

  void odometryCallback(const nav_msgs::Odometry::ConstPtr& msg);
  /// Poses whose stamps fall in [start, start + period], plus the sample at or just before start.
  /// Times in the result are seconds after `start`.
  std::vector<TimedPose> posesForScan(const ros::Time& start, double period) const;
  void trimPoseHistory(const ros::Time& start);

  SimulationConfig::Lidar params_;
  std::string lidar_file_;
  LidarModel model_;
  std::string world_file_;
  World world_;
  std::shared_ptr<const TriangleMesh> mesh_;
  std::unique_ptr<GpuMeshScanner> gpu_;
  LidarScanner scanner_;
  PointTimeFormat point_time_ = PointTimeFormat::Sim;

  Eigen::Vector3d position_;
  Eigen::Quaterniond orientation_;
  /// Odometry received so far, ordered by stamp. The callback runs only from `run`.
  std::deque<StampedPose> pose_history_;

  ros::Subscriber odometry_sub_;
  ros::Publisher cloud_pub_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;

  std::vector<LidarReturn> returns_;
  sensor_msgs::PointCloud2 cloud_;
};

}  // namespace lidar_sim

#endif  // LIDAR_SIM_ROS_LIDAR_SIM_NODE_H
