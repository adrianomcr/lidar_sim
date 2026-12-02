#include "lidar_sim/ros/drone_sim_node.h"

#include <stdexcept>

#include <nav_msgs/Odometry.h>

#include "lidar_sim/ros/conversions.h"
#include "lidar_sim/ros/params.h"

namespace lidar_sim {

namespace {

SimulationConfig::Drone readParams(const ros::NodeHandle& pnh) {
  SimulationConfig::Drone params = parseDroneParams(getNamespaceParams(pnh), paramPath(pnh));
  if (!(params.update_rate > 0.0)) {
    throw std::runtime_error("'" + paramPath(pnh) + "update_rate' must be positive");
  }
  return params;
}

}  // namespace

DroneSimNode::DroneSimNode(ros::NodeHandle& nh, const ros::NodeHandle& pnh)
    : params_(readParams(pnh)),
      simulator_(params_.simulatorConfig()),
      publisher_(nh, params_.world_frame, params_.lidar_frame, params_.lidar_marker),
      drone_odometry_pub_(nh.advertise<nav_msgs::Odometry>("drone_odom_gt", 10)),
      setpoint_marker_pub_(nh.advertise<visualization_msgs::Marker>("marker_setpoint", 1)),
      setpoint_marker_(makeMarker(params_.setpoint_marker, "setpoint_marker",
                                  visualization_msgs::Marker::SPHERE, params_.world_frame)) {}

void DroneSimNode::run() {
  ros::Rate rate(params_.update_rate);
  const ros::Time start = ros::Time::now();
  ros::Time last = start;

  while (ros::ok()) {
    ros::spinOnce();
    const ros::Time now = ros::Time::now();
    simulator_.step((now - start).toSec(), (now - last).toSec());
    last = now;

    publish(now);
    rate.sleep();
  }
}

void DroneSimNode::publish(const ros::Time& stamp) {
  const RigidBodyState& state = simulator_.state();
  publisher_.publish(state.position, simulator_.imu(), stamp);

  drone_odometry_pub_.publish(toOdometryMsg(state.position, state.orientation,
                                            params_.world_frame, params_.drone_frame, stamp));

  setpoint_marker_.header.stamp = stamp;
  setMarkerPose(simulator_.target().position, Eigen::Quaterniond::Identity(), setpoint_marker_);
  setpoint_marker_pub_.publish(setpoint_marker_);
}

}  // namespace lidar_sim
