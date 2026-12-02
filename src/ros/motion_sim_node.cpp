#include "lidar_sim/ros/motion_sim_node.h"

#include <stdexcept>

#include "lidar_sim/ros/params.h"

namespace lidar_sim {

namespace {

SimulationConfig::Motion readParams(const ros::NodeHandle& pnh) {
  SimulationConfig::Motion params = parseMotionParams(getNamespaceParams(pnh), paramPath(pnh));
  if (!(params.update_rate > 0.0)) {
    throw std::runtime_error("'" + paramPath(pnh) + "update_rate' must be positive");
  }
  return params;
}

}  // namespace

MotionSimNode::MotionSimNode(ros::NodeHandle& nh, const ros::NodeHandle& pnh)
    : params_(readParams(pnh)),
      simulator_(params_.simulatorConfig()),
      publisher_(nh, params_.world_frame, params_.lidar_frame, params_.lidar_marker) {}

void MotionSimNode::run() {
  ros::Rate rate(params_.update_rate);
  const ros::Time start = ros::Time::now();
  ros::Time last = start;

  while (ros::ok()) {
    ros::spinOnce();
    const ros::Time now = ros::Time::now();
    simulator_.step((now - start).toSec(), (now - last).toSec());
    last = now;

    publisher_.publish(simulator_.state().position, simulator_.imu(), now);
    rate.sleep();
  }
}

}  // namespace lidar_sim
