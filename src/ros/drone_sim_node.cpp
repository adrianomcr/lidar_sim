#include "lidar_sim/ros/drone_sim_node.h"

#include <cmath>
#include <cstdint>
#include <stdexcept>

#include <nav_msgs/Odometry.h>

#include "lidar_sim/math_utils.h"
#include "lidar_sim/ros/conversions.h"
#include "lidar_sim/ros/params.h"

namespace lidar_sim {

namespace {

constexpr char kGoalMarkerName[] = "drone_goal";

SimulationConfig::Drone readParams(const ros::NodeHandle& pnh) {
  SimulationConfig::Drone params = parseDroneParams(getNamespaceParams(pnh), paramPath(pnh));
  if (!(params.update_rate > 0.0)) {
    throw std::runtime_error("'" + paramPath(pnh) + "update_rate' must be positive");
  }
  return params;
}

geometry_msgs::Pose toPoseMsg(const Waypoint& waypoint) {
  const Eigen::Quaterniond q = quaternionFromRpy(0.0, 0.0, waypoint.yaw);
  geometry_msgs::Pose pose;
  pose.position.x = waypoint.position.x();
  pose.position.y = waypoint.position.y();
  pose.position.z = waypoint.position.z();
  pose.orientation.w = q.w();
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  return pose;
}

/// An all-zero orientation, as sent by a message that only sets the position, is yaw 0.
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

visualization_msgs::InteractiveMarkerControl axisControl(const std::string& name, double x,
                                                         double y, double z, std::uint8_t mode) {
  // The control acts along the x axis of its orientation: (1, 1, 0, 0) is x, (1, 0, 1, 0) is z
  // and (1, 0, 0, 1) is y.
  const Eigen::Quaterniond q = Eigen::Quaterniond(1.0, x, y, z).normalized();
  visualization_msgs::InteractiveMarkerControl control;
  control.name = name;
  control.orientation.w = q.w();
  control.orientation.x = q.x();
  control.orientation.y = q.y();
  control.orientation.z = q.z();
  control.interaction_mode = mode;
  control.orientation_mode = visualization_msgs::InteractiveMarkerControl::FIXED;
  return control;
}

visualization_msgs::InteractiveMarker makeGoalMarker(const std::string& frame,
                                                     const Waypoint& target) {
  using visualization_msgs::InteractiveMarkerControl;
  visualization_msgs::InteractiveMarker marker;
  marker.header.frame_id = frame;
  marker.name = kGoalMarkerName;
  marker.description = "Drone goal";
  marker.scale = 1.5;
  marker.pose = toPoseMsg(target);

  visualization_msgs::Marker sphere;
  sphere.type = visualization_msgs::Marker::SPHERE;
  sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.4;
  sphere.color.r = 0.3f;
  sphere.color.g = 0.9f;
  sphere.color.b = 0.95f;
  sphere.color.a = 0.9f;
  sphere.pose.orientation.w = 1.0;
  visualization_msgs::Marker heading = sphere;
  heading.type = visualization_msgs::Marker::ARROW;
  heading.scale.x = 1.0;
  heading.scale.y = heading.scale.z = 0.1;

  InteractiveMarkerControl body;
  body.always_visible = true;
  body.markers = {sphere, heading};
  marker.controls.push_back(body);
  marker.controls.push_back(axisControl("move_x", 1, 0, 0, InteractiveMarkerControl::MOVE_AXIS));
  marker.controls.push_back(axisControl("move_y", 0, 0, 1, InteractiveMarkerControl::MOVE_AXIS));
  marker.controls.push_back(axisControl("move_z", 0, 1, 0, InteractiveMarkerControl::MOVE_AXIS));
  marker.controls.push_back(axisControl("yaw", 0, 1, 0, InteractiveMarkerControl::ROTATE_AXIS));
  return marker;
}

}  // namespace

DroneSimNode::DroneSimNode(ros::NodeHandle& nh, const ros::NodeHandle& pnh)
    : params_(readParams(pnh)),
      simulator_(params_.simulatorConfig()),
      publisher_(nh, params_.world_frame, params_.lidar_frame, params_.lidar_marker),
      drone_odometry_pub_(nh.advertise<nav_msgs::Odometry>("drone_odom_gt", 10)),
      setpoint_marker_pub_(nh.advertise<visualization_msgs::Marker>("marker_setpoint", 1)),
      goal_sub_(nh.subscribe("drone_goal", 1, &DroneSimNode::goalCallback, this)),
      setpoint_marker_(makeMarker(params_.setpoint_marker, "setpoint_marker",
                                  visualization_msgs::Marker::SPHERE, params_.world_frame)),
      goal_server_("drone_goal_marker"),
      marker_target_(simulator_.target()) {
  goal_server_.insert(makeGoalMarker(params_.world_frame, marker_target_),
                      [this](const visualization_msgs::InteractiveMarkerFeedbackConstPtr& feedback) {
                        markerCallback(feedback);
                      });
  goal_server_.applyChanges();
}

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
    updateGoalMarker();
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

void DroneSimNode::goalCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
  if (!msg->header.frame_id.empty() && msg->header.frame_id != params_.world_frame) {
    ROS_WARN_THROTTLE(5.0, "Ignoring drone_goal in frame '%s': it must be '%s'",
                      msg->header.frame_id.c_str(), params_.world_frame.c_str());
    return;
  }
  setGoal(msg->pose);
  const Waypoint& goal = simulator_.target();
  ROS_INFO_THROTTLE(1.0, "Drone goal (%.2f, %.2f, %.2f), yaw %.1f deg", goal.position.x(),
                    goal.position.y(), goal.position.z(), goal.yaw * 180.0 / M_PI);
}

void DroneSimNode::markerCallback(
    const visualization_msgs::InteractiveMarkerFeedbackConstPtr& feedback) {
  if (feedback->event_type == visualization_msgs::InteractiveMarkerFeedback::POSE_UPDATE) {
    setGoal(feedback->pose);
  }
}

void DroneSimNode::setGoal(const geometry_msgs::Pose& pose) {
  simulator_.setGoal(toWaypoint(pose));
  marker_target_ = simulator_.target();
  goal_server_.setPose(kGoalMarkerName, toPoseMsg(marker_target_));
  goal_server_.applyChanges();
}

void DroneSimNode::updateGoalMarker() {
  const Waypoint& target = simulator_.target();
  if (simulator_.hasGoal() || (target.position == marker_target_.position &&
                               target.yaw == marker_target_.yaw)) {
    return;
  }
  marker_target_ = target;
  goal_server_.setPose(kGoalMarkerName, toPoseMsg(marker_target_));
  goal_server_.applyChanges();
}

}  // namespace lidar_sim
