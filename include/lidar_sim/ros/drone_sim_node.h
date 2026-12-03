#ifndef LIDAR_SIM_ROS_DRONE_SIM_NODE_H
#define LIDAR_SIM_ROS_DRONE_SIM_NODE_H

#include <geometry_msgs/PoseStamped.h>
#include <interactive_markers/interactive_marker_server.h>
#include <ros/ros.h>
#include <visualization_msgs/Marker.h>

#include "lidar_sim/motion/drone_simulator.h"
#include "lidar_sim/ros/lidar_state_publisher.h"
#include "lidar_sim/sim_config.h"

namespace lidar_sim {

/// ROS front end of DroneSimulator.
///
/// Besides the LiDAR state, publishes the drone ground truth on `drone_odom_gt` and the active
/// waypoint on `marker_setpoint`. A pose on `drone_goal`, or dragging the `drone_goal_marker`
/// interactive marker in RViz, replaces the mission with that goal (position and yaw).
/// Parameters are the `sim_drone` section of config/params.yaml, read from the private namespace.
class DroneSimNode {
 public:
  /// @throws std::runtime_error on missing or invalid parameters.
  DroneSimNode(ros::NodeHandle& nh, const ros::NodeHandle& pnh);

  /// Blocks until ROS shuts down.
  void run();

 private:
  void publish(const ros::Time& stamp);
  void goalCallback(const geometry_msgs::PoseStamped::ConstPtr& msg);
  void markerCallback(const visualization_msgs::InteractiveMarkerFeedbackConstPtr& feedback);
  void setGoal(const geometry_msgs::Pose& pose);
  /// Moves the interactive marker to the current target when it changed.
  void updateGoalMarker();

  SimulationConfig::Drone params_;
  DroneSimulator simulator_;
  LidarStatePublisher publisher_;
  ros::Publisher drone_odometry_pub_;
  ros::Publisher setpoint_marker_pub_;
  ros::Subscriber goal_sub_;
  visualization_msgs::Marker setpoint_marker_;
  interactive_markers::InteractiveMarkerServer goal_server_;
  Waypoint marker_target_;
};

}  // namespace lidar_sim

#endif  // LIDAR_SIM_ROS_DRONE_SIM_NODE_H
