#include "ros_bridge.h"

#include <cmath>
#include <cstdint>
#include <mutex>
#include <utility>

#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/network.h>
#include <ros/ros.h>
#include <xmlrpcpp/XmlRpcClient.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/Marker.h>

#include "lidar_sim/ros/conversions.h"
#include "lidar_sim/ros/lidar_state_publisher.h"

namespace lidar_sim {

namespace {

/// A sample this far from "now" restarts the stamps: the run was paused or reset [s].
constexpr double kResyncThreshold = 0.25;

/// roscpp cannot start again once it has shut down.
bool g_was_started = false;
ros::M_string g_remappings;

/// True when the master lists a node named `name` that answers. Registering the same name
/// would make the master shut that node down.
bool nodeIsRunning(const std::string& name) {
  XmlRpc::XmlRpcValue request;
  XmlRpc::XmlRpcValue response;
  XmlRpc::XmlRpcValue payload;
  request[0] = name;
  request[1] = name;
  if (!ros::master::execute("lookupNode", request, response, payload, false)) {
    return false;
  }
  std::string host;
  std::uint32_t port = 0;
  if (payload.getType() != XmlRpc::XmlRpcValue::TypeString ||
      !ros::network::splitURI(static_cast<std::string>(payload), host, port)) {
    return false;
  }
  XmlRpc::XmlRpcClient client(host.c_str(), static_cast<int>(port), "/");
  XmlRpc::XmlRpcValue pid_request;
  XmlRpc::XmlRpcValue pid_response;
  pid_request[0] = name;
  return client.execute("getPid", pid_request, pid_response) && !client.isFault();
}

}  // namespace

struct RosBridge::Impl {
  explicit Impl(GoalHandler handler)
      : on_goal(std::move(handler)),
        spinner(1),
        cloud_pub(nh.advertise<sensor_msgs::PointCloud2>("velodyne_points", 1)),
        drone_odometry_pub(nh.advertise<nav_msgs::Odometry>("drone_odom_gt", 10)),
        setpoint_pub(nh.advertise<visualization_msgs::Marker>("marker_setpoint", 1)),
        goal_sub(nh.subscribe("drone_goal", 1, &Impl::goalCallback, this)) {
    spinner.start();
  }

  ~Impl() { spinner.stop(); }

  /// Stamp of simulation time `time`. Caller holds `mutex`.
  ros::Time stamp(double time, bool resync) {
    const ros::Time now = ros::Time::now();
    const double offset = (anchor + ros::Duration(time) - now).toSec();
    if (!anchored || (resync && std::abs(offset) > kResyncThreshold)) {
      anchor = now - ros::Duration(time);
      anchored = true;
    }
    return anchor + ros::Duration(time);
  }

  void goalCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    std::string frame;
    {
      std::lock_guard<std::mutex> lock(mutex);
      frame = config.drone.world_frame;
    }
    if (!msg->header.frame_id.empty() && msg->header.frame_id != frame) {
      ROS_WARN_THROTTLE(5.0, "Ignoring drone_goal in frame '%s': it must be '%s'",
                        msg->header.frame_id.c_str(), frame.c_str());
      return;
    }
    on_goal(toWaypoint(msg->pose));
  }

  GoalHandler on_goal;
  ros::NodeHandle nh;
  ros::AsyncSpinner spinner;
  tf2_ros::TransformBroadcaster tf_broadcaster;
  ros::Publisher cloud_pub;
  ros::Publisher drone_odometry_pub;
  ros::Publisher setpoint_pub;
  ros::Subscriber goal_sub;

  std::mutex mutex;  ///< Guards everything below; the goal callback runs on the spinner thread.
  SimulationConfig config;
  std::unique_ptr<LidarStatePublisher> state_pub;
  PointTimeFormat point_time = PointTimeFormat::Sim;
  visualization_msgs::Marker setpoint_marker;
  sensor_msgs::PointCloud2 cloud;
  ros::Time anchor;
  bool anchored = false;
};

bool RosBridge::connect(std::string& error) {
  if (g_was_started && !ros::isStarted()) {
    error = "ROS shut this node down. Restart the viewer to publish again.";
    return false;
  }
  if (!ros::isInitialized()) {
    ros::init(g_remappings, "lidar_sim_viewer", ros::init_options::NoSigintHandler);
  }
  if (!ros::master::check()) {
    error = "No ROS master answers at " + ros::master::getURI() + ".";
    return false;
  }
  // Started explicitly, so destroying the last node handle does not shut ROS down.
  if (!ros::isStarted()) {
    if (nodeIsRunning(ros::this_node::getName())) {
      error = "The node " + ros::this_node::getName() +
              " is already running. Close it, or start this viewer with __name:=<other name>.";
      return false;
    }
    ros::start();
    g_was_started = true;
  }
  return true;
}

bool RosBridge::ok() { return ros::ok(); }

void RosBridge::setRemappings(const std::vector<std::string>& arguments) {
  g_remappings.clear();
  for (const std::string& argument : arguments) {
    const std::size_t split = argument.find(":=");
    if (split != std::string::npos) {
      g_remappings[argument.substr(0, split)] = argument.substr(split + 2);
    }
  }
}

bool RosBridge::masterAnswers() { return ros::isInitialized() && ros::master::check(); }

std::string RosBridge::masterUri() {
  return ros::isInitialized() ? ros::master::getURI() : std::string();
}

void RosBridge::shutdown() {
  if (ros::isStarted()) {
    ros::shutdown();
  }
}

RosBridge::RosBridge(GoalHandler on_goal) : impl_(std::make_unique<Impl>(std::move(on_goal))) {}

RosBridge::~RosBridge() = default;

void RosBridge::onStart(const SimulationConfig& config, MotionMode mode) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->config = config;
  // The frames and marker of the node this mode stands in for.
  std::string world_frame = config.lidar.world_frame;
  std::string lidar_frame = config.lidar.lidar_frame;
  MarkerStyle marker = config.motion.lidar_marker;
  if (mode == MotionMode::Circle) {
    world_frame = config.motion.world_frame;
    lidar_frame = config.motion.lidar_frame;
  } else if (mode == MotionMode::Drone) {
    world_frame = config.drone.world_frame;
    lidar_frame = config.drone.lidar_frame;
    marker = config.drone.lidar_marker;
  }
  impl_->state_pub = std::make_unique<LidarStatePublisher>(impl_->nh, world_frame, lidar_frame,
                                                           marker);
  impl_->point_time = pointTimeFormatFromName(config.lidar.point_time);
  impl_->setpoint_marker = makeMarker(config.drone.setpoint_marker, "setpoint_marker",
                                      visualization_msgs::Marker::SPHERE,
                                      config.drone.world_frame);
  impl_->anchored = false;
}

void RosBridge::onMotion(const MotionSample& sample) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (!impl_->state_pub) {
    return;
  }
  const ros::Time stamp = impl_->stamp(sample.time, true);
  impl_->state_pub->publish(sample.position, sample.imu, stamp);
  if (sample.has_drone) {
    const SimulationConfig::Drone& drone = impl_->config.drone;
    impl_->drone_odometry_pub.publish(toOdometryMsg(sample.drone_position,
                                                    sample.drone_orientation, drone.world_frame,
                                                    drone.drone_frame, stamp));
    impl_->setpoint_marker.header.stamp = stamp;
    setMarkerPose(sample.target.position, Eigen::Quaterniond::Identity(),
                  impl_->setpoint_marker);
    impl_->setpoint_pub.publish(impl_->setpoint_marker);
  }
}

void RosBridge::onScan(double start_time, const TimedPose& reference,
                       const std::vector<LidarReturn>& returns) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  // The revolution started a scan period ago, so this stamp is in the past, as in sim_lidar.
  const ros::Time stamp = impl_->stamp(start_time, false);
  const SimulationConfig::Lidar& lidar = impl_->config.lidar;
  impl_->tf_broadcaster.sendTransform(
      toGroundTruthTransform(reference.position, reference.orientation, lidar, stamp));
  toPointCloud2(returns, lidar.lidar_frame, stamp, impl_->cloud, impl_->point_time, lidar.signal,
                lidar.reflectivity, lidar.publish_ring, static_cast<float>(lidar.intensity));
  impl_->cloud_pub.publish(impl_->cloud);
}

}  // namespace lidar_sim
