#include "lidar_sim/ros/lidar_sim_node.h"

#include <algorithm>
#include <iterator>

#include "lidar_sim/math_utils.h"
#include "lidar_sim/ros/conversions.h"
#include "lidar_sim/ros/params.h"

namespace lidar_sim {

namespace {

LidarConfig readLidarConfig(const ros::NodeHandle& pnh) {
  LidarConfig config;
  config.scan_rate = getRequiredParam<double>(pnh, "scan_rate");
  config.num_azimuth_steps = getRequiredParam<int>(pnh, "num_azimuth_steps");
  config.num_rings = getRequiredParam<int>(pnh, "num_rings");
  config.min_elevation = degToRad(getRequiredParam<double>(pnh, "min_elevation_deg"));
  config.max_elevation = degToRad(getRequiredParam<double>(pnh, "max_elevation_deg"));
  config.min_range = getRequiredParam<double>(pnh, "min_range");
  config.max_range = getRequiredParam<double>(pnh, "max_range");
  config.range_noise_stddev = getRequiredParam<double>(pnh, "range_noise_stddev");
  config.counterclockwise = getRequiredParam<bool>(pnh, "counterclockwise");
  config.azimuth_offset = degToRad(getRequiredParam<double>(pnh, "azimuth_offset_deg"));
  config.disable_skew = getRequiredParam<bool>(pnh, "disable_skew");
  config.intensity = static_cast<float>(getRequiredParam<double>(pnh, "intensity"));
  config.num_threads = getRequiredParam<int>(pnh, "num_threads");
  return config;
}

}  // namespace

LidarSimNode::LidarSimNode(ros::NodeHandle& nh, const ros::NodeHandle& pnh)
    : world_(loadWorldFile(getRequiredParam<std::string>(pnh, "world_file"))),
      scanner_(readLidarConfig(pnh)),
      world_frame_(getRequiredParam<std::string>(pnh, "world_frame")),
      lidar_frame_(getRequiredParam<std::string>(pnh, "lidar_frame")),
      position_(getVector3Param(pnh, "initial_position")),
      orientation_(getRpyDegParam(pnh, "initial_rpy_deg")) {
  pnh.param("tf_child_frame", tf_child_frame_, lidar_frame_);
  if (tf_child_frame_.empty()) {
    tf_child_frame_ = lidar_frame_;
  }
  std::string point_time_name = "sim";
  pnh.param("point_time", point_time_name, point_time_name);
  point_time_ = pointTimeFormatFromName(point_time_name);
  ROS_INFO("Loaded %zu objects from %s", world_.size(),
           getRequiredParam<std::string>(pnh, "world_file").c_str());
  ROS_INFO("Point cloud frame is %s; ground-truth TF is %s -> %s", lidar_frame_.c_str(),
           world_frame_.c_str(), tf_child_frame_.c_str());
  ROS_INFO("Point time format is %s", point_time_name.c_str());

  // The ray cast does not spin, so poses for the next revolution arrive while it runs.
  // 200 messages is 4 s at the default 50 Hz motion rate.
  odometry_sub_ = nh.subscribe("lidar_odom_gt", 200, &LidarSimNode::odometryCallback, this);
  cloud_pub_ = nh.advertise<sensor_msgs::PointCloud2>("velodyne_points", 1);
}

void LidarSimNode::odometryCallback(const nav_msgs::Odometry::ConstPtr& msg) {
  const auto& pose = msg->pose.pose;
  StampedPose sample;
  sample.stamp = msg->header.stamp;
  if (sample.stamp.isZero()) {
    sample.stamp = ros::Time::now();
  }
  sample.position = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
  sample.orientation = Eigen::Quaterniond(pose.orientation.w, pose.orientation.x, pose.orientation.y,
                                          pose.orientation.z);
  if (sample.orientation.norm() > 1e-8) {
    sample.orientation.normalize();
  } else {
    sample.orientation = Eigen::Quaterniond::Identity();
  }
  position_ = sample.position;
  orientation_ = sample.orientation;

  const auto later = std::upper_bound(
      pose_history_.begin(), pose_history_.end(), sample.stamp,
      [](const ros::Time& stamp, const StampedPose& stored) { return stamp < stored.stamp; });
  if (later != pose_history_.begin() && std::prev(later)->stamp == sample.stamp) {
    *std::prev(later) = sample;
    return;
  }
  pose_history_.insert(later, sample);
  while (pose_history_.size() > 500) {
    pose_history_.pop_front();
  }
}

std::vector<TimedPose> LidarSimNode::posesForScan(const ros::Time& start, double period) const {
  std::vector<TimedPose> poses;
  const auto push = [&poses](double time, const Eigen::Vector3d& position,
                             const Eigen::Quaterniond& orientation) {
    if (!poses.empty() && time <= poses.back().time) {
      poses.back().position = position;
      poses.back().orientation = orientation;
      return;
    }
    TimedPose pose;
    pose.time = time;
    pose.position = position;
    pose.orientation = orientation;
    poses.push_back(pose);
  };

  if (pose_history_.empty()) {
    push(0.0, position_, orientation_);
    return poses;
  }

  const ros::Time end = start + ros::Duration(period);
  const StampedPose* at_start = nullptr;
  for (const StampedPose& sample : pose_history_) {
    if (sample.stamp > start) {
      break;
    }
    at_start = &sample;
  }
  if (at_start != nullptr) {
    push(0.0, at_start->position, at_start->orientation);
  }

  for (const StampedPose& sample : pose_history_) {
    if (sample.stamp <= start) {
      continue;
    }
    if (sample.stamp > end) {
      break;
    }
    if (poses.empty()) {
      // The first message arrived after the revolution started. Hold it back to time 0.
      push(0.0, sample.position, sample.orientation);
    }
    push((sample.stamp - start).toSec(), sample.position, sample.orientation);
  }
  if (poses.empty()) {
    // Every sample is later than this revolution. Hold the earliest one.
    push(0.0, pose_history_.front().position, pose_history_.front().orientation);
  }
  return poses;
}

void LidarSimNode::trimPoseHistory(const ros::Time& start) {
  while (pose_history_.size() >= 2 && pose_history_[1].stamp <= start) {
    pose_history_.pop_front();
  }
}

void LidarSimNode::run() {
  const double scan_period = 1.0 / scanner_.config().scan_rate;
  // Spin often enough to catch several odometry messages inside one revolution.
  const ros::Duration poll(std::min(0.002, scan_period));
  ros::Time scan_start = ros::Time::now();

  // t1 is scan_start, t2 is scan_end, t3 is publication. The header stamp is t1. The ray cast
  // runs from t2 to t3 and must finish inside one period or the next revolution starts late.
  ros::WallTime stats_window_start = ros::WallTime::now();
  int stats_count = 0;
  int stats_overruns = 0;
  double stats_compute_sum = 0.0;
  double stats_compute_max = 0.0;
  double stats_age_sum = 0.0;
  double stats_age_max = 0.0;
  double stats_late_max = 0.0;

  while (ros::ok()) {
    const ros::Time scan_end = scan_start + ros::Duration(scan_period);
    // The revolution is collected before any ray is cast, so every firing time is already
    // in the pose history (or earlier than the first sample, which is then held).
    while (ros::ok() && ros::Time::now() < scan_end) {
      ros::spinOnce();
      const ros::Time now = ros::Time::now();
      if (now >= scan_end) {
        break;
      }
      const ros::Duration remaining = scan_end - now;
      (remaining < poll ? remaining : poll).sleep();
    }
    if (!ros::ok()) {
      break;
    }
    ros::spinOnce();

    const ros::Time compute_started_ros = ros::Time::now();
    const ros::WallTime compute_started_wall = ros::WallTime::now();
    const double started_late = (compute_started_ros - scan_end).toSec();
    const std::vector<TimedPose> poses = posesForScan(scan_start, scan_period);
    scanner_.scan(world_, poses, returns_);

    // The TF is the pose at the start of the revolution. Point `time` is the offset from this
    // stamp. With skew on, the point is in the sensor frame at stamp + time. With disable_skew,
    // every point has time 0 and is in the frame of this TF.
    const TimedPose& reference = poses.front();
    tf_broadcaster_.sendTransform(toTransformMsg(reference.position, reference.orientation,
                                                 world_frame_, tf_child_frame_, scan_start));
    toPointCloud2(returns_, lidar_frame_, scan_start, cloud_, point_time_);
    cloud_pub_.publish(cloud_);

    const double compute_time = (ros::WallTime::now() - compute_started_wall).toSec();
    const double stamp_age = (ros::Time::now() - scan_start).toSec();
    stats_count += 1;
    stats_compute_sum += compute_time;
    stats_compute_max = std::max(stats_compute_max, compute_time);
    stats_age_sum += stamp_age;
    stats_age_max = std::max(stats_age_max, stamp_age);
    stats_late_max = std::max(stats_late_max, started_late);
    ROS_DEBUG("Scan period %.4f s, compute %.4f s, stamp age %.4f s, started %.4f s after t2",
              scan_period, compute_time, stamp_age, started_late);
    if (compute_time > scan_period) {
      stats_overruns += 1;
      ROS_WARN_THROTTLE(1.0,
                        "Scan compute %.3f s exceeds the %.3f s period, so the next revolution "
                        "starts late",
                        compute_time, scan_period);
    }

    const double stats_elapsed = (ros::WallTime::now() - stats_window_start).toSec();
    if (stats_elapsed >= 1.0) {
      const double compute_mean = stats_compute_sum / stats_count;
      ROS_INFO("Scan timing: period %.3f s | compute mean %.3f s max %.3f s (%.0f%% of period) | "
               "stamp age at publish mean %.3f s max %.3f s | started late by up to %.3f s | "
               "%d scans, %d over period",
               scan_period, compute_mean, stats_compute_max,
               100.0 * stats_compute_max / scan_period, stats_age_sum / stats_count, stats_age_max,
               std::max(0.0, stats_late_max), stats_count, stats_overruns);
      stats_window_start = ros::WallTime::now();
      stats_count = 0;
      stats_overruns = 0;
      stats_compute_sum = 0.0;
      stats_compute_max = 0.0;
      stats_age_sum = 0.0;
      stats_age_max = 0.0;
      stats_late_max = 0.0;
    }

    scan_start = scan_end;
    trimPoseHistory(scan_start);
  }
}

}  // namespace lidar_sim
