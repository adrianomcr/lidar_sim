#include "lidar_sim/ros/lidar_sim_node.h"

#include <algorithm>
#include <iterator>

#include "lidar_sim/ros/conversions.h"
#include "lidar_sim/ros/params.h"
#include "lidar_sim/triangle_mesh.h"
#include "lidar_sim/world_file.h"

namespace lidar_sim {

namespace {

/// Ray-cast time and publication latency of the clouds, logged once per second.
///
/// t1 is the scan start, t2 the scan end, t3 the publication. The header stamp is t1. The ray
/// cast runs from t2 to t3 and must finish inside one period or the next revolution starts late.
class ScanTimingStats {
 public:
  explicit ScanTimingStats(double scan_period) : scan_period_(scan_period) { reset(); }

  /// @param compute_time Wall time spent casting and publishing [s].
  /// @param stamp_age    Time from the header stamp to publication [s].
  /// @param started_late Time from the end of the revolution to the start of the cast [s].
  void add(double compute_time, double stamp_age, double started_late) {
    ++count_;
    compute_sum_ += compute_time;
    compute_max_ = std::max(compute_max_, compute_time);
    age_sum_ += stamp_age;
    age_max_ = std::max(age_max_, stamp_age);
    late_max_ = std::max(late_max_, started_late);
    ROS_DEBUG("Scan period %.4f s, compute %.4f s, stamp age %.4f s, started %.4f s after t2",
              scan_period_, compute_time, stamp_age, started_late);
    if (compute_time > scan_period_) {
      ++overruns_;
      ROS_WARN_THROTTLE(1.0,
                        "Scan compute %.3f s exceeds the %.3f s period, so the next revolution "
                        "starts late",
                        compute_time, scan_period_);
    }
    if ((ros::WallTime::now() - window_start_).toSec() >= 1.0) {
      ROS_INFO("Scan timing: period %.3f s | compute mean %.3f s max %.3f s (%.0f%% of period) | "
               "stamp age at publish mean %.3f s max %.3f s | started late by up to %.3f s | "
               "%d scans, %d over period",
               scan_period_, compute_sum_ / count_, compute_max_,
               100.0 * compute_max_ / scan_period_, age_sum_ / count_, age_max_,
               std::max(0.0, late_max_), count_, overruns_);
      reset();
    }
  }

 private:
  void reset() {
    window_start_ = ros::WallTime::now();
    count_ = 0;
    overruns_ = 0;
    compute_sum_ = 0.0;
    compute_max_ = 0.0;
    age_sum_ = 0.0;
    age_max_ = 0.0;
    late_max_ = 0.0;
  }

  double scan_period_;
  ros::WallTime window_start_;
  int count_ = 0;
  int overruns_ = 0;
  double compute_sum_ = 0.0;
  double compute_max_ = 0.0;
  double age_sum_ = 0.0;
  double age_max_ = 0.0;
  double late_max_ = 0.0;
};

}  // namespace

LidarSimNode::LidarSimNode(ros::NodeHandle& nh, const ros::NodeHandle& pnh)
    : params_(parseLidarParams(getNamespaceParams(pnh), paramPath(pnh))),
      lidar_file_(getRequiredParam<std::string>(pnh, "lidar_file")),
      model_(loadLidarModel(lidar_file_)),
      world_file_(getRequiredParam<std::string>(pnh, "world_file")),
      scanner_(params_.scannerConfig(model_)),
      point_time_(pointTimeFormatFromName(params_.point_time)),
      position_(params_.initial_position),
      orientation_(params_.initialOrientation()) {
  const LidarConfig& scanner = scanner_.config();
  ROS_INFO("LiDAR model %s from %s: %d rings x %d columns at %g Hz, range %g to %g m",
           model_.name.empty() ? "(unnamed)" : model_.name.c_str(), lidar_file_.c_str(),
           scanner.num_rings, scanner.num_azimuth_steps, scanner.scan_rate, scanner.min_range,
           scanner.max_range);
  if (isTriangleMeshPath(world_file_)) {
    mesh_ = std::make_shared<const TriangleMesh>(loadTriangleMesh(world_file_));
    std::string reason;
    if (!GpuMeshScanner::available(&reason)) {
      throw std::runtime_error("A triangle mesh is ray-cast on the GPU, and " + reason +
                               ". Use a YAML world instead.");
    }
    gpu_ = std::make_unique<GpuMeshScanner>(*mesh_, static_cast<float>(params_.default_reflectivity));
    ROS_INFO("Loaded %zu triangles from %s (GPU)", mesh_->triangles.size(), world_file_.c_str());
  } else {
    world_ = loadWorldFile(world_file_);
    ROS_INFO("Loaded %zu objects from %s", world_.size(), world_file_.c_str());
  }
  if (params_.tf_inverse) {
    ROS_INFO(
        "Point cloud frame is %s; ground-truth TF is %s -> %s, the inverse pose, so a SLAM can "
        "parent %s",
        params_.lidar_frame.c_str(), params_.lidar_frame.c_str(), params_.world_frame.c_str(),
        params_.lidar_frame.c_str());
  } else {
    ROS_INFO("Point cloud frame is %s; ground-truth TF is %s -> %s", params_.lidar_frame.c_str(),
             params_.world_frame.c_str(), params_.tf_child_frame.c_str());
  }
  ROS_INFO("Point time format is %s", params_.point_time.c_str());

  // The ray cast does not spin, so poses for the next revolution arrive while it runs.
  // 200 messages is about 1.7 s at the default 120 Hz motion rate.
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
  ScanTimingStats stats(scan_period);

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
    if (gpu_) {
      gpu_->scan(scanner_, poses, returns_);
    } else {
      scanner_.scan(world_, poses, returns_);
    }

    // The TF is the pose at the start of the revolution. Point `time` is the offset from this
    // stamp. With skew on, the point is in the sensor frame at stamp + time. With disable_skew,
    // every point has time 0 and is in the frame of this TF.
    const TimedPose& reference = poses.front();
    tf_broadcaster_.sendTransform(
        toGroundTruthTransform(reference.position, reference.orientation, params_, scan_start));
    toPointCloud2(returns_, params_.lidar_frame, scan_start, cloud_, point_time_, model_.signal,
                  model_.reflectivity, model_.publish_ring, static_cast<float>(params_.intensity));
    cloud_pub_.publish(cloud_);

    stats.add((ros::WallTime::now() - compute_started_wall).toSec(),
              (ros::Time::now() - scan_start).toSec(), started_late);

    scan_start = scan_end;
    trimPoseHistory(scan_start);
  }
}

}  // namespace lidar_sim
