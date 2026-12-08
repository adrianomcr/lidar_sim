#ifndef LIDAR_SIM_VIEWER_ROS_BRIDGE_H
#define LIDAR_SIM_VIEWER_ROS_BRIDGE_H

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "simulation_sink.h"

namespace lidar_sim {

/// Publishes the viewer's simulation as the ROS node `lidar_sim_viewer`, with the topics and TF
/// of sim_lidar and of sim_motion or sim_drone, built from the same data the viewer draws. A pose
/// on `drone_goal` goes to the goal handler, on a ROS thread.
///
/// Stamps follow the wall clock: the first sample after a start, a pause or a reset is "now".
/// This header includes neither ROS nor Qt, whose headers clash.
class RosBridge : public SimulationSink {
 public:
  using GoalHandler = std::function<void(const Waypoint&)>;

  /// Command-line arguments with ":=" (__name:=, __ns:=, topic remappings), applied by connect().
  static void setRemappings(const std::vector<std::string>& arguments);
  /// Initializes ROS on the first call and checks the master. False, with the reason in `error`,
  /// when no master answers at ROS_MASTER_URI or a running node already has this node's name.
  static bool connect(std::string& error);
  static bool masterAnswers();
  static std::string masterUri();
  /// Leaves ROS. Call after the last bridge is destroyed.
  static void shutdown();
  /// False once ROS shut this node down, for example when another node took its name.
  static bool ok();

  /// Requires a successful connect().
  explicit RosBridge(GoalHandler on_goal);
  ~RosBridge() override;

  void onStart(const SimulationConfig& config, MotionMode mode) override;
  void onMotion(const MotionSample& sample) override;
  void onScan(double start_time, const TimedPose& reference,
              const std::vector<LidarReturn>& returns) override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace lidar_sim

#endif  // LIDAR_SIM_VIEWER_ROS_BRIDGE_H
