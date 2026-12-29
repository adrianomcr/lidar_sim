#ifndef LIDAR_SIM_VIEWER_SIMULATION_SESSION_H
#define LIDAR_SIM_VIEWER_SIMULATION_SESSION_H

#include <atomic>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>

#include "lidar_sim/gpu_mesh_scanner.h"
#include "lidar_sim/lidar_scanner.h"
#include "lidar_sim/motion/circular_trajectory.h"
#include "lidar_sim/triangle_mesh.h"
#include "lidar_sim/motion/drone_simulator.h"
#include "lidar_sim/motion/motion_simulator.h"
#include "lidar_sim/sim_config.h"
#include "lidar_sim/world.h"
#include "simulation_sink.h"

namespace lidar_sim {

/// Runs the LiDAR and the selected motion model off the GUI thread.
///
/// The world and the scanner are immutable while a scan is in progress. The GUI only reads the
/// latest snapshot, so it stays responsive when a revolution takes longer than the scan period.
class SimulationSession {
 public:
  struct Snapshot {
    std::vector<float> points;
    std::vector<float> sensor_lines;
    std::vector<float> path_lines;
    double sim_time = 0.0;
    double scan_ms = 0.0;
    int valid_points = 0;
    bool scanning = false;
    std::string error;
    bool has_target = false;  ///< Drone mode: `target` is the goal or the active waypoint.
    Waypoint target;
    std::uint64_t point_revision = 0;
    std::uint64_t line_revision = 0;
  };

  SimulationSession() = default;
  ~SimulationSession();

  SimulationSession(const SimulationSession&) = delete;
  SimulationSession& operator=(const SimulationSession&) = delete;

  /// Builds the scanner and the motion model, then computes a scan at t = 0.
  /// The previous run is stopped only after construction succeeds.
  /// A PLY or OBJ `mesh` is ray-cast on the GPU. A YAML `world` stays on the CPU. Exactly one is set.
  /// @throws std::invalid_argument when the configuration is inconsistent.
  /// @throws std::runtime_error when a mesh was given and no GPU can cast it.
  void start(const SimulationConfig& config, const LidarModel& model, MotionMode mode,
             std::shared_ptr<const World> world, std::shared_ptr<const TriangleMesh> mesh);

  void stop();
  void setPlaying(bool playing);
  void setSpeed(double speed);
  /// How long a return stays in the displayed cloud, in simulation seconds.
  /// Zero keeps only the latest revolution. Older returns fade, then drop.
  void setPointDecay(double seconds);
  /// 0 colors by world height, 1 uses one flat color, and 2 and above select a field from
  /// `pointColorFields` in order.
  void setPointColor(int choice);
  void resetTime();
  /// Drone mode: fly to `goal` instead of the waypoints. Kept across start() and resetTime().
  void setDroneGoal(const Waypoint& goal);
  void clearDroneGoal();
  /// Replaces the mission of a running drone without resetting the clock. Positions edited in
  /// the view arrive here.
  void setDroneWaypoints(std::vector<WaypointSpec> waypoints);
  /// Streams the run to `sink` while it plays, one motion step per wall-clock step, so its
  /// timing follows the wall clock. Null detaches it. Kept across start().
  void setSink(std::shared_ptr<SimulationSink> sink);
  bool playing() const { return playing_.load(); }

  /// Copies the latest numbers. The point and line buffers are copied only when their revision
  /// differs from the revision the caller already drew.
  Snapshot snapshotFor(std::uint64_t point_revision, std::uint64_t line_revision) const;
  std::uint64_t pointRevision() const;
  int validPoints() const;

  /// A numeric return field the view can color by. The ramp stretches across the values in the cloud.
  struct PointColorField {
    std::string name;
    enum class Kind { Distance, Azimuth, Time, Ring, Signal, Reflectivity };
    Kind kind = Kind::Distance;
    float minimum = 0.0f;
    float maximum = 1.0f;
  };
  /// Fields offered for `model`, in the order `setPointColor` indexes after Height and Flat.
  static std::vector<PointColorField> pointColorFields(const LidarModel& model);

 private:
  void threadMain();
  void rebuildMotion();
  /// Hands a goal changed by the GUI, or any goal with `force`, to the drone. Returns true when
  /// the drone got it.
  bool applyDroneGoal(bool force = false);
  bool applyDroneWaypoints();
  /// The sink, after telling a newly attached one about the run. Simulation thread only.
  std::shared_ptr<SimulationSink> activeSink();
  MotionSample motionSample() const;
  /// Casts the revolution and returns the pose the cloud is expressed in.
  TimedPose scan();
  /// Uploads the mesh on the simulation thread the first time a mesh scene is scanned.
  void ensureGpu();
  void publishLines();
  void setError(const std::string& message);
  void storeScan(const Eigen::Vector3d& position, const Eigen::Quaterniond& orientation);
  void composePoints(std::vector<float>& points, int& count);
  void refreshCloudIfDisplayChanged();
  void stepMotion(double dt);
  void beginScanWindow();
  void recordScanPose();
  void rememberTrail(const Eigen::Vector3d& position);
  Eigen::Vector3d sensorPosition() const;
  Eigen::Quaterniond sensorOrientation() const;
  std::vector<float> makeSensorLines(const Eigen::Vector3d& position,
                                     const Eigen::Quaterniond& orientation) const;
  std::vector<float> makePathLines(const Eigen::Vector3d& position) const;

  SimulationConfig config_;
  MotionMode mode_ = MotionMode::Static;
  std::shared_ptr<const World> world_;
  std::shared_ptr<const TriangleMesh> mesh_;
  std::unique_ptr<GpuMeshScanner> gpu_;
  std::unique_ptr<LidarScanner> scanner_;
  std::unique_ptr<MotionSimulator> motion_;
  std::unique_ptr<DroneSimulator> drone_;
  std::unique_ptr<CircularTrajectory> circle_;
  double sim_time_ = 0.0;
  /// Poses of the revolution in progress. `time` is seconds after `window_start_`.
  /// The sample at time 0 is the frame the cloud is expressed in.
  double window_start_ = 0.0;
  std::vector<TimedPose> window_poses_;
  std::vector<Eigen::Vector3d> trail_;
  std::vector<LidarReturn> returns_;

  struct StoredScan {
    double time = 0.0;
    std::vector<float> xyz;  ///< World-frame positions, three floats per return.
    /// One value per `color_fields_` entry, for each point, in that order.
    std::vector<float> values;
  };
  std::deque<StoredScan> scans_;
  std::vector<PointColorField> color_fields_;
  bool z_ready_ = false;
  float z_min_ = 0.0f;  ///< World-frame height range used to color the cloud.
  float z_max_ = 0.0f;
  double applied_decay_ = -1.0;
  int applied_color_ = -1;

  /// Revision of the goal the drone flies to. Thread side only.
  std::uint64_t applied_goal_revision_ = 0;
  std::uint64_t applied_waypoint_revision_ = 0;

  mutable std::mutex mutex_;
  Snapshot published_;
  bool goal_enabled_ = false;  ///< Guarded by mutex_, like goal_ and goal_revision_.
  Waypoint goal_;
  std::uint64_t goal_revision_ = 0;
  std::vector<WaypointSpec> pending_waypoints_;
  std::uint64_t waypoint_revision_ = 0;
  std::shared_ptr<SimulationSink> sink_;  ///< Guarded by mutex_, like sink_started_.
  bool sink_started_ = false;
  std::atomic<bool> stop_{false};
  std::atomic<bool> playing_{false};
  std::atomic<bool> reset_requested_{false};
  std::atomic<double> speed_{1.0};
  std::atomic<double> point_decay_{0.0};
  /// 0 is height, 1 is flat, 2 and above index `color_fields_`.
  std::atomic<int> color_choice_{0};
  std::thread thread_;
};

}  // namespace lidar_sim

#endif  // LIDAR_SIM_VIEWER_SIMULATION_SESSION_H
