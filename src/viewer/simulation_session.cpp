#include "simulation_session.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

#include "lidar_sim/math_utils.h"
#include "lidar_sim/return_channel.h"

namespace lidar_sim {
namespace {

/// Step rate of the static pose, which only matters for the poses streamed to a sink [Hz].
constexpr double kStaticRate = 100.0;

void pushVertex(std::vector<float>& dst, const Eigen::Vector3d& point, float r, float g,
                float b) {
  dst.push_back(static_cast<float>(point.x()));
  dst.push_back(static_cast<float>(point.y()));
  dst.push_back(static_cast<float>(point.z()));
  dst.push_back(0.0f);
  dst.push_back(0.0f);
  dst.push_back(1.0f);
  dst.push_back(r);
  dst.push_back(g);
  dst.push_back(b);
}

void addLine(std::vector<float>& dst, const Eigen::Vector3d& from, const Eigen::Vector3d& to,
             float r, float g, float b) {
  pushVertex(dst, from, r, g, b);
  pushVertex(dst, to, r, g, b);
}

void addCross(std::vector<float>& dst, const Eigen::Vector3d& center, double size, float r,
              float g, float b) {
  addLine(dst, center - size * Eigen::Vector3d::UnitX(), center + size * Eigen::Vector3d::UnitX(),
          r, g, b);
  addLine(dst, center - size * Eigen::Vector3d::UnitY(), center + size * Eigen::Vector3d::UnitY(),
          r, g, b);
  addLine(dst, center - size * Eigen::Vector3d::UnitZ(), center + size * Eigen::Vector3d::UnitZ(),
          r, g, b);
}

void heightColor(float z, bool ready, float z_min, float z_max, float fade, float& r, float& g,
                 float& b) {
  // Blue at the lowest world-frame height seen so far, red at the highest.
  float t = 0.5f;
  if (ready && z_max > z_min + 1e-4f) {
    t = std::clamp((z - z_min) / (z_max - z_min), 0.0f, 1.0f);
  }
  if (t < 0.25f) {
    const float u = t / 0.25f;
    r = 0.15f;
    g = 0.25f + 0.55f * u;
    b = 0.95f;
  } else if (t < 0.5f) {
    const float u = (t - 0.25f) / 0.25f;
    r = 0.15f;
    g = 0.80f + 0.15f * u;
    b = 0.95f * (1.0f - u);
  } else if (t < 0.75f) {
    const float u = (t - 0.5f) / 0.25f;
    r = 0.15f + 0.80f * u;
    g = 0.95f;
    b = 0.05f;
  } else {
    const float u = (t - 0.75f) / 0.25f;
    r = 0.95f;
    g = 0.95f * (1.0f - u) + 0.15f * u;
    b = 0.05f * (1.0f - u);
  }
  r *= fade;
  g *= fade;
  b *= fade;
}

}  // namespace

std::vector<SimulationSession::PointColorField> SimulationSession::pointColorFields(
    const LidarModel& model) {
  std::vector<PointColorField> fields;
  auto add = [&](std::string name, PointColorField::Kind kind, double minimum, double maximum) {
    PointColorField field;
    field.name = std::move(name);
    field.kind = kind;
    field.minimum = static_cast<float>(minimum);
    field.maximum = static_cast<float>(maximum);
    fields.push_back(std::move(field));
  };
  if (model.signal.enabled) {
    add(model.signal.field, PointColorField::Kind::Signal, model.signal.minimum, model.signal.maximum);
  }
  if (model.reflectivity.enabled) {
    add(model.reflectivity.field, PointColorField::Kind::Reflectivity, model.reflectivity.minimum,
        model.reflectivity.maximum);
  }
  if (model.publish_ring) {
    add("ring", PointColorField::Kind::Ring, 0.0, std::max(0, model.num_rings - 1));
  }
  add("distance", PointColorField::Kind::Distance, model.min_range, model.max_range);
  add("azimuth", PointColorField::Kind::Azimuth, 0.0, 2.0 * M_PI);
  const double period = model.scan_rate > 0.0 ? 1.0 / model.scan_rate : 0.1;
  add("time", PointColorField::Kind::Time, 0.0, period);
  return fields;
}

SimulationSession::~SimulationSession() { stop(); }

void SimulationSession::start(const SimulationConfig& config, const LidarModel& model,
                              MotionMode mode, std::shared_ptr<const World> world,
                              std::shared_ptr<const TriangleMesh> mesh) {
  if (static_cast<bool>(world) == static_cast<bool>(mesh)) {
    throw std::invalid_argument("Load a YAML world or a triangle mesh");
  }
  if (mesh) {
    std::string reason;
    if (!GpuMeshScanner::available(&reason)) {
      throw std::runtime_error("A triangle mesh is ray-cast on the GPU, and " + reason +
                               ". Use a YAML world instead.");
    }
  }
  // Construct before stopping the run that is already on screen. A bad edit then leaves it going.
  auto scanner = std::make_unique<LidarScanner>(config.lidar.scannerConfig(model));
  std::unique_ptr<MotionSimulator> motion;
  std::unique_ptr<DroneSimulator> drone;
  std::unique_ptr<CircularTrajectory> circle;
  if (mode == MotionMode::Circle) {
    const MotionSimulator::Config motion_config = config.motion.simulatorConfig();
    motion = std::make_unique<MotionSimulator>(motion_config);
    circle = std::make_unique<CircularTrajectory>(motion_config.trajectory);
  } else if (mode == MotionMode::Drone) {
    drone = std::make_unique<DroneSimulator>(config.drone.simulatorConfig());
  }

  stop();
  config_ = config;
  mode_ = mode;
  if (mesh != mesh_) {
    gpu_.reset();
  }
  world_ = std::move(world);
  mesh_ = std::move(mesh);
  scanner_ = std::move(scanner);
  motion_ = std::move(motion);
  drone_ = std::move(drone);
  circle_ = std::move(circle);
  applyDroneGoal(true);
  sim_time_ = 0.0;
  window_start_ = 0.0;
  window_poses_.clear();
  trail_.clear();
  returns_.clear();
  scans_.clear();
  color_fields_ = pointColorFields(model);
  z_ready_ = false;
  applied_decay_ = -1.0;
  applied_color_ = -1;
  playing_ = false;
  reset_requested_ = false;
  stop_ = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    sink_started_ = false;
    published_.scanning = false;
    published_.error.clear();
    published_.sim_time = 0.0;
    published_.valid_points = 0;
    published_.points.clear();
    published_.sensor_lines.clear();
    published_.path_lines.clear();
  }
  thread_ = std::thread([this] { threadMain(); });
}

void SimulationSession::stop() {
  stop_ = true;
  if (thread_.joinable()) {
    thread_.join();
  }
  stop_ = false;
}

void SimulationSession::setPlaying(bool playing) { playing_ = playing; }

void SimulationSession::setSpeed(double speed) { speed_ = std::max(0.05, speed); }

void SimulationSession::setPointDecay(double seconds) { point_decay_ = std::max(0.0, seconds); }

void SimulationSession::setPointColor(int choice) { color_choice_ = std::max(0, choice); }

void SimulationSession::resetTime() { reset_requested_ = true; }

void SimulationSession::setDroneGoal(const Waypoint& goal) {
  std::lock_guard<std::mutex> lock(mutex_);
  goal_enabled_ = true;
  goal_ = goal;
  ++goal_revision_;
}

void SimulationSession::clearDroneGoal() {
  std::lock_guard<std::mutex> lock(mutex_);
  goal_enabled_ = false;
  ++goal_revision_;
}

void SimulationSession::setDroneWaypoints(std::vector<WaypointSpec> waypoints) {
  std::lock_guard<std::mutex> lock(mutex_);
  pending_waypoints_ = std::move(waypoints);
  ++waypoint_revision_;
}

void SimulationSession::setSink(std::shared_ptr<SimulationSink> sink) {
  std::lock_guard<std::mutex> lock(mutex_);
  sink_ = std::move(sink);
  sink_started_ = false;
}

std::shared_ptr<SimulationSink> SimulationSession::activeSink() {
  std::shared_ptr<SimulationSink> sink;
  bool attached = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    sink = sink_;
    attached = sink && !sink_started_;
    sink_started_ = true;
  }
  if (attached) {
    sink->onStart(config_, mode_);
  }
  return sink;
}

MotionSample SimulationSession::motionSample() const {
  MotionSample sample;
  sample.time = sim_time_;
  sample.position = sensorPosition();
  if (mode_ == MotionMode::Circle) {
    sample.imu = motion_->imu();
  } else if (mode_ == MotionMode::Drone) {
    sample.imu = drone_->imu();
    sample.has_drone = true;
    sample.drone_position = drone_->state().position;
    sample.drone_orientation = drone_->state().orientation;
    sample.target = drone_->target();
  } else {
    sample.imu.orientation = config_.lidar.initialOrientation().normalized();
    sample.imu.angular_velocity.setZero();
    sample.imu.linear_acceleration =
        sample.imu.orientation.conjugate() * Eigen::Vector3d(0.0, 0.0, config_.motion.gravity);
  }
  return sample;
}

bool SimulationSession::applyDroneGoal(bool force) {
  bool enabled = false;
  Waypoint goal;
  std::uint64_t revision = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    enabled = goal_enabled_;
    goal = goal_;
    revision = goal_revision_;
  }
  if (!force && revision == applied_goal_revision_) {
    return false;
  }
  applied_goal_revision_ = revision;
  if (!drone_) {
    return false;
  }
  if (enabled) {
    drone_->setGoal(goal);
  } else {
    drone_->clearGoal();
  }
  return true;
}

bool SimulationSession::applyDroneWaypoints() {
  std::vector<WaypointSpec> specs;
  std::uint64_t revision = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    revision = waypoint_revision_;
    if (revision == applied_waypoint_revision_) {
      return false;
    }
    specs = pending_waypoints_;
  }
  applied_waypoint_revision_ = revision;
  if (specs.empty() || !drone_) {
    return false;
  }
  std::vector<Waypoint> mission;
  mission.reserve(specs.size());
  for (const WaypointSpec& spec : specs) {
    Waypoint waypoint;
    waypoint.hold = spec.hold;
    waypoint.position = spec.position;
    waypoint.yaw = degToRad(spec.yaw_deg);
    mission.push_back(waypoint);
  }
  try {
    drone_->setMission(std::move(mission));
  } catch (const std::exception&) {
    return false;
  }
  config_.drone.waypoints = std::move(specs);
  return true;
}

SimulationSession::Snapshot SimulationSession::snapshotFor(std::uint64_t point_revision,
                                                           std::uint64_t line_revision) const {
  std::lock_guard<std::mutex> lock(mutex_);
  Snapshot snap;
  snap.sim_time = published_.sim_time;
  snap.scan_ms = published_.scan_ms;
  snap.valid_points = published_.valid_points;
  snap.scanning = published_.scanning;
  snap.error = published_.error;
  snap.has_target = published_.has_target;
  snap.target = published_.target;
  snap.point_revision = published_.point_revision;
  snap.line_revision = published_.line_revision;
  if (published_.point_revision != point_revision) {
    snap.points = published_.points;
  }
  if (published_.line_revision != line_revision) {
    snap.sensor_lines = published_.sensor_lines;
    snap.path_lines = published_.path_lines;
  }
  return snap;
}

std::uint64_t SimulationSession::pointRevision() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return published_.point_revision;
}

int SimulationSession::validPoints() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return published_.valid_points;
}

void SimulationSession::threadMain() {
  try {
    scan();
    beginScanWindow();
  } catch (const std::exception& e) {
    setError(e.what());
  }

  using Clock = std::chrono::steady_clock;
  double next_scan = 1.0 / std::max(scanner_->config().scan_rate, 1e-6);
  auto wall_anchor = Clock::now();
  auto lines_published = wall_anchor;
  double sim_anchor = 0.0;

  while (!stop_) {
    refreshCloudIfDisplayChanged();
    const bool goal_changed = applyDroneGoal();
    const bool waypoints_changed = applyDroneWaypoints();
    if ((goal_changed || waypoints_changed) && !playing_) {
      publishLines();
    }
    if (reset_requested_.exchange(false)) {
      try {
        rebuildMotion();
        sim_time_ = 0.0;
        trail_.clear();
        scans_.clear();
        window_poses_.clear();
        next_scan = 1.0 / std::max(scanner_->config().scan_rate, 1e-6);
        sim_anchor = 0.0;
        wall_anchor = Clock::now();
        scan();
        beginScanWindow();
      } catch (const std::exception& e) {
        setError(e.what());
        playing_ = false;
      }
    }

    if (!playing_) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      wall_anchor = Clock::now();
      sim_anchor = sim_time_;
      continue;
    }

    const std::shared_ptr<SimulationSink> sink = activeSink();
    // A sink gets wall-clock timing: 1x, and each motion step sent when it is due.
    const double speed = sink ? 1.0 : std::max(0.05, speed_.load());
    double rate = kStaticRate;
    if (mode_ == MotionMode::Circle) {
      rate = config_.motion.update_rate;
    } else if (mode_ == MotionMode::Drone) {
      rate = config_.drone.update_rate;
    }
    if (!(rate > 0.0)) {
      setError("update_rate must be positive");
      playing_ = false;
      continue;
    }
    const double dt = 1.0 / rate;
    const double scan_period = 1.0 / std::max(scanner_->config().scan_rate, 1e-6);
    const double budget = sink ? dt : std::min(scan_period, 0.04 * speed);

    try {
      double advanced = 0.0;
      while (advanced + 1e-12 < budget && sim_time_ + 1e-12 < next_scan) {
        const double step = std::min(dt, std::min(budget - advanced, next_scan - sim_time_));
        sim_time_ += step;
        advanced += step;
        stepMotion(step);
        recordScanPose();
        if (sink) {
          sink->onMotion(motionSample());
        }
      }
      // A sink makes one motion step per pass; the overlay does not need that rate.
      if (!sink || Clock::now() - lines_published > std::chrono::milliseconds(30)) {
        publishLines();
        lines_published = Clock::now();
      }
      if (sim_time_ + 1e-9 >= next_scan) {
        const TimedPose reference = scan();
        if (sink) {
          sink->onScan(window_start_, reference, returns_);
        }
        beginScanWindow();
        next_scan += scan_period;
      }
    } catch (const std::exception& e) {
      setError(e.what());
      playing_ = false;
      continue;
    }

    const double wall_due = (sim_time_ - sim_anchor) / speed;
    const auto deadline =
        wall_anchor + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(wall_due));
    while (!stop_ && !reset_requested_ && playing_ && Clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }
}

void SimulationSession::rebuildMotion() {
  if (mode_ == MotionMode::Circle) {
    const MotionSimulator::Config motion_config = config_.motion.simulatorConfig();
    motion_ = std::make_unique<MotionSimulator>(motion_config);
    circle_ = std::make_unique<CircularTrajectory>(motion_config.trajectory);
    drone_.reset();
  } else if (mode_ == MotionMode::Drone) {
    drone_ = std::make_unique<DroneSimulator>(config_.drone.simulatorConfig());
    motion_.reset();
    circle_.reset();
    applyDroneGoal(true);
  }
}

void SimulationSession::stepMotion(double dt) {
  if (mode_ == MotionMode::Circle) {
    motion_->step(sim_time_, dt);
  } else if (mode_ == MotionMode::Drone) {
    drone_->step(sim_time_, dt);
  }
  rememberTrail(sensorPosition());
}

void SimulationSession::beginScanWindow() {
  window_start_ = sim_time_;
  window_poses_.clear();
  recordScanPose();
}

void SimulationSession::recordScanPose() {
  TimedPose sample;
  sample.time = sim_time_ - window_start_;
  sample.position = sensorPosition();
  sample.orientation = sensorOrientation().normalized();
  if (!window_poses_.empty() && sample.time <= window_poses_.back().time + 1e-12) {
    window_poses_.back() = sample;
    return;
  }
  window_poses_.push_back(sample);
}

void SimulationSession::rememberTrail(const Eigen::Vector3d& position) {
  if (!trail_.empty() && (trail_.back() - position).norm() < 0.05) {
    return;
  }
  trail_.push_back(position);
  if (trail_.size() > 8000) {
    trail_.erase(trail_.begin(), trail_.begin() + 2000);
  }
}

Eigen::Vector3d SimulationSession::sensorPosition() const {
  if (mode_ == MotionMode::Circle) {
    return motion_->state().position;
  }
  if (mode_ == MotionMode::Drone) {
    return drone_->state().position;
  }
  return config_.lidar.initial_position;
}

Eigen::Quaterniond SimulationSession::sensorOrientation() const {
  if (mode_ == MotionMode::Circle) {
    return motion_->imu().orientation;
  }
  if (mode_ == MotionMode::Drone) {
    return drone_->imu().orientation;
  }
  return config_.lidar.initialOrientation();
}

void SimulationSession::storeScan(const Eigen::Vector3d& position,
                                  const Eigen::Quaterniond& orientation) {
  StoredScan stored;
  stored.time = sim_time_;
  stored.xyz.reserve(returns_.size() * 3);
  stored.values.reserve(returns_.size() * color_fields_.size());
  const Eigen::Matrix3d rotation = orientation.toRotationMatrix();
  for (const LidarReturn& hit : returns_) {
    if (!hit.valid) {
      continue;
    }
    const Eigen::Vector3d world = rotation * hit.point + position;
    const float z = static_cast<float>(world.z());
    if (!z_ready_) {
      z_min_ = z;
      z_max_ = z;
      z_ready_ = true;
    } else {
      z_min_ = std::min(z_min_, z);
      z_max_ = std::max(z_max_, z);
    }
    stored.xyz.push_back(static_cast<float>(world.x()));
    stored.xyz.push_back(static_cast<float>(world.y()));
    stored.xyz.push_back(z);
    const double rho = hit.surface_reflectivity;
    for (const PointColorField& field : color_fields_) {
      float value = 0.0f;
      switch (field.kind) {
        case PointColorField::Kind::Distance:
          value = hit.distance;
          break;
        case PointColorField::Kind::Azimuth:
          value = hit.azimuth;
          break;
        case PointColorField::Kind::Time:
          value = static_cast<float>(hit.time);
          break;
        case PointColorField::Kind::Ring:
          value = static_cast<float>(hit.ring);
          break;
        case PointColorField::Kind::Signal:
          value = static_cast<float>(
              channelValue(config_.lidar.signal, rho, hit.distance, true));
          break;
        case PointColorField::Kind::Reflectivity:
          value = static_cast<float>(
              channelValue(config_.lidar.reflectivity, rho, hit.distance, false));
          break;
      }
      stored.values.push_back(value);
    }
  }
  scans_.push_back(std::move(stored));
}

void SimulationSession::composePoints(std::vector<float>& points, int& count) {
  const double decay = std::max(0.0, point_decay_.load());
  const double now = sim_time_;
  if (decay <= 0.0) {
    while (scans_.size() > 1) {
      scans_.pop_front();
    }
  } else {
    while (!scans_.empty() && now - scans_.front().time >= decay) {
      scans_.pop_front();
    }
  }

  count = 0;
  for (const StoredScan& scan : scans_) {
    count += static_cast<int>(scan.xyz.size() / 3);
  }
  const int choice = color_choice_.load();
  const int field_index = choice - 2;
  const bool by_field = field_index >= 0 && field_index < static_cast<int>(color_fields_.size());
  const int field_count = static_cast<int>(color_fields_.size());
  // Blue is the smallest value kept on screen, red the largest. The model's storage range is not
  // the color scale: an Ouster reflectivity of 561 would otherwise sit next to a maximum of 65535.
  float value_min = 0.0f;
  float value_max = 0.0f;
  bool value_ready = false;
  auto fieldValue = [&](const StoredScan& scan, int point) {
    const std::size_t value_index = static_cast<std::size_t>(point * field_count + field_index);
    return value_index < scan.values.size() ? scan.values[value_index] : 0.0f;
  };
  if (by_field) {
    for (const StoredScan& scan : scans_) {
      const int points_in_scan = static_cast<int>(scan.xyz.size() / 3);
      for (int point = 0; point < points_in_scan; ++point) {
        const float value = fieldValue(scan, point);
        if (!value_ready) {
          value_min = value;
          value_max = value;
          value_ready = true;
        } else {
          value_min = std::min(value_min, value);
          value_max = std::max(value_max, value);
        }
      }
    }
  }
  points.clear();
  points.reserve(static_cast<std::size_t>(count) * 9);
  for (const StoredScan& scan : scans_) {
    float fade = 1.0f;
    if (decay > 0.0) {
      const double age = std::max(0.0, now - scan.time);
      fade = static_cast<float>(std::clamp(1.0 - age / decay, 0.0, 1.0));
    }
    const int points_in_scan = static_cast<int>(scan.xyz.size() / 3);
    for (int point = 0; point < points_in_scan; ++point) {
      const std::size_t i = static_cast<std::size_t>(point) * 3;
      float red = 1.0f;
      float green = 1.0f;
      float blue = 1.0f;
      if (choice == 1) {
        red = 0.92f * fade;
        green = 0.93f * fade;
        blue = 0.95f * fade;
      } else if (by_field) {
        heightColor(fieldValue(scan, point), value_ready, value_min, value_max, fade, red, green,
                    blue);
      } else {
        heightColor(scan.xyz[i + 2], z_ready_, z_min_, z_max_, fade, red, green, blue);
      }
      points.push_back(scan.xyz[i]);
      points.push_back(scan.xyz[i + 1]);
      points.push_back(scan.xyz[i + 2]);
      points.push_back(0.0f);
      points.push_back(0.0f);
      points.push_back(1.0f);
      points.push_back(red);
      points.push_back(green);
      points.push_back(blue);
    }
  }
  applied_decay_ = decay;
  applied_color_ = choice;
}

void SimulationSession::refreshCloudIfDisplayChanged() {
  const double decay = std::max(0.0, point_decay_.load());
  const int color = color_choice_.load();
  if (scans_.empty() ||
      (std::abs(decay - applied_decay_) <= 1e-9 && color == applied_color_)) {
    return;
  }
  std::vector<float> points;
  int count = 0;
  composePoints(points, count);
  std::lock_guard<std::mutex> lock(mutex_);
  published_.points.swap(points);
  published_.valid_points = count;
  ++published_.point_revision;
}

void SimulationSession::ensureGpu() {
  if (mesh_ && !gpu_) {
    gpu_ = std::make_unique<GpuMeshScanner>(*mesh_, static_cast<float>(config_.lidar.default_reflectivity));
  } else if (gpu_) {
    gpu_->setDefaultReflectivity(static_cast<float>(config_.lidar.default_reflectivity));
  }
}

TimedPose SimulationSession::scan() {
  const auto started = std::chrono::steady_clock::now();
  const Eigen::Vector3d position = sensorPosition();
  const Eigen::Quaterniond orientation = sensorOrientation().normalized();
  // The cloud is drawn with the pose from the start of the revolution. With skew enabled, points
  // stay in their firing frames, so that placement shows the smear. disable_skew casts every
  // beam from that same start pose.
  Eigen::Vector3d cloud_position = position;
  Eigen::Quaterniond cloud_orientation = orientation;
  if (mesh_) {
    ensureGpu();
    if (window_poses_.size() >= 2) {
      gpu_->scan(*scanner_, window_poses_, returns_);
    } else {
      gpu_->scan(*scanner_, position, orientation, returns_);
    }
  } else if (window_poses_.size() >= 2) {
    scanner_->scan(*world_, window_poses_, returns_);
  } else {
    scanner_->scan(*world_, position, orientation, returns_);
  }
  if (window_poses_.size() >= 2) {
    cloud_position = window_poses_.front().position;
    cloud_orientation = window_poses_.front().orientation.normalized();
  }
  const double scan_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();

  storeScan(cloud_position, cloud_orientation);
  std::vector<float> points;
  int count = 0;
  composePoints(points, count);
  rememberTrail(position);
  std::vector<float> sensor_lines = makeSensorLines(position, orientation);
  std::vector<float> path_lines = makePathLines(position);

  {
    std::lock_guard<std::mutex> lock(mutex_);
    published_.points.swap(points);
    published_.sensor_lines.swap(sensor_lines);
    published_.path_lines.swap(path_lines);
    published_.sim_time = sim_time_;
    published_.scan_ms = scan_ms;
    published_.valid_points = count;
    published_.scanning = false;
    published_.error.clear();
    published_.has_target = drone_ != nullptr;
    if (drone_) {
      published_.target = drone_->target();
    }
    ++published_.point_revision;
    ++published_.line_revision;
  }
  TimedPose reference;
  reference.position = cloud_position;
  reference.orientation = cloud_orientation;
  return reference;
}

void SimulationSession::publishLines() {
  const Eigen::Vector3d position = sensorPosition();
  const Eigen::Quaterniond orientation = sensorOrientation();
  std::vector<float> sensor_lines = makeSensorLines(position, orientation);
  std::vector<float> path_lines = makePathLines(position);
  std::lock_guard<std::mutex> lock(mutex_);
  published_.sensor_lines.swap(sensor_lines);
  published_.path_lines.swap(path_lines);
  published_.sim_time = sim_time_;
  published_.scanning = false;
  published_.has_target = drone_ != nullptr;
  if (drone_) {
    published_.target = drone_->target();
  }
  ++published_.line_revision;
}

void SimulationSession::setError(const std::string& message) {
  std::lock_guard<std::mutex> lock(mutex_);
  published_.error = message;
  published_.scanning = false;
}

std::vector<float> SimulationSession::makeSensorLines(
    const Eigen::Vector3d& position, const Eigen::Quaterniond& orientation) const {
  std::vector<float> lines;
  const Eigen::Matrix3d rotation = orientation.normalized().toRotationMatrix();
  const double hx = 0.35;
  const double hy = 0.22;
  const double hz = 0.12;
  Eigen::Vector3d corners[8];
  int index = 0;
  for (double x : {-hx, hx}) {
    for (double y : {-hy, hy}) {
      for (double z : {-hz, hz}) {
        corners[index++] = position + rotation * Eigen::Vector3d(x, y, z);
      }
    }
  }
  const int edges[12][2] = {{0, 1}, {0, 2}, {0, 4}, {1, 3}, {1, 5}, {2, 3},
                            {2, 6}, {3, 7}, {4, 5}, {4, 6}, {5, 7}, {6, 7}};
  for (const auto& edge : edges) {
    addLine(lines, corners[edge[0]], corners[edge[1]], 0.82f, 0.86f, 0.90f);
  }
  addLine(lines, position, position + rotation.col(0) * 1.15, 0.90f, 0.25f, 0.22f);
  addLine(lines, position, position + rotation.col(1) * 1.15, 0.25f, 0.78f, 0.32f);
  addLine(lines, position, position + rotation.col(2) * 1.15, 0.28f, 0.52f, 0.95f);
  return lines;
}

std::vector<float> SimulationSession::makePathLines(const Eigen::Vector3d& position) const {
  std::vector<float> lines;
  for (std::size_t i = 1; i < trail_.size(); ++i) {
    addLine(lines, trail_[i - 1], trail_[i], 0.95f, 0.78f, 0.20f);
  }
  const double radius = config_.motion.trajectory_radius;
  const double linear_speed = config_.motion.trajectory_linear_speed;
  if (circle_ && std::abs(linear_speed) > 1e-6 && std::abs(radius) > 1e-9) {
    const double period = 2.0 * M_PI * std::abs(radius / linear_speed);
    Eigen::Vector3d previous = circle_->position(0.0);
    for (int i = 1; i <= 96; ++i) {
      const Eigen::Vector3d point = circle_->position(period * i / 96.0);
      addLine(lines, previous, point, 0.35f, 0.68f, 0.95f);
      previous = point;
    }
  }
  if (drone_) {
    const Waypoint& target = drone_->target();
    const int active = drone_->missionIndex();
    for (int i = 0; i < static_cast<int>(config_.drone.waypoints.size()); ++i) {
      const WaypointSpec& waypoint = config_.drone.waypoints[static_cast<std::size_t>(i)];
      if (i > 0) {
        addLine(lines, config_.drone.waypoints[static_cast<std::size_t>(i - 1)].position,
                waypoint.position, 0.72f, 0.62f, 0.48f);
      }
      const bool current = !drone_->hasGoal() && i == active;
      if (current) {
        addCross(lines, waypoint.position, 0.45, 1.0f, 0.86f, 0.25f);
      } else {
        addCross(lines, waypoint.position, 0.28, 0.95f, 0.55f, 0.28f);
      }
    }
    if (drone_->hasGoal()) {
      const Eigen::Vector3d heading(std::cos(target.yaw), std::sin(target.yaw), 0.0);
      addCross(lines, target.position, 0.75, 0.30f, 0.90f, 0.95f);
      addLine(lines, target.position, target.position + 1.5 * heading, 0.30f, 0.90f, 0.95f);
    }
    addLine(lines, position, target.position, 0.95f, 0.45f, 0.35f);
  }
  return lines;
}

}  // namespace lidar_sim
