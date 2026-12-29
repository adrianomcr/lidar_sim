#ifndef LIDAR_SIM_VIEWER_MAIN_WINDOW_H
#define LIDAR_SIM_VIEWER_MAIN_WINDOW_H

#include <cstdint>
#include <memory>
#include <string>

#include <Eigen/Core>

#include <QImage>
#include <QMainWindow>
#include <QString>

#include "lidar_sim/sim_config.h"
#include "lidar_sim/triangle_mesh.h"
#include "lidar_sim/world.h"
#include "simulation_session.h"

class QActionGroup;
class QCheckBox;
class QComboBox;
class QDial;
class QDoubleSpinBox;
class QGroupBox;
class QFormLayout;
class QLabel;
class QLineEdit;
class QMenu;
class QPushButton;
class QSlider;
class QToolButton;
class QSpinBox;
class QTableWidget;
class QTimer;

namespace lidar_sim {

class SceneView;

/// Desktop front end: edit params.yaml, choose a world file and a LiDAR model, and watch the scan.
class MainWindow : public QMainWindow {
 public:
  explicit MainWindow();
  ~MainWindow() override;

  /// The LiDAR list offers every model file in the folder of `lidar_path`.
  void loadFiles(const QString& world_path, const QString& lidar_path, const QString& params_path);
  /// Selects the motion and applies it.
  void setMotionMode(MotionMode mode);
  /// True when this build can publish on ROS.
  static bool rosAvailable();
  /// Turns on ROS publishing and plays. False when no master could be reached.
  bool startRos();
  std::uint64_t scanRevision() const;
  int validPoints() const;
  QImage grabView();

 private:
  void buildUi();
  QDoubleSpinBox* addDouble(QFormLayout* form, const QString& label, double minimum, double maximum,
                            const QString& suffix);
  QSpinBox* addInt(QFormLayout* form, const QString& label, int minimum, int maximum,
                   const QString& suffix);
  void addVector(QFormLayout* form, const QString& label, QDoubleSpinBox*& x, QDoubleSpinBox*& y,
                 QDoubleSpinBox*& z, double minimum, double maximum, const QString& suffix);
  struct ImuForm {
    QDoubleSpinBox* gyro_noise = nullptr;
    QDoubleSpinBox* accel_noise = nullptr;
    QDoubleSpinBox* gyro_bias[3] = {};
    QDoubleSpinBox* accel_bias[3] = {};
  };
  void addImu(QFormLayout* form, ImuForm& imu);
  void browseWorld();
  void browseLidar();
  void browseParams();
  void fillForm(const SimulationConfig& config);
  void fillModel(const LidarModel& model);
  SimulationConfig readForm() const;
  LidarModel readModel() const;
  MotionMode currentMode() const;
  void validate(const SimulationConfig& config, const LidarModel& model) const;
  void applyScene(const std::shared_ptr<const World>& world,
                  const std::shared_ptr<const TriangleMesh>& mesh);
  /// Reads a YAML world or a PLY or OBJ mesh, applies it and draws it.
  void openScene(const QString& path);
  void reloadWorld();
  /// Lists the model files of `directory` in the LiDAR box, plus `selected` if it is elsewhere.
  void listLidarModels(const QString& directory, const QString& selected);
  /// Selects `path` in the LiDAR box, adding it when it is not listed. Does not load it.
  void selectLidarPath(const QString& path);
  QString lidarPath() const;
  void loadLidar();
  void saveLidarAs();
  void loadParams();
  void saveParams();
  void play();
  void pause();
  void frameView();
  void onTick();
  void markDirty();
  /// An asterisk on Apply while the form differs from the running view.
  void showApplyPending(bool pending);
  /// Height, Flat, then the fields `model` publishes.
  void rebuildColorMenu(const LidarModel& model);
  void setWaypoints(const std::vector<WaypointSpec>& waypoints);
  /// Sends the table to the running drone and redraws the 3D handles.
  void pushWaypoints();
  void refreshWaypointHandles();
  /// Inserts a waypoint at `row`, shifting the later ones down. `row == count` appends.
  void insertWaypoint(int row);
  /// Live drone goal: x, y, z sliders and a yaw dial. Not part of the parameter file.
  QGroupBox* buildGoalBox(QWidget* parent);
  void setGoalEnabled(bool enabled);
  /// Puts `position` and `yaw_deg` in the goal knobs without sending them.
  void showGoal(const Eigen::Vector3d& position, double yaw_deg);
  /// A goal from outside the window (the drone_goal topic): checks the box and sends it.
  void takeGoal(const Waypoint& goal);
  void sendGoal();
  /// "ROS" box of a build with ROS: publish the simulation as the node lidar_sim_viewer.
  QGroupBox* buildRosBox(QWidget* parent);
  /// Returns false, unchecking the box, when no master answers and none could be started.
  bool setRosPublishing(bool enabled);
  /// Fits the slider ranges to the world bounds.
  void setGoalRanges();

  SceneView* view_ = nullptr;
  QTimer* timer_ = nullptr;
  QLineEdit* world_path_ = nullptr;
  QComboBox* lidar_model_ = nullptr;  ///< Item data is the model file path.
  QLineEdit* params_path_ = nullptr;
  QComboBox* motion_mode_ = nullptr;
  QToolButton* apply_button_ = nullptr;
  QToolButton* play_button_ = nullptr;
  QToolButton* pause_button_ = nullptr;
  QMenu* color_menu_ = nullptr;
  QActionGroup* color_group_ = nullptr;
  QComboBox* speed_ = nullptr;
  QSlider* point_size_ = nullptr;
  QDoubleSpinBox* point_decay_ = nullptr;
  QTableWidget* waypoints_ = nullptr;

  QDoubleSpinBox* scan_rate_ = nullptr;
  QSpinBox* azimuth_steps_ = nullptr;
  QSpinBox* num_rings_ = nullptr;
  QDoubleSpinBox* min_elevation_ = nullptr;
  QDoubleSpinBox* max_elevation_ = nullptr;
  QLabel* beam_layout_ = nullptr;
  QDoubleSpinBox* min_range_ = nullptr;
  QDoubleSpinBox* max_range_ = nullptr;
  QDoubleSpinBox* range_noise_ = nullptr;
  QCheckBox* counterclockwise_ = nullptr;
  QDoubleSpinBox* azimuth_offset_ = nullptr;
  QCheckBox* disable_skew_ = nullptr;
  QDoubleSpinBox* intensity_ = nullptr;
  QDoubleSpinBox* default_reflectivity_ = nullptr;
  QSpinBox* num_threads_ = nullptr;
  QDoubleSpinBox* lidar_x_ = nullptr;
  QDoubleSpinBox* lidar_y_ = nullptr;
  QDoubleSpinBox* lidar_z_ = nullptr;
  QDoubleSpinBox* lidar_roll_ = nullptr;
  QDoubleSpinBox* lidar_pitch_ = nullptr;
  QDoubleSpinBox* lidar_yaw_ = nullptr;

  QDoubleSpinBox* motion_rate_ = nullptr;
  QDoubleSpinBox* motion_gravity_ = nullptr;
  QDoubleSpinBox* start_delay_ = nullptr;
  QDoubleSpinBox* motion_x_ = nullptr;
  QDoubleSpinBox* motion_y_ = nullptr;
  QDoubleSpinBox* motion_z_ = nullptr;
  QDoubleSpinBox* motion_roll_ = nullptr;
  QDoubleSpinBox* motion_pitch_ = nullptr;
  QDoubleSpinBox* motion_yaw_ = nullptr;
  QDoubleSpinBox* motion_mount_roll_ = nullptr;
  QDoubleSpinBox* motion_mount_pitch_ = nullptr;
  QDoubleSpinBox* motion_mount_yaw_ = nullptr;
  QDoubleSpinBox* circle_x_ = nullptr;
  QDoubleSpinBox* circle_y_ = nullptr;
  QDoubleSpinBox* circle_z_ = nullptr;
  QDoubleSpinBox* circle_radius_ = nullptr;
  QDoubleSpinBox* circle_linear_speed_ = nullptr;
  QDoubleSpinBox* circle_normal_x_ = nullptr;
  QDoubleSpinBox* circle_normal_y_ = nullptr;
  QDoubleSpinBox* circle_normal_z_ = nullptr;
  QDoubleSpinBox* position_gain_ = nullptr;
  QDoubleSpinBox* velocity_gain_ = nullptr;
  ImuForm motion_imu_;

  QDoubleSpinBox* drone_rate_ = nullptr;
  QDoubleSpinBox* drone_gravity_ = nullptr;
  QDoubleSpinBox* drag_ = nullptr;
  QDoubleSpinBox* hover_ = nullptr;
  QDoubleSpinBox* min_altitude_ = nullptr;
  QDoubleSpinBox* drone_x_ = nullptr;
  QDoubleSpinBox* drone_y_ = nullptr;
  QDoubleSpinBox* drone_z_ = nullptr;
  QDoubleSpinBox* drone_roll_ = nullptr;
  QDoubleSpinBox* drone_pitch_ = nullptr;
  QDoubleSpinBox* drone_yaw_ = nullptr;
  QDoubleSpinBox* drone_mount_roll_ = nullptr;
  QDoubleSpinBox* drone_mount_pitch_ = nullptr;
  QDoubleSpinBox* drone_mount_yaw_ = nullptr;
  QDoubleSpinBox* cruise_speed_ = nullptr;
  QDoubleSpinBox* distance_gain_ = nullptr;
  QDoubleSpinBox* drone_velocity_gain_ = nullptr;
  QDoubleSpinBox* attitude_gain_ = nullptr;
  QDoubleSpinBox* max_thrust_ = nullptr;
  QDoubleSpinBox* max_yaw_rate_ = nullptr;
  QDoubleSpinBox* arrival_distance_ = nullptr;
  ImuForm drone_imu_;

  QCheckBox* goal_enabled_ = nullptr;
  QDoubleSpinBox* goal_position_[3] = {};
  QSlider* goal_slider_[3] = {};
  QDoubleSpinBox* goal_yaw_ = nullptr;
  QDial* goal_dial_ = nullptr;

  QCheckBox* ros_publish_ = nullptr;
  QLabel* ros_status_ = nullptr;
  std::shared_ptr<SimulationSink> ros_bridge_;  ///< Set while publishing on ROS.

  SimulationConfig loaded_config_;
  /// Last applied model. Keeps the name and the beam table, which the form does not edit.
  LidarModel loaded_model_;
  std::shared_ptr<const World> world_;
  std::shared_ptr<const TriangleMesh> mesh_;
  QString scene_unit_ = "objects";
  SimulationSession session_;
  Eigen::Vector3d bounds_min_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d bounds_max_ = Eigen::Vector3d::Ones();
  MotionMode running_mode_ = MotionMode::Circle;
  std::size_t object_count_ = 0;
  std::uint64_t point_revision_ = 0;
  std::uint64_t line_revision_ = 0;
  std::string last_error_;
  bool dirty_ = false;
  bool started_ = false;
  bool shader_reported_ = false;
  bool filling_form_ = false;
};

}  // namespace lidar_sim

#endif  // LIDAR_SIM_VIEWER_MAIN_WINDOW_H
