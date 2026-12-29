#include "main_window.h"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <utility>

#include <QAbstractSpinBox>
#include <QCheckBox>
#include <QComboBox>
#include <QCoreApplication>
#include <QDial>
#include <QDir>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QAction>
#include <QActionGroup>
#include <QDialog>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QProcess>
#include <QPushButton>
#include <QToolButton>
#include <QWidgetAction>
#include <QScrollArea>
#include <QShortcut>
#include <QSignalBlocker>
#include <QSlider>
#include <QSpinBox>
#include <QSplitter>
#include <QStackedWidget>
#include <QStatusBar>
#include <QStyle>
#include <QTableWidget>
#include <QThread>
#include <QTimer>
#include <QToolBar>
#include <QVBoxLayout>
#include <QWheelEvent>

#include "lidar_sim/lidar_scanner.h"
#include "lidar_sim/motion/drone_simulator.h"
#include "lidar_sim/motion/motion_simulator.h"
#include "lidar_sim/world_file.h"
#include "scene_mesh.h"
#include "scene_view.h"
#ifdef LIDAR_SIM_VIEWER_ROS
#include "ros_bridge.h"
#endif

namespace lidar_sim {
namespace {

/// Narrowest a spin box gets when the panel is short of room. Typical values still fit.
int compactSpinWidth(const QAbstractSpinBox& box) {
  return box.fontMetrics().horizontalAdvance(QStringLiteral("-0000.00")) + 24;
}

class DoubleBox : public QDoubleSpinBox {
 public:
  using QDoubleSpinBox::QDoubleSpinBox;

  /// Up to decimals() digits, without trailing zeros: 10, 1.6666667.
  QString textFromValue(double value) const override {
    QString text = locale().toString(value, 'f', decimals());
    text.remove(locale().groupSeparator());
    const QString point(locale().decimalPoint());
    if (text.contains(point)) {
      while (text.endsWith(QLatin1Char('0'))) {
        text.chop(1);
      }
      if (text.endsWith(point)) {
        text.chop(point.size());
      }
    }
    if (text == QStringLiteral("-0")) {
      text = QStringLiteral("0");
    }
    return text;
  }

  QSize minimumSizeHint() const override {
    const QSize hint = QDoubleSpinBox::minimumSizeHint();
    return QSize(std::min(hint.width(), compactSpinWidth(*this)), hint.height());
  }

 protected:
  void wheelEvent(QWheelEvent* event) override {
    if (!hasFocus()) {
      event->ignore();
    } else {
      QDoubleSpinBox::wheelEvent(event);
    }
  }
};

class IntBox : public QSpinBox {
 public:
  using QSpinBox::QSpinBox;

  QSize minimumSizeHint() const override {
    const QSize hint = QSpinBox::minimumSizeHint();
    return QSize(std::min(hint.width(), compactSpinWidth(*this)), hint.height());
  }

 protected:
  void wheelEvent(QWheelEvent* event) override {
    if (!hasFocus()) {
      event->ignore();
    } else {
      QSpinBox::wheelEvent(event);
    }
  }
};

QString numberText(double value) { return QString::number(value, 'g', 10); }

/// Gives a stacked widget the height of its current page, not of its tallest one.
void fitStackToPage(QStackedWidget* stack) {
  for (int i = 0; i < stack->count(); ++i) {
    const QSizePolicy::Policy vertical =
        i == stack->currentIndex() ? QSizePolicy::Preferred : QSizePolicy::Ignored;
    stack->widget(i)->setSizePolicy(QSizePolicy::Preferred, vertical);
  }
  stack->updateGeometry();
}

/// Labels in a column, fields filling the rest of the width.
QFormLayout* makeForm(QWidget* parent) {
  auto* form = new QFormLayout(parent);
  form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
  form->setLabelAlignment(Qt::AlignLeft | Qt::AlignVCenter);
  form->setHorizontalSpacing(8);
  form->setVerticalSpacing(4);
  return form;
}

/// Dial value of a yaw in [-180, 180] deg: the goal dial holds yaw + 180.
int dialFromYaw(double degrees) {
  return static_cast<int>((std::lround(degrees) % 360 + 540) % 360);
}

void showError(QWidget* parent, const std::exception& error) {
  QMessageBox::warning(parent, "lidar_sim", QString::fromStdString(error.what()));
}

}  // namespace

MainWindow::MainWindow() {
  setWindowTitle("lidar_sim");
  buildUi();
  timer_ = new QTimer(this);
  QObject::connect(timer_, &QTimer::timeout, this, [this] { onTick(); });
  timer_->start(33);
  statusBar()->showMessage("Open a world file and a parameter file.");
}

MainWindow::~MainWindow() {
  if (timer_ != nullptr) {
    timer_->stop();
  }
  session_.stop();
  session_.setSink(nullptr);
  ros_bridge_.reset();
#ifdef LIDAR_SIM_VIEWER_ROS
  RosBridge::shutdown();
#endif
}

void MainWindow::buildUi() {
  view_ = new SceneView(this);
  view_->setSpaceHandler([this] {
    if (session_.playing()) {
      pause();
    } else {
      play();
    }
  });

  auto* toolbar = addToolBar("Simulation");
  toolbar->setMovable(false);
  toolbar->setIconSize(QSize(18, 18));
  auto iconButton = [&](QStyle::StandardPixmap icon, const QString& tip) {
    auto* button = new QToolButton(toolbar);
    button->setIcon(style()->standardIcon(icon));
    button->setToolTip(tip);
    button->setAutoRaise(true);
    toolbar->addWidget(button);
    return button;
  };
  apply_button_ = iconButton(QStyle::SP_DialogApplyButton, "Send the form to the running view");
  auto* save_button =
      iconButton(QStyle::SP_DialogSaveButton,
                 "Write the form to the parameter file, then apply it. The LiDAR model is saved "
                 "from LiDAR → Edit model");
  toolbar->addSeparator();
  play_button_ = iconButton(QStyle::SP_MediaPlay,
                            "Play the circle or the drone mission (Space in the 3D view)");
  pause_button_ = iconButton(QStyle::SP_MediaPause, "Pause");
  pause_button_->setEnabled(false);
  auto* reset_button = iconButton(QStyle::SP_BrowserReload, "Restart the running simulation at t = 0");
  auto* fit_button = iconButton(QStyle::SP_TitleBarMaxButton, "Frame the scene (F)");
  toolbar->addSeparator();

  speed_ = new QComboBox(toolbar);
  for (double value : {0.5, 1.0, 2.0, 5.0, 10.0, 20.0}) {
    speed_->addItem(QString::number(value) + "x", value);
  }
  speed_->setCurrentIndex(1);
  speed_->setToolTip("Playback speed");
  toolbar->addWidget(speed_);

  auto* file_menu = menuBar()->addMenu("File");
  file_menu->addAction("Open world...", this, [this] { browseWorld(); });
  file_menu->addAction("Open parameters...", this, [this] { browseParams(); });
  file_menu->addAction("Save", this, [this] { saveParams(); });
  file_menu->addSeparator();
  file_menu->addAction("Quit", this, [this] { close(); });

  auto* view_menu = menuBar()->addMenu("View");
  auto addView = [&](const QString& text, bool checked, auto slot) {
    auto* action = view_menu->addAction(text);
    action->setCheckable(true);
    action->setChecked(checked);
    QObject::connect(action, &QAction::toggled, this, slot);
  };
  addView("World", true, [this](bool on) { view_->setShowWorld(on); });
  addView("Points", true, [this](bool on) { view_->setShowPoints(on); });
  addView("Sensor", true, [this](bool on) { view_->setShowSensor(on); });
  addView("Path", true, [this](bool on) { view_->setShowPath(on); });
  addView("Wireframe", false, [this](bool on) { view_->setWireframe(on); });
  view_menu->addSeparator();
  color_menu_ = view_menu->addMenu("Color");
  color_group_ = new QActionGroup(this);
  color_group_->setExclusive(true);
  QObject::connect(color_group_, &QActionGroup::triggered, this, [this](QAction* action) {
    session_.setPointColor(action->data().toInt());
  });
  rebuildColorMenu(LidarModel{});
  view_menu->addSeparator();

  point_size_ = new QSlider(Qt::Horizontal);
  point_size_->setRange(1, 12);
  point_size_->setValue(3);
  point_size_->setMinimumWidth(120);
  point_size_->setToolTip("Point size");
  point_decay_ = new DoubleBox;
  point_decay_->setRange(0.0, 600.0);
  point_decay_->setDecimals(2);
  point_decay_->setSingleStep(0.5);
  point_decay_->setValue(0.0);
  point_decay_->setSuffix(" s");
  point_decay_->setSpecialValueText("latest");
  point_decay_->setToolTip(
      "How long returns stay on screen, in simulation seconds. 0 (latest) keeps only the newest "
      "scan. Older points fade, then disappear. Pause freezes the cloud.");
  auto* view_controls = new QWidget;
  auto* view_form = new QFormLayout(view_controls);
  view_form->setContentsMargins(8, 4, 8, 4);
  view_form->addRow("Point size", point_size_);
  view_form->addRow("Decay", point_decay_);
  auto* view_action = new QWidgetAction(view_menu);
  view_action->setDefaultWidget(view_controls);
  view_menu->addAction(view_action);

  auto* panel = new QWidget(this);
  auto* panel_layout = new QVBoxLayout(panel);
  panel_layout->setContentsMargins(8, 8, 8, 8);

  auto* files = new QGroupBox("Scene", panel);
  auto* files_form = makeForm(files);
  // A field and its Browse button. The field takes the room left, so the button stays visible.
  auto fileRow = [&](const QString& label, QWidget* field, const QString& tip, auto on_browse) {
    auto* row = new QWidget(files);
    auto* layout = new QHBoxLayout(row);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(4);
    field->setParent(row);
    field->setMinimumWidth(80);
    field->setSizePolicy(QSizePolicy::Ignored, field->sizePolicy().verticalPolicy());
    field->setToolTip(tip);
    auto* button = new QPushButton("Browse", row);
    button->setToolTip(tip);
    layout->addWidget(field, 1);
    layout->addWidget(button);
    files_form->addRow(label, row);
    QObject::connect(button, &QPushButton::clicked, this, on_browse);
  };
  world_path_ = new QLineEdit(files);
  fileRow("World", world_path_, "YAML world of primitives (CPU), or a PLY or OBJ triangle mesh (GPU)",
          [this] { browseWorld(); });
  params_path_ = new QLineEdit(files);
  fileRow("Params", params_path_, "Parameter file, as loaded by the launch file",
          [this] { browseParams(); });
  lidar_model_ = new QComboBox(files);
  lidar_model_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  lidar_model_->setMinimumContentsLength(8);
  lidar_model_->setToolTip("LiDAR model. LiDAR → Open model picks a file from anywhere.");
  files_form->addRow("LiDAR", lidar_model_);
  QObject::connect(lidar_model_, qOverload<int>(&QComboBox::currentIndexChanged), this,
                   [this](int) { loadLidar(); });
  panel_layout->addWidget(files);

  auto* model_dialog = new QDialog(this);
  model_dialog->setWindowTitle("LiDAR model");
  auto* model_layout = new QVBoxLayout(model_dialog);
  auto* model_box = new QGroupBox("LiDAR model", model_dialog);
  auto* model_form = makeForm(model_box);
  scan_rate_ = addDouble(model_form, "Scan rate", 0.1, 100.0, " Hz");
  azimuth_steps_ = addInt(model_form, "Azimuth steps", 1, 20000, "");
  num_rings_ = addInt(model_form, "Rings", 1, 1024, "");
  min_elevation_ = addDouble(model_form, "Min elevation", -90.0, 90.0, " deg");
  max_elevation_ = addDouble(model_form, "Max elevation", -90.0, 90.0, " deg");
  beam_layout_ = new QLabel(model_box);
  beam_layout_->setWordWrap(true);
  model_form->addRow("Beams", beam_layout_);
  min_range_ = addDouble(model_form, "Min range", 0.0, 10000.0, " m");
  max_range_ = addDouble(model_form, "Max range", 0.1, 10000.0, " m");
  range_noise_ = addDouble(model_form, "Range noise", 0.0, 100.0, " m");
  range_noise_->setSingleStep(0.01);
  azimuth_offset_ = addDouble(model_form, "Azimuth offset", -360.0, 360.0, " deg");
  azimuth_offset_->setSingleStep(1.0);
  azimuth_offset_->setToolTip("Azimuth of the first firing. 0 is +x (forward), 180 is -x (the back).");
  counterclockwise_ = new QCheckBox("Counterclockwise", model_box);
  counterclockwise_->setToolTip(
      "Spin seen from above. Unchecked is clockwise, a negative rotation about +z.");
  model_form->addRow(counterclockwise_);
  QObject::connect(counterclockwise_, &QCheckBox::toggled, this, [this](bool) { markDirty(); });
  auto* save_model = new QPushButton("Save model as...", model_box);
  save_model->setToolTip("Write these fields to a new LiDAR model file and select it");
  model_form->addRow(save_model);
  QObject::connect(save_model, &QPushButton::clicked, this, [this] { saveLidarAs(); });
  model_layout->addWidget(model_box);
  auto* model_close = new QPushButton("Close", model_dialog);
  QObject::connect(model_close, &QPushButton::clicked, model_dialog, &QDialog::hide);
  model_layout->addWidget(model_close);

  auto* settings_dialog = new QDialog(this);
  settings_dialog->setWindowTitle("Sensor settings");
  auto* settings_layout = new QVBoxLayout(settings_dialog);
  auto* lidar_box = new QGroupBox("Sensor", settings_dialog);
  auto* lidar_form = makeForm(lidar_box);
  disable_skew_ = new QCheckBox("Disable skew", lidar_box);
  disable_skew_->setToolTip(
      "Cast every beam from the pose at the start of the revolution. The scan still waits until "
      "the period ends.");
  lidar_form->addRow(disable_skew_);
  QObject::connect(disable_skew_, &QCheckBox::toggled, this, [this](bool) { markDirty(); });
  intensity_ = addDouble(lidar_form, "Intensity", 0.0, 255.0, "");
  intensity_->setToolTip(
      "Constant intensity field, used only when the LiDAR model defines neither signal nor "
      "reflectivity.");
  default_reflectivity_ = addDouble(lidar_form, "Mesh reflectivity", 0.0, 100.0, "");
  default_reflectivity_->setSingleStep(0.05);
  default_reflectivity_->setToolTip(
      "Reflectivity ρ of a mesh triangle that has no texture, face color, vertex color, or "
      "material color. 1 is a 100% Lambertian target. Above 1 is a retroreflector.");
  num_threads_ = addInt(lidar_form, "Threads", 1, 256, "");
  addVector(lidar_form, "Initial position", lidar_x_, lidar_y_, lidar_z_, -10000.0, 10000.0, " m");
  addVector(lidar_form, "Initial rpy", lidar_roll_, lidar_pitch_, lidar_yaw_, -360.0, 360.0,
            " deg");
  settings_layout->addWidget(lidar_box);
  auto* settings_close = new QPushButton("Close", settings_dialog);
  QObject::connect(settings_close, &QPushButton::clicked, settings_dialog, &QDialog::hide);
  settings_layout->addWidget(settings_close);

  auto* lidar_menu = menuBar()->addMenu("LiDAR");
  lidar_menu->addAction("Open model...", this, [this] { browseLidar(); });
  lidar_menu->addAction("Edit model...", this, [model_dialog] {
    model_dialog->show();
    model_dialog->raise();
  });
  lidar_menu->addAction("Sensor settings...", this, [settings_dialog] {
    settings_dialog->show();
    settings_dialog->raise();
  });

  if (rosAvailable()) {
    panel_layout->addWidget(buildRosBox(panel));
  }

  motion_mode_ = new QComboBox(panel);
  motion_mode_->addItem("Static pose", static_cast<int>(MotionMode::Static));
  motion_mode_->addItem("Circle", static_cast<int>(MotionMode::Circle));
  motion_mode_->addItem("Drone", static_cast<int>(MotionMode::Drone));
  motion_mode_->setCurrentIndex(1);
  auto* mode_row = new QHBoxLayout();
  mode_row->addWidget(new QLabel("Motion", panel));
  mode_row->addWidget(motion_mode_, 1);
  panel_layout->addLayout(mode_row);

  auto* stack = new QStackedWidget(panel);
  auto* static_page = new QLabel(
      "The sensor stays at the pose in LiDAR → Sensor settings. Play repeats the scan. Circle and "
      "Drone use their own initial pose and move the sensor when you press Play.",
      stack);
  static_page->setWordWrap(true);
  static_page->setAlignment(Qt::AlignTop);
  stack->addWidget(static_page);

  auto* circle_page = new QWidget(stack);
  auto* circle_layout = new QVBoxLayout(circle_page);
  circle_layout->setContentsMargins(0, 0, 0, 0);
  auto* circle_box = new QGroupBox("Circle", circle_page);
  circle_layout->addWidget(circle_box);
  auto* circle_form = makeForm(circle_box);
  motion_rate_ = addDouble(circle_form, "Update rate", 1.0, 1000.0, " Hz");
  motion_gravity_ = addDouble(circle_form, "Gravity", 0.0, 50.0, " m/s²");
  start_delay_ = addDouble(circle_form, "Start delay", 0.0, 10000.0, " s");
  addVector(circle_form, "Initial position", motion_x_, motion_y_, motion_z_, -10000.0, 10000.0,
            " m");
  addVector(circle_form, "Initial rpy", motion_roll_, motion_pitch_, motion_yaw_, -360.0, 360.0,
            " deg");
  addVector(circle_form, "LiDAR mount rpy", motion_mount_roll_, motion_mount_pitch_,
            motion_mount_yaw_, -360.0, 360.0, " deg");
  addImu(circle_form, motion_imu_);
  addVector(circle_form, "Circle center", circle_x_, circle_y_, circle_z_, -10000.0, 10000.0, " m");
  circle_radius_ = addDouble(circle_form, "Radius", 0.0, 10000.0, " m");
  circle_linear_speed_ = addDouble(circle_form, "Linear speed", -500.0, 500.0, " m/s");
  circle_linear_speed_->setToolTip(
      "Tangential speed. Angular speed is this value divided by the radius, right-handed about "
      "the normal.");
  addVector(circle_form, "Normal", circle_normal_x_, circle_normal_y_, circle_normal_z_, -100.0,
            100.0, "");
  circle_normal_x_->setToolTip("Plane normal x. [0, 0, 1] is a circle parallel to xy.");
  circle_normal_y_->setToolTip("Plane normal y. [0, 0, 1] is a circle parallel to xy.");
  circle_normal_z_->setToolTip("Plane normal z. [0, 0, 1] is a circle parallel to xy.");
  position_gain_ = addDouble(circle_form, "Position gain", 0.0, 100.0, " 1/s");
  velocity_gain_ = addDouble(circle_form, "Velocity gain", 0.0, 100.0, " 1/s");
  stack->addWidget(circle_page);

  auto* drone_page = new QWidget(stack);
  auto* drone_layout = new QVBoxLayout(drone_page);
  drone_layout->setContentsMargins(0, 0, 0, 0);
  drone_layout->addWidget(buildGoalBox(drone_page));
  auto* drone_box = new QGroupBox("Drone", drone_page);
  auto* drone_form = makeForm(drone_box);
  drone_rate_ = addDouble(drone_form, "Update rate", 1.0, 1000.0, " Hz");
  drone_gravity_ = addDouble(drone_form, "Gravity", 0.0, 50.0, " m/s²");
  drag_ = addDouble(drone_form, "Drag coefficient", 0.0, 100.0, " 1/s");
  hover_ = addDouble(drone_form, "Hover duration", 0.0, 10000.0, " s");
  min_altitude_ = addDouble(drone_form, "Min attitude altitude", -1000.0, 10000.0, " m");
  min_altitude_->setToolTip(
      "Take-off: after the hover the drone climbs straight up to this altitude, once. Skipped "
      "when the target is lower.");
  addVector(drone_form, "Initial position", drone_x_, drone_y_, drone_z_, -10000.0, 10000.0, " m");
  addVector(drone_form, "Initial rpy", drone_roll_, drone_pitch_, drone_yaw_, -360.0, 360.0,
            " deg");
  addVector(drone_form, "LiDAR mount rpy", drone_mount_roll_, drone_mount_pitch_, drone_mount_yaw_,
            -360.0, 360.0, " deg");
  addImu(drone_form, drone_imu_);
  cruise_speed_ = addDouble(drone_form, "Cruise speed", 0.0, 100.0, " m/s");
  distance_gain_ = addDouble(drone_form, "Distance gain", 0.0, 100.0, " 1/m");
  drone_velocity_gain_ = addDouble(drone_form, "Velocity gain", 0.0, 100.0, " 1/s");
  attitude_gain_ = addDouble(drone_form, "Attitude gain", 0.0, 100.0, " 1/s");
  max_thrust_ = addDouble(drone_form, "Max thrust / weight", 0.1, 10.0, "");
  max_yaw_rate_ = addDouble(drone_form, "Max yaw rate", 0.0, 20.0, " rad/s");
  arrival_distance_ = addDouble(drone_form, "Arrival distance", 0.05, 50.0, " m");
  arrival_distance_->setSingleStep(0.05);
  arrival_distance_->setToolTip(
      "The drone has reached a waypoint inside this distance. It then waits for that waypoint's "
      "hold before flying to the next.");
  drone_layout->addWidget(drone_box);

  auto* waypoint_box = new QGroupBox("Waypoints", drone_page);
  waypoint_box->setToolTip(
      "The drone flies to each waypoint in order. Hold is how long it stays after it arrives. "
      "Hold Shift and drag the frame axes or the ring. A plain left drag orbits.");
  auto* waypoint_layout = new QVBoxLayout(waypoint_box);
  waypoints_ = new QTableWidget(0, 5, waypoint_box);
  waypoints_->setHorizontalHeaderLabels({"Hold [s]", "X [m]", "Y [m]", "Z [m]", "Yaw [deg]"});
  waypoints_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
  waypoints_->verticalHeader()->setVisible(false);
  waypoints_->verticalHeader()->setDefaultSectionSize(waypoints_->fontMetrics().height() + 8);
  waypoints_->setSelectionBehavior(QAbstractItemView::SelectRows);
  waypoints_->setMinimumHeight(160);
  waypoint_layout->addWidget(waypoints_);
  auto* waypoint_buttons = new QHBoxLayout();
  auto* add_waypoint = new QPushButton("Add", waypoint_box);
  auto* insert_waypoint = new QPushButton("Insert", waypoint_box);
  auto* remove_waypoint = new QPushButton("Remove", waypoint_box);
  add_waypoint->setToolTip("Append a waypoint after the last one");
  insert_waypoint->setToolTip("Insert a waypoint at the selected row, before that waypoint");
  remove_waypoint->setToolTip("Remove the selected waypoint, or the last one");
  waypoint_buttons->addWidget(add_waypoint);
  waypoint_buttons->addWidget(insert_waypoint);
  waypoint_buttons->addWidget(remove_waypoint);
  waypoint_layout->addLayout(waypoint_buttons);
  drone_layout->addWidget(waypoint_box);
  stack->addWidget(drone_page);
  stack->setCurrentIndex(1);
  fitStackToPage(stack);
  panel_layout->addWidget(stack);
  panel_layout->addStretch(1);

  auto* scroll = new QScrollArea(this);
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  scroll->setWidget(panel);
  // Never narrower than the panel content, so no field or button is cut off on the right.
  const int scrollbar = scroll->style()->pixelMetric(QStyle::PM_ScrollBarExtent, nullptr, scroll);
  scroll->setMinimumWidth(panel->minimumSizeHint().width() + scrollbar);

  auto* splitter = new QSplitter(this);
  splitter->addWidget(scroll);
  splitter->addWidget(view_);
  splitter->setChildrenCollapsible(false);
  splitter->setStretchFactor(0, 0);
  splitter->setStretchFactor(1, 1);
  splitter->setSizes({std::max(panel->sizeHint().width() + scrollbar, 400), 900});
  setCentralWidget(splitter);

  QObject::connect(apply_button_, &QToolButton::clicked, this, [this] {
    try {
      applyScene(world_, mesh_);
    } catch (const std::exception& error) {
      showError(this, error);
    }
  });
  QObject::connect(save_button, &QToolButton::clicked, this, [this] { saveParams(); });
  QObject::connect(play_button_, &QToolButton::clicked, this, [this] { play(); });
  QObject::connect(pause_button_, &QToolButton::clicked, this, [this] { pause(); });
  QObject::connect(reset_button, &QToolButton::clicked, this, [this] { session_.resetTime(); });
  QObject::connect(fit_button, &QToolButton::clicked, this, [this] { frameView(); });
  QObject::connect(speed_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this](int) {
    session_.setSpeed(speed_->currentData().toDouble());
  });
  QObject::connect(point_size_, &QSlider::valueChanged, this, [this](int value) {
    view_->setPointSize(static_cast<float>(value));
  });
  QObject::connect(point_decay_, qOverload<double>(&QDoubleSpinBox::valueChanged), this,
                   [this](double value) { session_.setPointDecay(value); });
  QObject::connect(motion_mode_, qOverload<int>(&QComboBox::currentIndexChanged), this,
                   [this, stack](int index) {
                     stack->setCurrentIndex(index);
                     fitStackToPage(stack);
                     refreshWaypointHandles();
                     markDirty();
                   });
  QObject::connect(waypoints_, &QTableWidget::itemChanged, this, [this] {
    if (filling_form_) {
      return;
    }
    markDirty();
    pushWaypoints();
  });
  QObject::connect(waypoints_, &QTableWidget::itemSelectionChanged, this,
                   [this] { refreshWaypointHandles(); });
  view_->setWaypointHandlers(
      [this](int index) {
        if (goal_enabled_ != nullptr && goal_enabled_->isChecked()) {
          return;
        }
        if (index >= 0 && index < waypoints_->rowCount()) {
          waypoints_->selectRow(index);
        }
      },
      [this](int index, const Eigen::Vector3d& position, double yaw) {
        if (goal_enabled_ != nullptr && goal_enabled_->isChecked()) {
          showGoal(position, yaw * 180.0 / M_PI);
          sendGoal();
          return;
        }
        if (index < 0 || index >= waypoints_->rowCount()) {
          return;
        }
        QSignalBlocker blocker(waypoints_);
        const double values[] = {position.x(), position.y(), position.z(), yaw * 180.0 / M_PI};
        for (int col = 0; col < 4; ++col) {
          QTableWidgetItem* item = waypoints_->item(index, col + 1);
          if (item == nullptr) {
            item = new QTableWidgetItem();
            waypoints_->setItem(index, col + 1, item);
          }
          item->setText(numberText(values[col]));
        }
        markDirty();
        pushWaypoints();
      });
  QObject::connect(add_waypoint, &QPushButton::clicked, this,
                   [this] { insertWaypoint(waypoints_->rowCount()); });
  QObject::connect(insert_waypoint, &QPushButton::clicked, this, [this] {
    const int row = waypoints_->currentRow();
    insertWaypoint(row >= 0 ? row : waypoints_->rowCount());
  });
  QObject::connect(remove_waypoint, &QPushButton::clicked, this, [this] {
    int row = waypoints_->currentRow();
    if (row < 0) {
      row = waypoints_->rowCount() - 1;
    }
    if (row >= 0) {
      waypoints_->removeRow(row);
      markDirty();
      pushWaypoints();
    }
  });

  auto* fit_key = new QShortcut(Qt::Key_F, this);
  QObject::connect(fit_key, &QShortcut::activated, this, [this] { frameView(); });
}

QDoubleSpinBox* MainWindow::addDouble(QFormLayout* form, const QString& label, double minimum,
                                      double maximum, const QString& suffix) {
  auto* box = new DoubleBox(form->parentWidget());
  box->setRange(minimum, maximum);
  box->setDecimals(8);
  box->setSingleStep(0.1);
  box->setSuffix(suffix);
  box->setFocusPolicy(Qt::StrongFocus);
  form->addRow(label, box);
  QObject::connect(box, qOverload<double>(&QDoubleSpinBox::valueChanged), this,
                   [this](double) { markDirty(); });
  return box;
}

QSpinBox* MainWindow::addInt(QFormLayout* form, const QString& label, int minimum, int maximum,
                             const QString& suffix) {
  auto* box = new IntBox(form->parentWidget());
  box->setRange(minimum, maximum);
  box->setSuffix(suffix);
  box->setFocusPolicy(Qt::StrongFocus);
  form->addRow(label, box);
  QObject::connect(box, qOverload<int>(&QSpinBox::valueChanged), this,
                   [this](int) { markDirty(); });
  return box;
}

void MainWindow::addVector(QFormLayout* form, const QString& label, QDoubleSpinBox*& x,
                           QDoubleSpinBox*& y, QDoubleSpinBox*& z, double minimum, double maximum,
                           const QString& suffix) {
  auto* row = new QWidget(form->parentWidget());
  auto* layout = new QHBoxLayout(row);
  layout->setContentsMargins(0, 0, 0, 0);
  layout->setSpacing(4);
  const QString unit = suffix.trimmed();
  const bool angles = unit == QStringLiteral("deg");
  const QString tips[] = {angles ? "roll" : "x", angles ? "pitch" : "y", angles ? "yaw" : "z"};
  QDoubleSpinBox** boxes[] = {&x, &y, &z};
  for (int i = 0; i < 3; ++i) {
    auto* box = new DoubleBox(row);
    box->setRange(minimum, maximum);
    box->setDecimals(8);
    box->setSingleStep(0.1);
    box->setFocusPolicy(Qt::StrongFocus);
    box->setToolTip(unit.isEmpty() ? tips[i] : tips[i] + " [" + unit + "]");
    QObject::connect(box, qOverload<double>(&QDoubleSpinBox::valueChanged), this,
                     [this](double) { markDirty(); });
    layout->addWidget(box, 1);
    *boxes[i] = box;
  }
  // Three boxes share the row, so the unit goes in the label once.
  form->addRow(unit.isEmpty() ? label : label + " [" + unit + "]", row);
}

void MainWindow::addImu(QFormLayout* form, ImuForm& imu) {
  imu.gyro_noise = addDouble(form, "Gyro noise", 0.0, 50.0, " rad/s");
  imu.gyro_noise->setSingleStep(0.001);
  imu.gyro_noise->setToolTip(
      "Standard deviation of the Gaussian noise on each gyro axis. 0 turns it off.");
  imu.accel_noise = addDouble(form, "Accel noise", 0.0, 100.0, " m/s²");
  imu.accel_noise->setSingleStep(0.001);
  imu.accel_noise->setToolTip(
      "Standard deviation of the Gaussian noise on each accelerometer axis. 0 turns it off.");
  addVector(form, "Gyro bias", imu.gyro_bias[0], imu.gyro_bias[1], imu.gyro_bias[2], -50.0, 50.0,
            " rad/s");
  addVector(form, "Accel bias", imu.accel_bias[0], imu.accel_bias[1], imu.accel_bias[2], -100.0,
            100.0, " m/s²");
  const QString bias_tip = "Constant bias in the IMU frame, added to every sample.";
  for (QDoubleSpinBox* box : imu.gyro_bias) {
    box->setSingleStep(0.01);
    box->setToolTip(box->toolTip() + ". " + bias_tip);
  }
  for (QDoubleSpinBox* box : imu.accel_bias) {
    box->setSingleStep(0.01);
    box->setToolTip(box->toolTip() + ". " + bias_tip);
  }
}

QGroupBox* MainWindow::buildGoalBox(QWidget* parent) {
  auto* box = new QGroupBox("Goal", parent);
  box->setToolTip("Moves the drone while it flies, also when paused. Not saved to the file.");
  auto* form = makeForm(box);
  goal_enabled_ = new QCheckBox("Fly to this goal instead of the waypoints", box);
  goal_enabled_->setToolTip(
      "Puts the draggable frame on this goal. Hold Shift and drag an axis or the ring.");
  form->addRow(goal_enabled_);
  QObject::connect(goal_enabled_, &QCheckBox::toggled, this,
                   [this](bool on) { setGoalEnabled(on); });

  const char* labels[] = {"X", "Y", "Z"};
  for (int i = 0; i < 3; ++i) {
    auto* row = new QWidget(box);
    auto* layout = new QHBoxLayout(row);
    layout->setContentsMargins(0, 0, 0, 0);
    auto* slider = new QSlider(Qt::Horizontal, row);
    auto* value = new DoubleBox(row);
    value->setRange(-10000.0, 10000.0);
    value->setDecimals(2);
    value->setSingleStep(0.1);
    value->setSuffix(" m");
    value->setFocusPolicy(Qt::StrongFocus);
    // Typed values go to the drone on Enter, not digit by digit.
    value->setKeyboardTracking(false);
    layout->addWidget(slider, 1);
    layout->addWidget(value);
    form->addRow(labels[i], row);
    goal_slider_[i] = slider;
    goal_position_[i] = value;
    // The slider counts decimeters; the box holds the value.
    QObject::connect(slider, &QSlider::valueChanged, this,
                     [value](int decimeters) { value->setValue(decimeters / 10.0); });
    QObject::connect(value, qOverload<double>(&QDoubleSpinBox::valueChanged), this,
                     [this, slider](double meters) {
                       QSignalBlocker blocker(slider);
                       slider->setValue(static_cast<int>(std::lround(meters * 10.0)));
                       sendGoal();
                     });
  }

  auto* yaw_row = new QWidget(box);
  auto* yaw_layout = new QHBoxLayout(yaw_row);
  yaw_layout->setContentsMargins(0, 0, 0, 0);
  // Qt draws dial value 0 at the bottom, growing counterclockwise once inverted. The dial holds
  // yaw + 180, so yaw 0 (+x) points up and +90 (+y) left, as seen from above.
  goal_dial_ = new QDial(yaw_row);
  goal_dial_->setRange(0, 359);
  goal_dial_->setWrapping(true);
  goal_dial_->setNotchesVisible(true);
  goal_dial_->setNotchTarget(8.0);
  goal_dial_->setInvertedAppearance(true);
  goal_dial_->setFixedSize(64, 64);
  goal_yaw_ = new DoubleBox(yaw_row);
  goal_yaw_->setRange(-180.0, 180.0);
  goal_yaw_->setDecimals(1);
  goal_yaw_->setSingleStep(5.0);
  goal_yaw_->setSuffix(" deg");
  goal_yaw_->setWrapping(true);
  goal_yaw_->setFocusPolicy(Qt::StrongFocus);
  goal_yaw_->setKeyboardTracking(false);
  yaw_layout->addWidget(goal_dial_);
  yaw_layout->addStretch(1);
  yaw_layout->addWidget(goal_yaw_);
  form->addRow("Yaw", yaw_row);
  QObject::connect(goal_dial_, &QDial::valueChanged, this,
                   [this](int value) { goal_yaw_->setValue(std::remainder(value - 180, 360.0)); });
  QObject::connect(goal_yaw_, qOverload<double>(&QDoubleSpinBox::valueChanged), this,
                   [this](double degrees) {
                     QSignalBlocker blocker(goal_dial_);
                     goal_dial_->setValue(dialFromYaw(degrees));
                     sendGoal();
                   });
  setGoalRanges();
  return box;
}

void MainWindow::setGoalRanges() {
  for (int i = 0; i < 3; ++i) {
    QSignalBlocker blocker(goal_slider_[i]);
    goal_slider_[i]->setRange(static_cast<int>(std::floor(bounds_min_[i] * 10.0)) - 10,
                              static_cast<int>(std::ceil(bounds_max_[i] * 10.0)) + 10);
    goal_slider_[i]->setValue(static_cast<int>(std::lround(goal_position_[i]->value() * 10.0)));
  }
}

void MainWindow::setGoalEnabled(bool enabled) {
  if (!enabled) {
    session_.clearDroneGoal();
    refreshWaypointHandles();
    return;
  }
  // Start from the target the drone already flies to, so it does not jump.
  Eigen::Vector3d position(drone_x_->value(), drone_y_->value(), drone_z_->value());
  double yaw_deg = drone_yaw_->value();
  const SimulationSession::Snapshot snap = session_.snapshotFor(point_revision_, line_revision_);
  if (snap.has_target) {
    position = snap.target.position;
    yaw_deg = snap.target.yaw * 180.0 / M_PI;
  }
  showGoal(position, yaw_deg);
  sendGoal();
}

void MainWindow::showGoal(const Eigen::Vector3d& position, double yaw_deg) {
  for (int i = 0; i < 3; ++i) {
    QSignalBlocker blocker(goal_position_[i]);
    goal_position_[i]->setValue(position[i]);
  }
  {
    QSignalBlocker blocker(goal_yaw_);
    goal_yaw_->setValue(std::remainder(yaw_deg, 360.0));
  }
  setGoalRanges();
  QSignalBlocker blocker(goal_dial_);
  goal_dial_->setValue(dialFromYaw(goal_yaw_->value()));
}

void MainWindow::takeGoal(const Waypoint& goal) {
  {
    QSignalBlocker blocker(goal_enabled_);
    goal_enabled_->setChecked(true);
  }
  showGoal(goal.position, goal.yaw * 180.0 / M_PI);
  sendGoal();
}

void MainWindow::sendGoal() {
  if (goal_enabled_ == nullptr || !goal_enabled_->isChecked()) {
    return;
  }
  Waypoint goal;
  goal.position = Eigen::Vector3d(goal_position_[0]->value(), goal_position_[1]->value(),
                                  goal_position_[2]->value());
  goal.yaw = goal_yaw_->value() * M_PI / 180.0;
  session_.setDroneGoal(goal);
  refreshWaypointHandles();
}

QGroupBox* MainWindow::buildRosBox(QWidget* parent) {
  auto* box = new QGroupBox("ROS", parent);
  auto* layout = new QVBoxLayout(box);
  ros_publish_ = new QCheckBox("Publish on ROS as the node lidar_sim_viewer", box);
  ros_publish_->setToolTip(
      "Publishes this simulation with the topics and TF of sim_lidar and of sim_motion or "
      "sim_drone, and follows drone_goal. RViz and the launch file are not needed.");
  ros_status_ = new QLabel(box);
  ros_status_->setWordWrap(true);
  layout->addWidget(ros_publish_);
  layout->addWidget(ros_status_);
  QObject::connect(ros_publish_, &QCheckBox::toggled, this,
                   [this](bool on) { setRosPublishing(on); });
  setRosPublishing(false);
  return box;
}

bool MainWindow::setRosPublishing(bool enabled) {
#ifdef LIDAR_SIM_VIEWER_ROS
  if (!enabled) {
    session_.setSink(nullptr);
    ros_bridge_.reset();
    speed_->setEnabled(true);
    ros_status_->setText("Off. The simulation stays in this window.");
    return true;
  }
  std::string error;
  bool connected = RosBridge::connect(error);
  if (!connected && !RosBridge::masterAnswers()) {
    const auto answer = QMessageBox::question(
        this, "lidar_sim",
        QString::fromStdString(error) + "\nStart roscore? It keeps running after this window.");
    if (answer == QMessageBox::Yes && QProcess::startDetached("roscore", {})) {
      ros_status_->setText("Starting roscore...");
      QElapsedTimer waited;
      waited.start();
      while (!RosBridge::masterAnswers() && waited.elapsed() < 15000) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 100);
        QThread::msleep(200);
      }
      connected = RosBridge::connect(error);
    }
  }
  if (!connected) {
    qWarning("%s", error.c_str());
    QMessageBox::warning(this, "lidar_sim", QString::fromStdString(error));
    QSignalBlocker blocker(ros_publish_);
    ros_publish_->setChecked(false);
    ros_status_->setText("Off. " + QString::fromStdString(error));
    return false;
  }
  ros_bridge_ = std::make_shared<RosBridge>([this](const Waypoint& goal) {
    QMetaObject::invokeMethod(this, [this, goal] { takeGoal(goal); }, Qt::QueuedConnection);
  });
  session_.setSink(ros_bridge_);
  {
    QSignalBlocker blocker(speed_);
    speed_->setCurrentIndex(speed_->findData(1.0));
  }
  session_.setSpeed(1.0);
  speed_->setEnabled(false);
  ros_status_->setText(
      QString("Publishing on %1 while playing, in real time (1x). Pause stops publishing.")
          .arg(QString::fromStdString(RosBridge::masterUri())));
  return true;
#else
  (void)enabled;
  return false;
#endif
}

bool MainWindow::rosAvailable() {
#ifdef LIDAR_SIM_VIEWER_ROS
  return true;
#else
  return false;
#endif
}

bool MainWindow::startRos() {
  if (ros_publish_ == nullptr) {
    return false;
  }
  ros_publish_->setChecked(true);
  if (!ros_publish_->isChecked()) {
    return false;
  }
  play();
  return true;
}

void MainWindow::setMotionMode(MotionMode mode) {
  motion_mode_->setCurrentIndex(motion_mode_->findData(static_cast<int>(mode)));
  try {
    applyScene(world_, mesh_);
  } catch (const std::exception& error) {
    showError(this, error);
  }
}

void MainWindow::rebuildColorMenu(const LidarModel& model) {
  const QString previous = color_group_->checkedAction() == nullptr
                               ? QString("Height")
                               : color_group_->checkedAction()->text();
  const QList<QAction*> previous_actions = color_group_->actions();
  for (QAction* action : previous_actions) {
    color_group_->removeAction(action);
  }
  color_menu_->clear();
  auto add = [&](const QString& text, int choice) {
    QAction* action = color_menu_->addAction(text);
    action->setCheckable(true);
    action->setData(choice);
    color_group_->addAction(action);
  };
  add("Height", 0);
  add("Flat", 1);
  const std::vector<SimulationSession::PointColorField> fields =
      SimulationSession::pointColorFields(model);
  if (!fields.empty()) {
    color_menu_->addSeparator();
  }
  for (int i = 0; i < static_cast<int>(fields.size()); ++i) {
    add(QString::fromStdString(fields[static_cast<std::size_t>(i)].name), i + 2);
  }
  QAction* selected = nullptr;
  for (QAction* action : color_group_->actions()) {
    if (action->text() == previous) {
      selected = action;
    }
  }
  if (selected == nullptr) {
    selected = color_group_->actions().front();
  }
  selected->setChecked(true);
  session_.setPointColor(selected->data().toInt());
}

void MainWindow::showApplyPending(bool pending) {
  if (apply_button_ == nullptr) {
    return;
  }
  apply_button_->setToolButtonStyle(pending ? Qt::ToolButtonTextBesideIcon
                                            : Qt::ToolButtonIconOnly);
  apply_button_->setText(pending ? "*" : QString());
}

void MainWindow::markDirty() {
  if (filling_form_) {
    return;
  }
  dirty_ = true;
  showApplyPending(true);
}

MotionMode MainWindow::currentMode() const {
  return static_cast<MotionMode>(motion_mode_->currentData().toInt());
}

void MainWindow::setWaypoints(const std::vector<WaypointSpec>& waypoints) {
  QSignalBlocker blocker(waypoints_);
  waypoints_->setRowCount(static_cast<int>(waypoints.size()));
  for (int row = 0; row < waypoints_->rowCount(); ++row) {
    const WaypointSpec& waypoint = waypoints[static_cast<std::size_t>(row)];
    const double values[] = {waypoint.hold, waypoint.position.x(), waypoint.position.y(),
                             waypoint.position.z(), waypoint.yaw_deg};
    for (int col = 0; col < 5; ++col) {
      waypoints_->setItem(row, col, new QTableWidgetItem(numberText(values[col])));
    }
  }
  if (waypoints_->rowCount() > 0 && waypoints_->currentRow() < 0) {
    waypoints_->selectRow(0);
  }
  refreshWaypointHandles();
}

void MainWindow::insertWaypoint(int row) {
  row = std::clamp(row, 0, waypoints_->rowCount());
  double values[5] = {5.0, 0.0, 0.0, 2.0, 0.0};
  const int neighbor = row > 0 ? row - 1 : (waypoints_->rowCount() > 0 ? 0 : -1);
  if (neighbor >= 0) {
    for (int col = 0; col < 5; ++col) {
      const QTableWidgetItem* item = waypoints_->item(neighbor, col);
      if (item == nullptr) {
        continue;
      }
      bool ok = false;
      const double parsed = item->text().toDouble(&ok);
      if (ok) {
        values[col] = parsed;
      }
    }
    values[1] += 1.0;
  }
  {
    QSignalBlocker blocker(waypoints_);
    waypoints_->insertRow(row);
    for (int col = 0; col < 5; ++col) {
      waypoints_->setItem(row, col, new QTableWidgetItem(numberText(values[col])));
    }
    waypoints_->selectRow(row);
  }
  markDirty();
  pushWaypoints();
}

void MainWindow::pushWaypoints() {
  try {
    session_.setDroneWaypoints(readForm().drone.waypoints);
  } catch (const std::exception&) {
    return;
  }
  refreshWaypointHandles();
}

void MainWindow::refreshWaypointHandles() {
  if (view_ == nullptr) {
    return;
  }
  if (currentMode() != MotionMode::Drone) {
    view_->setWaypointMarkers({}, -1);
    return;
  }
  if (goal_enabled_ != nullptr && goal_enabled_->isChecked()) {
    SceneView::WaypointMarker marker;
    marker.position = Eigen::Vector3d(goal_position_[0]->value(), goal_position_[1]->value(),
                                      goal_position_[2]->value());
    marker.yaw = goal_yaw_->value() * M_PI / 180.0;
    view_->setWaypointMarkers({marker}, 0);
    return;
  }
  std::vector<SceneView::WaypointMarker> markers;
  markers.reserve(static_cast<std::size_t>(waypoints_->rowCount()));
  for (int row = 0; row < waypoints_->rowCount(); ++row) {
    bool ok[4] = {};
    const double x = waypoints_->item(row, 1) ? waypoints_->item(row, 1)->text().toDouble(&ok[0]) : 0.0;
    const double y = waypoints_->item(row, 2) ? waypoints_->item(row, 2)->text().toDouble(&ok[1]) : 0.0;
    const double z = waypoints_->item(row, 3) ? waypoints_->item(row, 3)->text().toDouble(&ok[2]) : 0.0;
    const double yaw = waypoints_->item(row, 4) ? waypoints_->item(row, 4)->text().toDouble(&ok[3]) : 0.0;
    if (!ok[0] || !ok[1] || !ok[2] || !ok[3]) {
      continue;
    }
    SceneView::WaypointMarker marker;
    marker.position = Eigen::Vector3d(x, y, z);
    marker.yaw = yaw * M_PI / 180.0;
    markers.push_back(marker);
  }
  int selected = waypoints_->currentRow();
  if (static_cast<int>(markers.size()) != waypoints_->rowCount()) {
    selected = -1;
  }
  view_->setWaypointMarkers(std::move(markers), selected);
}

void MainWindow::fillForm(const SimulationConfig& config) {
  filling_form_ = true;
  const auto set = [](QDoubleSpinBox* box, double value) { box->setValue(value); };
  const auto set3 = [&](QDoubleSpinBox* x, QDoubleSpinBox* y, QDoubleSpinBox* z,
                        const Eigen::Vector3d& value) {
    x->setValue(value.x());
    y->setValue(value.y());
    z->setValue(value.z());
  };

  disable_skew_->setChecked(config.lidar.disable_skew);
  set(intensity_, config.lidar.intensity);
  set(default_reflectivity_, config.lidar.default_reflectivity);
  num_threads_->setValue(config.lidar.num_threads);
  set3(lidar_x_, lidar_y_, lidar_z_, config.lidar.initial_position);
  set3(lidar_roll_, lidar_pitch_, lidar_yaw_, config.lidar.initial_rpy_deg);

  set(motion_rate_, config.motion.update_rate);
  set(motion_gravity_, config.motion.gravity);
  set(start_delay_, config.motion.start_delay);
  set3(motion_x_, motion_y_, motion_z_, config.motion.initial_position);
  set3(motion_roll_, motion_pitch_, motion_yaw_, config.motion.initial_rpy_deg);
  set3(motion_mount_roll_, motion_mount_pitch_, motion_mount_yaw_, config.motion.lidar_mount_rpy_deg);
  set3(circle_x_, circle_y_, circle_z_, config.motion.trajectory_center);
  set(circle_radius_, config.motion.trajectory_radius);
  set(circle_linear_speed_, config.motion.trajectory_linear_speed);
  set3(circle_normal_x_, circle_normal_y_, circle_normal_z_, config.motion.trajectory_normal);
  set(position_gain_, config.motion.position_gain);
  set(velocity_gain_, config.motion.velocity_gain);
  set(motion_imu_.gyro_noise, config.motion.imu.gyro_noise_stddev);
  set(motion_imu_.accel_noise, config.motion.imu.accel_noise_stddev);
  set3(motion_imu_.gyro_bias[0], motion_imu_.gyro_bias[1], motion_imu_.gyro_bias[2],
       config.motion.imu.gyro_bias);
  set3(motion_imu_.accel_bias[0], motion_imu_.accel_bias[1], motion_imu_.accel_bias[2],
       config.motion.imu.accel_bias);

  set(drone_rate_, config.drone.update_rate);
  set(drone_gravity_, config.drone.gravity);
  set(drag_, config.drone.drag_coefficient);
  set(hover_, config.drone.hover_duration);
  set(min_altitude_, config.drone.min_attitude_control_altitude);
  set3(drone_x_, drone_y_, drone_z_, config.drone.initial_position);
  set3(drone_roll_, drone_pitch_, drone_yaw_, config.drone.initial_rpy_deg);
  set3(drone_mount_roll_, drone_mount_pitch_, drone_mount_yaw_, config.drone.lidar_mount_rpy_deg);
  set(cruise_speed_, config.drone.cruise_speed);
  set(distance_gain_, config.drone.distance_gain);
  set(drone_velocity_gain_, config.drone.velocity_gain);
  set(attitude_gain_, config.drone.attitude_gain);
  set(max_thrust_, config.drone.max_thrust_to_weight);
  set(max_yaw_rate_, config.drone.max_yaw_rate);
  set(arrival_distance_, config.drone.arrival_distance);
  set(drone_imu_.gyro_noise, config.drone.imu.gyro_noise_stddev);
  set(drone_imu_.accel_noise, config.drone.imu.accel_noise_stddev);
  set3(drone_imu_.gyro_bias[0], drone_imu_.gyro_bias[1], drone_imu_.gyro_bias[2],
       config.drone.imu.gyro_bias);
  set3(drone_imu_.accel_bias[0], drone_imu_.accel_bias[1], drone_imu_.accel_bias[2],
       config.drone.imu.accel_bias);
  setWaypoints(config.drone.waypoints);

  filling_form_ = false;
  dirty_ = false;
  showApplyPending(false);
}

void MainWindow::fillModel(const LidarModel& model) {
  filling_form_ = true;
  scan_rate_->setValue(model.scan_rate);
  azimuth_steps_->setValue(model.num_azimuth_steps);
  num_rings_->setValue(model.num_rings);
  min_elevation_->setValue(model.min_elevation_deg);
  max_elevation_->setValue(model.max_elevation_deg);
  const bool table = !model.elevations_deg.empty();
  for (QWidget* box : std::initializer_list<QWidget*>{num_rings_, min_elevation_, max_elevation_}) {
    box->setEnabled(!table);
    box->setToolTip(table ? "Set by the beam table of the model file" : QString());
  }
  beam_layout_->setText(
      table ? QString("Table of %1 angles from the model file").arg(model.elevations_deg.size())
            : QString("Evenly spaced"));
  min_range_->setValue(model.min_range);
  max_range_->setValue(model.max_range);
  range_noise_->setValue(model.range_noise_stddev);
  counterclockwise_->setChecked(model.counterclockwise);
  azimuth_offset_->setValue(model.azimuth_offset_deg);
  filling_form_ = false;
}

LidarModel MainWindow::readModel() const {
  LidarModel model = loaded_model_;
  model.scan_rate = scan_rate_->value();
  model.num_azimuth_steps = azimuth_steps_->value();
  if (model.elevations_deg.empty()) {
    model.num_rings = num_rings_->value();
    model.min_elevation_deg = min_elevation_->value();
    model.max_elevation_deg = max_elevation_->value();
  }
  model.min_range = min_range_->value();
  model.max_range = max_range_->value();
  model.range_noise_stddev = range_noise_->value();
  model.counterclockwise = counterclockwise_->isChecked();
  model.azimuth_offset_deg = azimuth_offset_->value();
  return model;
}

SimulationConfig MainWindow::readForm() const {
  SimulationConfig config = loaded_config_;
  const auto vec3 = [](const QDoubleSpinBox* x, const QDoubleSpinBox* y, const QDoubleSpinBox* z) {
    return Eigen::Vector3d(x->value(), y->value(), z->value());
  };
  config.lidar.disable_skew = disable_skew_->isChecked();
  config.lidar.intensity = intensity_->value();
  config.lidar.default_reflectivity = default_reflectivity_->value();
  config.lidar.num_threads = num_threads_->value();
  config.lidar.initial_position = vec3(lidar_x_, lidar_y_, lidar_z_);
  config.lidar.initial_rpy_deg = vec3(lidar_roll_, lidar_pitch_, lidar_yaw_);

  config.motion.update_rate = motion_rate_->value();
  config.motion.gravity = motion_gravity_->value();
  config.motion.start_delay = start_delay_->value();
  config.motion.initial_position = vec3(motion_x_, motion_y_, motion_z_);
  config.motion.initial_rpy_deg = vec3(motion_roll_, motion_pitch_, motion_yaw_);
  config.motion.lidar_mount_rpy_deg =
      vec3(motion_mount_roll_, motion_mount_pitch_, motion_mount_yaw_);
  config.motion.trajectory_center = vec3(circle_x_, circle_y_, circle_z_);
  config.motion.trajectory_radius = circle_radius_->value();
  config.motion.trajectory_linear_speed = circle_linear_speed_->value();
  config.motion.trajectory_normal = vec3(circle_normal_x_, circle_normal_y_, circle_normal_z_);
  config.motion.position_gain = position_gain_->value();
  config.motion.velocity_gain = velocity_gain_->value();
  config.motion.imu.gyro_noise_stddev = motion_imu_.gyro_noise->value();
  config.motion.imu.accel_noise_stddev = motion_imu_.accel_noise->value();
  config.motion.imu.gyro_bias =
      vec3(motion_imu_.gyro_bias[0], motion_imu_.gyro_bias[1], motion_imu_.gyro_bias[2]);
  config.motion.imu.accel_bias =
      vec3(motion_imu_.accel_bias[0], motion_imu_.accel_bias[1], motion_imu_.accel_bias[2]);

  config.drone.update_rate = drone_rate_->value();
  config.drone.gravity = drone_gravity_->value();
  config.drone.drag_coefficient = drag_->value();
  config.drone.hover_duration = hover_->value();
  config.drone.min_attitude_control_altitude = min_altitude_->value();
  config.drone.initial_position = vec3(drone_x_, drone_y_, drone_z_);
  config.drone.initial_rpy_deg = vec3(drone_roll_, drone_pitch_, drone_yaw_);
  config.drone.lidar_mount_rpy_deg = vec3(drone_mount_roll_, drone_mount_pitch_, drone_mount_yaw_);
  config.drone.cruise_speed = cruise_speed_->value();
  config.drone.distance_gain = distance_gain_->value();
  config.drone.velocity_gain = drone_velocity_gain_->value();
  config.drone.attitude_gain = attitude_gain_->value();
  config.drone.max_thrust_to_weight = max_thrust_->value();
  config.drone.max_yaw_rate = max_yaw_rate_->value();
  config.drone.arrival_distance = arrival_distance_->value();
  config.drone.imu.gyro_noise_stddev = drone_imu_.gyro_noise->value();
  config.drone.imu.accel_noise_stddev = drone_imu_.accel_noise->value();
  config.drone.imu.gyro_bias =
      vec3(drone_imu_.gyro_bias[0], drone_imu_.gyro_bias[1], drone_imu_.gyro_bias[2]);
  config.drone.imu.accel_bias =
      vec3(drone_imu_.accel_bias[0], drone_imu_.accel_bias[1], drone_imu_.accel_bias[2]);

  config.drone.waypoints.clear();
  for (int row = 0; row < waypoints_->rowCount(); ++row) {
    bool any = false;
    bool complete = true;
    double values[5] = {};
    for (int col = 0; col < 5; ++col) {
      const QTableWidgetItem* item = waypoints_->item(row, col);
      const QString text = item == nullptr ? QString() : item->text().trimmed();
      if (text.isEmpty()) {
        complete = false;
        continue;
      }
      any = true;
      bool ok = false;
      values[col] = text.toDouble(&ok);
      if (!ok) {
        throw std::runtime_error("Waypoint " + std::to_string(row + 1) + ": '" +
                                 text.toStdString() + "' is not a number");
      }
    }
    if (!any) {
      continue;
    }
    if (!complete) {
      throw std::runtime_error("Waypoint " + std::to_string(row + 1) + " is missing a value");
    }
    WaypointSpec waypoint;
    waypoint.hold = values[0];
    if (!(waypoint.hold >= 0.0)) {
      throw std::runtime_error("Waypoint " + std::to_string(row + 1) + ": hold must be zero or positive");
    }
    waypoint.position = Eigen::Vector3d(values[1], values[2], values[3]);
    waypoint.yaw_deg = values[4];
    config.drone.waypoints.push_back(waypoint);
  }
  return config;
}

void MainWindow::validate(const SimulationConfig& config, const LidarModel& model) const {
  auto check = [](const char* name, auto&& build) {
    try {
      build();
    } catch (const std::exception& error) {
      throw std::runtime_error(std::string(name) + ": " + error.what());
    }
  };
  check("LiDAR", [&] { LidarScanner scanner(config.lidar.scannerConfig(model)); });
  if (!(config.motion.update_rate > 0.0)) {
    throw std::runtime_error("Circle: update_rate must be positive");
  }
  if (!(config.drone.update_rate > 0.0)) {
    throw std::runtime_error("Drone: update_rate must be positive");
  }
  check("Circle", [&] { MotionSimulator simulator(config.motion.simulatorConfig()); });
  check("Drone", [&] { DroneSimulator simulator(config.drone.simulatorConfig()); });
}

void MainWindow::applyScene(const std::shared_ptr<const World>& world,
                            const std::shared_ptr<const TriangleMesh>& mesh) {
  if (!world && !mesh) {
    throw std::runtime_error("Load a YAML world or a triangle mesh first");
  }
  SimulationConfig config = readForm();
  LidarModel model = readModel();
  config.lidar.signal = model.signal;
  config.lidar.reflectivity = model.reflectivity;
  config.lidar.publish_ring = model.publish_ring;
  rebuildColorMenu(model);
  validate(config, model);
  const MotionMode mode = currentMode();
  const bool was_playing = session_.playing();
  session_.start(config, model, mode, world, mesh);
  loaded_config_ = std::move(config);
  loaded_model_ = std::move(model);
  world_ = world;
  mesh_ = mesh;
  running_mode_ = mode;
  object_count_ = mesh ? mesh->triangles.size() : world->size();
  scene_unit_ = mesh ? "triangles" : "objects";
  dirty_ = false;
  started_ = true;
  last_error_.clear();
  point_revision_ = 0;
  line_revision_ = 0;
  showApplyPending(false);
  if (was_playing && mode != MotionMode::Static) {
    session_.setPlaying(true);
  }
}

void MainWindow::openScene(const QString& path) {
  std::shared_ptr<const World> world;
  std::shared_ptr<const TriangleMesh> mesh;
  SceneMesh draw;
  if (isTriangleMeshPath(path.toStdString())) {
    mesh = std::make_shared<const TriangleMesh>(loadTriangleMesh(path.toStdString()));
    draw = buildSceneMesh(*mesh);
  } else {
    const std::vector<PrimitiveSpec> objects = loadWorldSpec(path.toStdString());
    world = std::make_shared<const World>(buildWorld(objects));
    draw = buildSceneMesh(objects);
  }
  applyScene(world, mesh);
  bounds_min_ = draw.bounds_min;
  bounds_max_ = draw.bounds_max;
  setGoalRanges();
  view_->setScene(std::move(draw));
  frameView();
  setWindowTitle(QString("lidar_sim — %1").arg(QFileInfo(path).fileName()));
}

void MainWindow::loadFiles(const QString& world_path, const QString& lidar_path,
                           const QString& params_path) {
  world_path_->setText(world_path);
  listLidarModels(QFileInfo(lidar_path).absolutePath(), lidar_path);
  params_path_->setText(params_path);
  try {
    LidarModel model = loadLidarModel(lidar_path.toStdString());
    SimulationConfig config = loadSimulationConfig(params_path.toStdString());
    fillModel(model);
    loaded_model_ = std::move(model);
    fillForm(config);
    loaded_config_ = std::move(config);
    openScene(world_path);
  } catch (const std::exception& error) {
    QMessageBox::critical(this, "lidar_sim", QString::fromStdString(error.what()));
  }
}

void MainWindow::reloadWorld() {
  try {
    openScene(world_path_->text());
  } catch (const std::exception& error) {
    showError(this, error);
  }
}

void MainWindow::listLidarModels(const QString& directory, const QString& selected) {
  QSignalBlocker blocker(lidar_model_);
  lidar_model_->clear();
  const QFileInfoList files =
      QDir(directory).entryInfoList({"*.yaml", "*.yml"}, QDir::Files, QDir::Name);
  for (const QFileInfo& file : files) {
    QString label = file.completeBaseName();
    try {
      const LidarModel model = loadLidarModel(file.absoluteFilePath().toStdString());
      if (!model.name.empty()) {
        label = QString::fromStdString(model.name);
      }
    } catch (const std::exception&) {
      label += " (invalid)";
    }
    lidar_model_->addItem(label, file.absoluteFilePath());
    lidar_model_->setItemData(lidar_model_->count() - 1, file.absoluteFilePath(), Qt::ToolTipRole);
  }
  selectLidarPath(selected);
}

void MainWindow::selectLidarPath(const QString& path) {
  QSignalBlocker blocker(lidar_model_);
  const QString absolute = QFileInfo(path).absoluteFilePath();
  int index = lidar_model_->findData(absolute);
  if (index < 0) {
    lidar_model_->addItem(QFileInfo(path).fileName(), absolute);
    index = lidar_model_->count() - 1;
    lidar_model_->setItemData(index, absolute, Qt::ToolTipRole);
  }
  lidar_model_->setCurrentIndex(index);
}

QString MainWindow::lidarPath() const { return lidar_model_->currentData().toString(); }

void MainWindow::loadLidar() {
  try {
    LidarModel model = loadLidarModel(lidarPath().toStdString());
    fillModel(model);
    loaded_model_ = std::move(model);
    if (world_ || mesh_) {
      applyScene(world_, mesh_);
    }
    statusBar()->showMessage("Loaded " + lidarPath());
  } catch (const std::exception& error) {
    showError(this, error);
  }
}

void MainWindow::browseLidar() {
  const QString path = QFileDialog::getOpenFileName(this, "LiDAR model", lidarPath(),
                                                   "YAML (*.yaml *.yml)");
  if (path.isEmpty()) {
    return;
  }
  selectLidarPath(path);
  loadLidar();
}

void MainWindow::saveLidarAs() {
  try {
    const QString suggested = QFileInfo(lidarPath()).absolutePath() + "/my_lidar.yaml";
    const QString path = QFileDialog::getSaveFileName(this, "Save LiDAR model", suggested,
                                                      "YAML (*.yaml *.yml)");
    if (path.isEmpty()) {
      return;
    }
    LidarModel model = readModel();
    validate(readForm(), model);
    // A copy saved under a new file name is a new model, not the one it was edited from.
    if (QFileInfo(path).absoluteFilePath() != QFileInfo(lidarPath()).absoluteFilePath()) {
      model.name = QFileInfo(path).completeBaseName().toStdString();
    }
    saveLidarModel(path.toStdString(), model);
    if (QFileInfo(path).absolutePath() == QFileInfo(lidarPath()).absolutePath()) {
      listLidarModels(QFileInfo(path).absolutePath(), path);
    } else {
      selectLidarPath(path);
    }
    loadLidar();
    statusBar()->showMessage("Saved " + path);
  } catch (const std::exception& error) {
    showError(this, error);
  }
}

void MainWindow::loadParams() {
  try {
    SimulationConfig config = loadSimulationConfig(params_path_->text().toStdString());
    fillForm(config);
    loaded_config_ = config;
    if (world_ || mesh_) {
      applyScene(world_, mesh_);
    }
    statusBar()->showMessage("Loaded " + params_path_->text());
  } catch (const std::exception& error) {
    showError(this, error);
  }
}

void MainWindow::saveParams() {
  try {
    if (params_path_->text().isEmpty()) {
      const QString path = QFileDialog::getSaveFileName(this, "Save parameters", "params.yaml",
                                                       "YAML (*.yaml *.yml)");
      if (path.isEmpty()) {
        return;
      }
      params_path_->setText(path);
    }
    SimulationConfig config = readForm();
    validate(config, readModel());
    saveSimulationConfig(params_path_->text().toStdString(), config);
    loaded_config_ = config;
    if (world_ || mesh_) {
      applyScene(world_, mesh_);
    }
    statusBar()->showMessage("Saved " + params_path_->text());
  } catch (const std::exception& error) {
    showError(this, error);
  }
}

void MainWindow::browseWorld() {
  const QString path = QFileDialog::getOpenFileName(
      this, "Scene", world_path_->text(),
      "Scenes (*.yaml *.yml *.ply *.obj);;YAML world (*.yaml *.yml);;PLY mesh (*.ply);;OBJ mesh (*.obj)");
  if (path.isEmpty()) {
    return;
  }
  world_path_->setText(path);
  reloadWorld();
}

void MainWindow::browseParams() {
  const QString path = QFileDialog::getOpenFileName(this, "Parameters", params_path_->text(),
                                                   "YAML (*.yaml *.yml)");
  if (path.isEmpty()) {
    return;
  }
  params_path_->setText(path);
  loadParams();
}

void MainWindow::play() {
  try {
    if (dirty_) {
      applyScene(world_, mesh_);
    }
  } catch (const std::exception& error) {
    showError(this, error);
    return;
  }
  if (!started_) {
    statusBar()->showMessage("Load a world file and a parameter file first.");
    return;
  }
  session_.setPlaying(true);
}

void MainWindow::pause() { session_.setPlaying(false); }

void MainWindow::frameView() {
  Eigen::Vector3d low = bounds_min_;
  Eigen::Vector3d high = bounds_max_;
  const auto include = [&](const Eigen::Vector3d& point) {
    low = low.cwiseMin(point);
    high = high.cwiseMax(point);
  };
  try {
    const SimulationConfig config = readForm();
    if (currentMode() == MotionMode::Drone) {
      include(config.drone.initial_position);
      for (const WaypointSpec& waypoint : config.drone.waypoints) {
        include(waypoint.position);
      }
    } else if (currentMode() == MotionMode::Circle) {
      include(config.motion.initial_position);
      include(config.motion.trajectory_center);
      const double radius = std::abs(config.motion.trajectory_radius);
      include(config.motion.trajectory_center + Eigen::Vector3d::Constant(radius));
      include(config.motion.trajectory_center - Eigen::Vector3d::Constant(radius));
    } else {
      include(config.lidar.initial_position);
    }
  } catch (const std::exception&) {
  }
  view_->frameScene(low, high);
}

void MainWindow::onTick() {
  if (!started_) {
    return;
  }
  SimulationSession::Snapshot snap = session_.snapshotFor(point_revision_, line_revision_);
  if (snap.point_revision != point_revision_) {
    point_revision_ = snap.point_revision;
    view_->setPoints(std::move(snap.points));
  }
  if (snap.line_revision != line_revision_) {
    line_revision_ = snap.line_revision;
    view_->setSensorLines(std::move(snap.sensor_lines));
    view_->setPathLines(std::move(snap.path_lines));
  }
  if (snap.error != last_error_) {
    last_error_ = snap.error;
    if (!last_error_.empty()) {
      session_.setPlaying(false);
      QMessageBox::warning(this, "lidar_sim", QString::fromStdString(last_error_));
    }
  }
  if (!shader_reported_ && !view_->shaderError().isEmpty()) {
    shader_reported_ = true;
    QMessageBox::critical(this, "lidar_sim",
                          "The 3D view could not start:\n" + view_->shaderError());
  }

  const char* mode = "static";
  if (running_mode_ == MotionMode::Circle) {
    mode = "circle";
  } else if (running_mode_ == MotionMode::Drone) {
    mode = "drone";
  }
  const QString state = session_.playing() ? "Playing" : "Paused";
  const double period_ms = 1000.0 / std::max(loaded_model_.scan_rate, 1e-6);
  QString text = QString("%1 | %2 | t = %3 s | %4 points | compute %5 / %6 ms | %7 %8")
                     .arg(state)
                     .arg(mode)
                     .arg(snap.sim_time, 0, 'f', 2)
                     .arg(snap.valid_points)
                     .arg(snap.scan_ms, 0, 'f', 0)
                     .arg(period_ms, 0, 'f', 0)
                     .arg(static_cast<qulonglong>(object_count_))
                     .arg(scene_unit_);
  if (snap.scan_ms > period_ms && snap.valid_points > 0) {
    text += " | compute exceeds the scan period";
  }
#ifdef LIDAR_SIM_VIEWER_ROS
  if (ros_bridge_ && !RosBridge::ok()) {
    {
      QSignalBlocker blocker(ros_publish_);
      ros_publish_->setChecked(false);
    }
    setRosPublishing(false);
    ros_publish_->setEnabled(false);
    ros_status_->setText(
        "ROS shut this node down (another lidar_sim_viewer, or rosnode kill). Restart the viewer "
        "to publish again.");
  }
#endif
  if (ros_bridge_) {
    text += " | ROS";
  }
  if (mesh_) {
    text += " | GPU";
  }
  play_button_->setEnabled(!session_.playing());
  pause_button_->setEnabled(session_.playing());
  statusBar()->showMessage(text);
}

std::uint64_t MainWindow::scanRevision() const { return session_.pointRevision(); }

int MainWindow::validPoints() const { return session_.validPoints(); }

QImage MainWindow::grabView() {
  view_->repaint();
  return view_->grabFramebuffer();
}

}  // namespace lidar_sim
