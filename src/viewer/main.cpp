#include <chrono>
#include <cmath>
#include <csignal>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

#include <QApplication>
#include <QElapsedTimer>
#include <QSurfaceFormat>
#include <QTimer>

#include "lidar_sim/gpu_mesh_scanner.h"
#include "lidar_sim/lidar_scanner.h"
#include "lidar_sim/triangle_mesh.h"
#include "lidar_sim/motion/drone_simulator.h"
#include "lidar_sim/motion/motion_simulator.h"
#include "lidar_sim/sim_config.h"
#include "lidar_sim/world_file.h"
#include "main_window.h"
#include "scene_mesh.h"
#ifdef LIDAR_SIM_VIEWER_ROS
#include "ros_bridge.h"
#endif

namespace {

struct Options {
  std::string world;
  std::string lidar;
  std::string params;
  std::string snapshot;
  std::string motion;
  std::vector<std::string> remappings;
  bool ros = false;
  bool check = false;
  bool help = false;
};

void printHelp() {
  std::cout
      << "Usage: lidar_sim_viewer [--world file] [--lidar file] [--params file]\n"
      << "                        [--motion static|circle|drone] [--ros] [--check]\n"
      << "                        [--snapshot file]\n"
      << "\n"
      << "  --world file      World YAML. Default: config/worlds/room_primitives.yaml\n"
      << "  --lidar file      LiDAR model YAML. Default: config/lidars/ouster_os0_64.yaml\n"
      << "                    The viewer lists every model in the folder of this file\n"
      << "  --params file     Parameter YAML. Default: config/params.yaml\n"
      << "  --motion mode     Motion at startup. Default: circle\n"
      << "  --ros             Publish on ROS as the node lidar_sim_viewer and play\n"
      << "                    (only in a build made with ROS)\n"
      << "  --check           Load the files, tessellate the world, compute one scan and exit\n"
      << "  --snapshot file   Save a PNG of the first view and exit\n"
      << "                    (QT_QPA_PLATFORM=offscreen works when there is no display)\n";
}

volatile std::sig_atomic_t g_quit = 0;

extern "C" void requestQuit(int) { g_quit = 1; }

bool parseMotion(const std::string& name, lidar_sim::MotionMode& mode) {
  if (name == "static") {
    mode = lidar_sim::MotionMode::Static;
  } else if (name == "circle") {
    mode = lidar_sim::MotionMode::Circle;
  } else if (name == "drone") {
    mode = lidar_sim::MotionMode::Drone;
  } else {
    return false;
  }
  return true;
}

std::string defaultFile(const std::string& name, const char* argv0) {
  namespace fs = std::filesystem;
  std::vector<fs::path> candidates;
  candidates.push_back(fs::current_path() / "config" / name);
  candidates.push_back(fs::path(LIDAR_SIM_SOURCE_DIR) / "config" / name);
  std::error_code error;
  fs::path executable = fs::read_symlink("/proc/self/exe", error);
  if (error) {
    executable = fs::absolute(argv0);
  }
  const fs::path directory = executable.parent_path();
  candidates.push_back(directory / "../share/lidar_sim/config" / name);
  candidates.push_back(directory / "config" / name);
  for (const fs::path& candidate : candidates) {
    if (fs::exists(candidate)) {
      return fs::absolute(candidate).string();
    }
  }
  return (fs::path(LIDAR_SIM_SOURCE_DIR) / "config" / name).string();
}

bool near(double a, double b) { return std::abs(a - b) <= 1e-5 * (1.0 + std::abs(a)); }

int runCheck(const std::string& world_path, const std::string& lidar_path,
             const std::string& params_path) {
  bool ok = true;
  try {
    const lidar_sim::SimulationConfig config = lidar_sim::loadSimulationConfig(params_path);
    const std::string temporary = "/tmp/lidar_sim_params_roundtrip.yaml";
    lidar_sim::saveSimulationConfig(temporary, config);
    const lidar_sim::SimulationConfig again = lidar_sim::loadSimulationConfig(temporary);
    std::filesystem::remove(temporary);
    const auto check = [&](const char* name, double left, double right) {
      if (!near(left, right)) {
        std::cerr << "roundtrip " << name << ": " << left << " vs " << right << "\n";
        ok = false;
      }
    };

    const lidar_sim::LidarModel model = lidar_sim::loadLidarModel(lidar_path);
    const std::string model_temporary = "/tmp/lidar_sim_model_roundtrip.yaml";
    lidar_sim::saveLidarModel(model_temporary, model);
    const lidar_sim::LidarModel model_again = lidar_sim::loadLidarModel(model_temporary);
    std::filesystem::remove(model_temporary);
    check("scan_rate", model.scan_rate, model_again.scan_rate);
    check("min_elevation_deg", model.min_elevation_deg, model_again.min_elevation_deg);
    check("max_elevation_deg", model.max_elevation_deg, model_again.max_elevation_deg);
    check("max_range", model.max_range, model_again.max_range);
    check("range_noise_stddev", model.range_noise_stddev, model_again.range_noise_stddev);
    if (model.name != model_again.name || model.num_rings != model_again.num_rings ||
        model.num_azimuth_steps != model_again.num_azimuth_steps ||
        model.elevations_deg != model_again.elevations_deg) {
      std::cerr << "roundtrip LiDAR model name, ring, column or beam table mismatch\n";
      ok = false;
    }

    check("default_reflectivity", config.lidar.default_reflectivity, again.lidar.default_reflectivity);
    check("cruise_speed", config.drone.cruise_speed, again.drone.cruise_speed);
    check("radius", config.motion.trajectory_radius, again.motion.trajectory_radius);
    check("linear_speed", config.motion.trajectory_linear_speed,
          again.motion.trajectory_linear_speed);
    check("normal_x", config.motion.trajectory_normal.x(), again.motion.trajectory_normal.x());
    check("normal_y", config.motion.trajectory_normal.y(), again.motion.trajectory_normal.y());
    check("normal_z", config.motion.trajectory_normal.z(), again.motion.trajectory_normal.z());
    check("marker_alpha", config.motion.lidar_marker.color.w(), again.motion.lidar_marker.color.w());
    if (config.lidar.num_threads != again.lidar.num_threads ||
        config.drone.waypoints.size() != again.drone.waypoints.size()) {
      std::cerr << "roundtrip integer or waypoint count mismatch\n";
      ok = false;
    }
    if (!config.drone.waypoints.empty()) {
      check("waypoint_hold", config.drone.waypoints.front().hold, again.drone.waypoints.front().hold);
      check("waypoint_yaw", config.drone.waypoints.front().yaw_deg,
            again.drone.waypoints.front().yaw_deg);
    }

    if (lidar_sim::isTriangleMeshPath(world_path)) {
      const lidar_sim::TriangleMesh triangles = lidar_sim::loadTriangleMesh(world_path);
      std::string reason;
      if (!lidar_sim::GpuMeshScanner::available(&reason)) {
        std::cerr << "A triangle mesh needs a GPU, and " << reason << "\n";
        return 1;
      }
      lidar_sim::GpuMeshScanner gpu(triangles, static_cast<float>(config.lidar.default_reflectivity));
      lidar_sim::LidarScanner scanner(config.lidar.scannerConfig(model));
      std::vector<lidar_sim::LidarReturn> returns;
      gpu.scan(scanner, config.lidar.initial_position, config.lidar.initialOrientation(), returns);
      int valid = 0;
      for (const lidar_sim::LidarReturn& hit : returns) {
        valid += hit.valid ? 1 : 0;
      }
      std::cout << "mesh triangles=" << triangles.triangles.size() << " valid_points=" << valid
                << "\n";
      return ok ? 0 : 1;
    }

    const std::vector<lidar_sim::PrimitiveSpec> objects = lidar_sim::loadWorldSpec(world_path);
    const lidar_sim::SceneMesh mesh = lidar_sim::buildSceneMesh(objects);
    const std::size_t vertices = mesh.opaqueVertexCount() + mesh.planeVertexCount();
    const lidar_sim::World world = lidar_sim::buildWorld(objects);
    lidar_sim::LidarScanner scanner(config.lidar.scannerConfig(model));
    std::vector<lidar_sim::LidarReturn> returns;
    const auto started = std::chrono::steady_clock::now();
    scanner.scan(world, config.lidar.initial_position, config.lidar.initialOrientation(), returns);
    const double scan_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started)
            .count();
    int valid = 0;
    for (const lidar_sim::LidarReturn& hit : returns) {
      valid += hit.valid ? 1 : 0;
    }

    lidar_sim::MotionSimulator motion(config.motion.simulatorConfig());
    lidar_sim::DroneSimulator drone(config.drone.simulatorConfig());
    for (int step = 0; step < 5; ++step) {
      motion.step(0.02 * (step + 1), 0.02);
      drone.step(0.02 * (step + 1), 0.02);
    }

    std::cout << "lidar=\"" << model.name << "\" rings=" << scanner.config().num_rings
              << " columns=" << scanner.config().num_azimuth_steps << " vertices=" << vertices
              << " triangles="
              << (mesh.opaque_indices.size() + mesh.plane_indices.size()) / 3
              << " objects=" << world.size() << " valid_points=" << valid
              << " scan_ms=" << scan_ms << "\n";
    if (vertices < 100 || valid < 100) {
      std::cerr << "expected a drawn world and a non-empty scan\n";
      ok = false;
    }
  } catch (const std::exception& error) {
    std::cerr << error.what() << "\n";
    return 1;
  }
  return ok ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
  Options options;
  options.world = defaultFile("worlds/room_primitives.yaml", argv[0]);
  options.lidar = defaultFile("lidars/ouster_os0_64.yaml", argv[0]);
  options.params = defaultFile("params.yaml", argv[0]);
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto need = [&](const char* name) {
      if (i + 1 >= argc) {
        std::cerr << "missing value for " << name << "\n";
        options.help = true;
        return std::string();
      }
      return std::string(argv[++i]);
    };
    if (arg == "--help" || arg == "-h") {
      options.help = true;
    } else if (arg == "--world") {
      options.world = need("--world");
    } else if (arg == "--lidar") {
      options.lidar = need("--lidar");
    } else if (arg == "--params") {
      options.params = need("--params");
    } else if (arg == "--snapshot") {
      options.snapshot = need("--snapshot");
    } else if (arg == "--motion") {
      options.motion = need("--motion");
    } else if (arg == "--ros") {
      options.ros = true;
    } else if (arg == "--check") {
      options.check = true;
    } else if (arg.find(":=") != std::string::npos) {
      // ROS remappings such as __name:= and __log:=, added by roslaunch.
      options.remappings.push_back(arg);
    } else {
      std::cerr << "unknown argument " << arg << "\n";
      options.help = true;
    }
  }
  lidar_sim::MotionMode motion = lidar_sim::MotionMode::Circle;
  if (!options.motion.empty() && !parseMotion(options.motion, motion)) {
    std::cerr << "--motion must be static, circle or drone\n";
    options.help = true;
  }
  if (options.ros && !lidar_sim::MainWindow::rosAvailable()) {
    std::cerr << "--ros needs a viewer built with ROS (catkin build in a sourced workspace)\n";
    return 2;
  }
  if (options.help) {
    printHelp();
    return 2;
  }
#ifdef LIDAR_SIM_VIEWER_ROS
  lidar_sim::RosBridge::setRemappings(options.remappings);
#endif
  if (options.check) {
    return runCheck(options.world, options.lidar, options.params);
  }

  QSurfaceFormat format;
  format.setDepthBufferSize(24);
  format.setVersion(3, 3);
  format.setProfile(QSurfaceFormat::CoreProfile);
  format.setSamples(4);
  QSurfaceFormat::setDefaultFormat(format);

#if QT_VERSION < QT_VERSION_CHECK(6, 0, 0)
  QApplication::setAttribute(Qt::AA_EnableHighDpiScaling);
#endif
  QApplication app(argc, argv);
  app.setApplicationName("lidar_sim_viewer");
  app.setStyle("Fusion");

  // Ctrl+C, and the SIGINT of roslaunch, close the window so ROS shuts down cleanly.
  std::signal(SIGINT, requestQuit);
  std::signal(SIGTERM, requestQuit);
  auto* quit_poll = new QTimer(&app);
  QObject::connect(quit_poll, &QTimer::timeout, &app, [] {
    if (g_quit != 0) {
      QApplication::quit();
    }
  });
  quit_poll->start(100);

  lidar_sim::MainWindow window;
  window.resize(1280, 800);
  window.show();
  window.loadFiles(QString::fromStdString(options.world), QString::fromStdString(options.lidar),
                   QString::fromStdString(options.params));
  if (!options.motion.empty()) {
    window.setMotionMode(motion);
  }
  if (options.ros && !window.startRos()) {
    return 1;
  }

  if (!options.snapshot.empty()) {
    QElapsedTimer elapsed;
    elapsed.start();
    auto* timer = new QTimer(&app);
    QObject::connect(timer, &QTimer::timeout, &app, [&] {
      if (window.scanRevision() > 0) {
        timer->stop();
        QTimer::singleShot(400, &app, [&] {
          const QImage image = window.grabView();
          const bool saved = !image.isNull() && image.save(QString::fromStdString(options.snapshot));
          if (!saved || window.validPoints() < 100) {
            std::cerr << "snapshot failed (points=" << window.validPoints() << ")\n";
            app.exit(1);
            return;
          }
          std::cout << "wrote " << options.snapshot << " (" << image.width() << "x" << image.height()
                    << "), points=" << window.validPoints() << "\n";
          app.exit(0);
        });
      } else if (elapsed.elapsed() > 30000) {
        std::cerr << "timed out waiting for the first scan\n";
        app.exit(1);
      }
    });
    timer->start(100);
  }
  return app.exec();
}
