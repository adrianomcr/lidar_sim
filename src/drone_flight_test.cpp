#include <cmath>
#include <functional>
#include <iostream>
#include <string>
#include <vector>

#include "lidar_sim/motion/drone_simulator.h"

namespace {

int g_failures = 0;

void expect(bool ok, const std::string& message) {
  if (!ok) {
    std::cerr << message << "\n";
    ++g_failures;
  }
}

constexpr double kRate = 120.0;

lidar_sim::Waypoint waypoint(double time, double x, double y, double z, double yaw_deg) {
  lidar_sim::Waypoint w;
  w.time = time;
  w.position = Eigen::Vector3d(x, y, z);
  w.yaw = yaw_deg * M_PI / 180.0;
  return w;
}

/// The defaults of config/params.yaml: hover 10 s at 2 m, then climb to 5 m.
lidar_sim::DroneSimulator::Config droneConfig(std::vector<lidar_sim::Waypoint> waypoints) {
  lidar_sim::DroneSimulator::Config config;
  config.gravity = 9.81;
  config.drag_coefficient = 0.1;
  config.hover_duration = 10.0;
  config.min_attitude_control_altitude = 5.0;
  config.initial_position = Eigen::Vector3d(0.0, 0.0, 2.0);
  config.controller.gravity = 9.81;
  config.controller.cruise_speed = 1.6666667;
  config.controller.distance_gain = 1.0;
  config.controller.velocity_gain = 1.5;
  config.controller.attitude_gain = 3.0;
  config.controller.max_thrust_to_weight = 1.3;
  config.controller.max_yaw_rate = 0.3;
  config.waypoints = std::move(waypoints);
  return config;
}

/// Flies until `until`, calling `at(drone, t)` before each step.
void fly(lidar_sim::DroneSimulator& drone, double from, double until,
         const std::function<void(lidar_sim::DroneSimulator&, double)>& at = {}) {
  const double dt = 1.0 / kRate;
  for (long i = std::lround(from * kRate) + 1; i <= std::lround(until * kRate); ++i) {
    const double t = static_cast<double>(i) * dt;
    if (at) {
      at(drone, t);
    }
    drone.step(t, dt);
  }
}

double distance(const lidar_sim::DroneSimulator& drone, const Eigen::Vector3d& point) {
  return (drone.state().position - point).norm();
}

double yawDeg(const lidar_sim::DroneSimulator& drone) {
  const Eigen::Vector3d x = drone.state().orientation * Eigen::Vector3d::UnitX();
  return std::atan2(x.y(), x.x()) * 180.0 / M_PI;
}

void testDefaultTakeOff() {
  lidar_sim::DroneSimulator drone(droneConfig({waypoint(0.0, -10.0, 10.0, 10.0, 0.0)}));
  fly(drone, 0.0, 9.0);
  expect(distance(drone, Eigen::Vector3d(0.0, 0.0, 2.0)) < 1e-3, "drone should hover at the start");
  double max_side = 0.0;
  fly(drone, 9.0, 13.0, [&](lidar_sim::DroneSimulator& d, double) {
    if (d.state().position.z() < 4.9) {
      max_side = std::max(max_side, d.state().position.head<2>().norm());
    }
  });
  expect(max_side < 1e-6, "drone should climb straight up below 5 m, drifted " +
                              std::to_string(max_side) + " m");
  fly(drone, 13.0, 40.0);
  expect(distance(drone, Eigen::Vector3d(-10.0, 10.0, 10.0)) < 0.1, "drone should reach (-10, 10, 10)");
}

void testMissionBelowClimbAltitude() {
  lidar_sim::DroneSimulator drone(droneConfig(
      {waypoint(0.0, 10.0, 0.0, 3.0, 0.0), waypoint(30.0, 10.0, 10.0, 3.0, 0.0)}));
  fly(drone, 0.0, 30.0);
  expect(distance(drone, Eigen::Vector3d(10.0, 0.0, 3.0)) < 0.1,
         "drone should reach a waypoint lower than the climb altitude");
  fly(drone, 30.0, 60.0);
  expect(distance(drone, Eigen::Vector3d(10.0, 10.0, 3.0)) < 0.1,
         "drone should fly between waypoints lower than the climb altitude");
}

void testDescentAfterTakeOff() {
  lidar_sim::DroneSimulator drone(droneConfig({waypoint(0.0, -10.0, 10.0, 10.0, -90.0),
                                               waypoint(20.0, 0.0, 10.0, 3.0, 0.0),
                                               waypoint(40.0, 10.0, 0.0, 3.0, 90.0)}));
  double max_speed = 0.0;
  fly(drone, 0.0, 40.0, [&](lidar_sim::DroneSimulator& d, double) {
    max_speed = std::max(max_speed, d.state().velocity.norm());
  });
  expect(distance(drone, Eigen::Vector3d(0.0, 10.0, 3.0)) < 0.1,
         "drone should hold a waypoint below the climb altitude");
  fly(drone, 40.0, 70.0, [&](lidar_sim::DroneSimulator& d, double) {
    max_speed = std::max(max_speed, d.state().velocity.norm());
  });
  expect(distance(drone, Eigen::Vector3d(10.0, 0.0, 3.0)) < 0.1, "drone should reach (10, 0, 3)");
  expect(max_speed < 2.0, "drone should not run away below the climb altitude, reached " +
                              std::to_string(max_speed) + " m/s");
}

void testGoalReleased() {
  const Eigen::Vector3d mission(-10.0, 10.0, 10.0);
  const lidar_sim::Waypoint goal = waypoint(0.0, 8.0, -6.0, 3.0, 0.0);

  // Released during hover_duration, while flying: no hover with a tilted, frozen attitude.
  lidar_sim::DroneSimulator early(droneConfig({waypoint(0.0, -10.0, 10.0, 10.0, 0.0)}));
  fly(early, 0.0, 1.0);
  early.setGoal(goal);
  fly(early, 1.0, 6.0);
  early.clearGoal();
  double max_speed = 0.0;
  fly(early, 6.0, 40.0, [&](lidar_sim::DroneSimulator& d, double) {
    max_speed = std::max(max_speed, d.state().velocity.norm());
  });
  expect(max_speed < 2.0, "a drone released during the hover should not drift, reached " +
                              std::to_string(max_speed) + " m/s");
  expect(distance(early, mission) < 0.1, "a drone released during the hover should fly the mission");

  // Released below the climb altitude: it flies to the waypoint, without climbing straight up.
  lidar_sim::DroneSimulator low(droneConfig({waypoint(0.0, -10.0, 10.0, 10.0, 0.0)}));
  fly(low, 0.0, 1.0);
  low.setGoal(goal);
  fly(low, 1.0, 30.0);
  expect(distance(low, goal.position) < 0.1, "drone should reach the goal at 3 m");
  low.clearGoal();
  fly(low, 30.0, 33.0);
  expect((low.state().position.head<2>() - goal.position.head<2>()).norm() > 1.0,
         "a drone released below the climb altitude should not climb straight up first");
  fly(low, 33.0, 60.0);
  expect(distance(low, mission) < 0.1, "a drone released below the climb altitude should fly the mission");
}

void testOppositeYawGoal() {
  lidar_sim::DroneSimulator::Config config = droneConfig({waypoint(0.0, 0.0, 0.0, 8.0, 0.0)});
  config.initial_position = Eigen::Vector3d(0.0, 0.0, 8.0);
  config.hover_duration = 0.0;
  for (const double yaw : {180.0, -180.0}) {
    lidar_sim::DroneSimulator drone(config);
    drone.setGoal(waypoint(0.0, 0.0, 0.0, 8.0, yaw));
    fly(drone, 0.0, 2.0);
    expect(std::abs(yawDeg(drone)) > 20.0, "drone should start turning to the opposite yaw at once");
    fly(drone, 2.0, 15.0);
    expect(std::abs(std::abs(yawDeg(drone)) - 180.0) < 0.5, "drone should face the opposite yaw");
  }
}

}  // namespace

int main() {
  testDefaultTakeOff();
  testMissionBelowClimbAltitude();
  testDescentAfterTakeOff();
  testGoalReleased();
  testOppositeYawGoal();
  if (g_failures == 0) {
    std::cout << "drone_flight_test: all checks passed\n";
    return 0;
  }
  std::cerr << "drone_flight_test: " << g_failures << " check(s) failed\n";
  return 1;
}
