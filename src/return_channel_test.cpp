#include <cmath>
#include <iostream>
#include <memory>
#include <string>

#include "lidar_sim/geometry/sphere.h"
#include "lidar_sim/return_channel.h"
#include "lidar_sim/sim_config.h"
#include "lidar_sim/world.h"

namespace {

int g_failures = 0;

void expect(bool ok, const std::string& message) {
  if (!ok) {
    std::cerr << message << "\n";
    ++g_failures;
  }
}

void testScales() {
  lidar_sim::ReturnChannel signal;
  signal.scale = 65535;
  signal.reference_range = 1.0;
  signal.minimum = 0;
  signal.maximum = 65535;
  expect(std::abs(lidar_sim::channelValue(signal, 1.0, 1.0, true) - 65535.0) < 1e-6,
         "a full target at the reference range should read the signal scale");
  expect(std::abs(lidar_sim::channelValue(signal, 1.0, 2.0, true) - 65535.0 / 4.0) < 1e-6,
         "signal should fall with the square of range");
  expect(lidar_sim::channelValue(signal, 4.0, 0.1, true) == 65535.0,
         "signal should clamp at its maximum");

  lidar_sim::ReturnChannel reflectivity;
  reflectivity.scale = 255;
  reflectivity.minimum = 1;
  reflectivity.maximum = 65535;
  expect(std::abs(lidar_sim::channelValue(reflectivity, 0.8, 30.0, false) - 204.0) < 1e-6,
         "reflectivity should ignore range");
  expect(lidar_sim::channelValue(reflectivity, 0.0, 5.0, false) == 1.0,
         "reflectivity should clamp at its minimum");
  expect(lidar_sim::channelValue(reflectivity, 2.0, 5.0, false) == 510.0,
         "a retroreflector should pass 255");
}

void testSurface() {
  lidar_sim::World world;
  auto sphere = std::make_unique<lidar_sim::Sphere>(Eigen::Vector3d(0, 0, 0),
                                                    Eigen::Quaterniond::Identity(), 1.0);
  sphere->setReflectivity(0.25);
  world.add(std::move(sphere));
  const lidar_sim::World::RayHit hit =
      world.closestHit(Eigen::Vector3d(0, 0, 5), Eigen::Vector3d(0, 0, -1));
  expect(std::abs(hit.distance - 4.0) < 1e-9, "ray should hit the sphere");
  expect(std::abs(hit.reflectivity - 0.25) < 1e-12, "hit should carry the surface reflectivity");
}

void testModelFile() {
  const lidar_sim::LidarModel ouster =
      lidar_sim::loadLidarModel("config/lidars/ouster_os0_64.yaml");
  expect(ouster.signal.enabled && ouster.signal.field == "intensity" && ouster.signal.datatype == 7,
         "Ouster signal should be float32 intensity");
  expect(ouster.reflectivity.enabled && ouster.reflectivity.field == "reflectivity" &&
             ouster.reflectivity.datatype == 4 && ouster.reflectivity.scale == 255.0,
         "Ouster reflectivity should be uint16 scaled to 255");
  expect(ouster.publish_ring, "Ouster should publish ring");

  const lidar_sim::LidarModel velodyne =
      lidar_sim::loadLidarModel("config/lidars/velodyne_vlp16.yaml");
  expect(!velodyne.signal.enabled, "Velodyne publishes no raw signal field");
  expect(velodyne.reflectivity.enabled && velodyne.reflectivity.field == "intensity" &&
             velodyne.reflectivity.datatype == 7 && velodyne.reflectivity.scale == 100.0 &&
             velodyne.reflectivity.maximum == 255.0,
         "Velodyne intensity should be the calibrated reflectivity");
  expect(velodyne.publish_ring, "Velodyne should publish ring");
}

}  // namespace

int main() {
  testScales();
  testSurface();
  testModelFile();
  if (g_failures == 0) {
    std::cout << "return_channel_test: all checks passed\n";
    return 0;
  }
  std::cerr << "return_channel_test: " << g_failures << " check(s) failed\n";
  return 1;
}
