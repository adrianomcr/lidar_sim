#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "lidar_sim/gpu_mesh_scanner.h"
#include "lidar_sim/lidar_scanner.h"
#include "lidar_sim/triangle_mesh.h"

namespace {

int g_failures = 0;

void expect(bool ok, const std::string& message) {
  if (!ok) {
    std::cerr << message << "\n";
    ++g_failures;
  }
}

lidar_sim::TriangleMesh wall() {
  lidar_sim::TriangleMesh mesh;
  mesh.vertices = {
      {5.0f, -50.0f, -50.0f},
      {5.0f, 50.0f, -50.0f},
      {5.0f, 50.0f, 50.0f},
      {5.0f, -50.0f, 50.0f},
  };
  mesh.triangles = {{0, 1, 2}, {0, 2, 3}};
  return mesh;
}

void writeAscii(const std::string& path) {
  std::ofstream out(path);
  out << "ply\nformat ascii 1.0\n"
      << "element vertex 4\n"
      << "property float x\nproperty float y\nproperty float z\n"
      << "property uchar red\nproperty uchar green\nproperty uchar blue\n"
      << "element face 1\n"
      << "property list uchar int vertex_indices\n"
      << "end_header\n"
      << "5 -50 -50 10 20 30\n"
      << "5 50 -50 10 20 30\n"
      << "5 50 50 10 20 30\n"
      << "5 -50 50 10 20 30\n"
      << "4 0 1 2 3\n";
}

void writeBinary(const std::string& path) {
  std::ofstream out(path, std::ios::binary);
  out << "ply\nformat binary_little_endian 1.0\n"
      << "element vertex 4\nproperty float x\nproperty float y\nproperty float z\n"
      << "element face 2\nproperty list uchar int vertex_indices\nend_header\n";
  const float vertices[4][3] = {
      {5.0f, -50.0f, -50.0f},
      {5.0f, 50.0f, -50.0f},
      {5.0f, 50.0f, 50.0f},
      {5.0f, -50.0f, 50.0f},
  };
  out.write(reinterpret_cast<const char*>(vertices), sizeof(vertices));
  const auto face = [](std::ostream& stream, unsigned char n, int a, int b, int c) {
    stream.write(reinterpret_cast<const char*>(&n), 1);
    stream.write(reinterpret_cast<const char*>(&a), 4);
    stream.write(reinterpret_cast<const char*>(&b), 4);
    stream.write(reinterpret_cast<const char*>(&c), 4);
  };
  face(out, 3, 0, 1, 2);
  face(out, 3, 0, 2, 3);
}

lidar_sim::LidarConfig beams() {
  lidar_sim::LidarConfig config;
  config.scan_rate = 10.0;
  config.num_azimuth_steps = 8;
  config.num_rings = 1;
  config.elevations = {0.0};
  config.azimuth_offset = 0.0;
  config.counterclockwise = true;
  config.min_range = 0.1;
  config.max_range = 100.0;
  config.range_noise_stddev = 0.0;
  config.num_threads = 1;
  return config;
}

}  // namespace

int main() {
  const lidar_sim::TriangleMesh mesh = wall();
  const lidar_sim::MeshBvh bvh = lidar_sim::buildMeshBvh(mesh);
  const float straight = lidar_sim::castMeshRay(bvh, Eigen::Vector3f(0.0f, 2.0f, 0.0f), Eigen::Vector3f::UnitX());
  expect(std::abs(straight - 5.0f) < 1.0e-3f, "CPU ray at the wall is " + std::to_string(straight));
  const float miss = lidar_sim::castMeshRay(bvh, Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitY());
  expect(!std::isfinite(miss), "a ray parallel to the wall should miss");

  writeAscii("/tmp/lidar_sim_wall_ascii.ply");
  writeBinary("/tmp/lidar_sim_wall_binary.ply");
  const lidar_sim::TriangleMesh ascii = lidar_sim::loadTriangleMesh("/tmp/lidar_sim_wall_ascii.ply");
  const lidar_sim::TriangleMesh binary = lidar_sim::loadTriangleMesh("/tmp/lidar_sim_wall_binary.ply");
  expect(ascii.triangles.size() == 2, "ASCII quad should become 2 triangles");
  expect(binary.triangles.size() == 2, "binary PLY should keep 2 triangles");
  expect(lidar_sim::isTriangleMeshPath("Room.PLY"), ".PLY is a mesh path");
  expect(!lidar_sim::isTriangleMeshPath("room.yaml"), "yaml is not a mesh path");

  std::string reason;
  if (!lidar_sim::GpuMeshScanner::available(&reason)) {
    std::cout << "CPU mesh checks passed; GPU skipped (" << reason << ")\n";
    return g_failures == 0 ? 0 : 1;
  }

  lidar_sim::GpuMeshScanner gpu(mesh);
  lidar_sim::LidarScanner scanner(beams());
  const Eigen::Vector3d sensor(0.0, 2.0, 0.0);
  std::vector<lidar_sim::LidarReturn> returns;
  gpu.scan(scanner, sensor, Eigen::Quaterniond::Identity(), returns);
  expect(returns[0].valid && std::abs(returns[0].distance - 5.0f) < 1.0e-2f,
         "frozen +x beam should hit at 5 m, got " + std::to_string(returns[0].distance));
  expect(std::abs(returns[0].azimuth) < 1.0e-5f, "column 0 azimuth should be 0");
  expect(returns[0].time == 0.0, "column 0 fires at time 0");

  const double period = 1.0 / scanner.config().scan_rate;
  std::vector<lidar_sim::TimedPose> poses(2);
  poses[1].time = period;
  poses[1].position = Eigen::Vector3d(1.0, 2.0, 0.0);
  poses[0].position = sensor;
  gpu.scan(scanner, poses, returns);

  std::vector<lidar_sim::FiringColumn> columns;
  scanner.firingColumns(poses, columns);
  const std::vector<Eigen::Vector3d>& directions = scanner.beamDirections();
  for (int column = 0; column < scanner.config().num_azimuth_steps; ++column) {
    const Eigen::Vector3f origin = columns[static_cast<std::size_t>(column)].origin.cast<float>();
    const Eigen::Vector3f direction =
        (columns[static_cast<std::size_t>(column)].rotation * directions[static_cast<std::size_t>(column)])
            .cast<float>();
    const float cpu = lidar_sim::castMeshRay(bvh, origin, direction);
    const lidar_sim::LidarReturn& hit = returns[static_cast<std::size_t>(column)];
    if (std::isfinite(cpu) && cpu > scanner.config().min_range && cpu < scanner.config().max_range) {
      expect(hit.valid && std::abs(hit.distance - cpu) < 2.0e-2f,
             "column " + std::to_string(column) + " GPU " + std::to_string(hit.distance) + " CPU " +
                 std::to_string(cpu));
    } else {
      expect(!hit.valid, "column " + std::to_string(column) + " should miss");
    }
  }
  const double column_dt = period / scanner.config().num_azimuth_steps;
  expect(std::abs(returns[1].time - column_dt) < 1.0e-9, "column 1 keeps its firing time");
  expect(returns[1].valid, "the 45 degree beam should still hit the wall");

  lidar_sim::LidarConfig frozen = beams();
  frozen.disable_skew = true;
  lidar_sim::LidarScanner still(frozen);
  gpu.scan(still, poses, returns);
  expect(returns[1].time == 0.0, "disable_skew stamps every point at 0");
  const double frozen_range = 5.0 / std::cos(M_PI / 4.0);
  expect(returns[1].valid && std::abs(returns[1].distance - frozen_range) < 2.0e-2,
         "disable_skew keeps the start pose, range " + std::to_string(returns[1].distance));

  lidar_sim::LidarConfig noisy = beams();
  noisy.range_noise_stddev = 0.02;
  lidar_sim::LidarScanner noisy_scanner(noisy);
  gpu.scan(noisy_scanner, sensor, Eigen::Quaterniond::Identity(), returns);
  expect(returns[0].valid, "a small range noise should keep the wall hit");
  const Eigen::Vector3d reconstructed = static_cast<double>(returns[0].distance) * noisy_scanner.beamDirections()[0];
  expect((returns[0].point - reconstructed).norm() < 1.0e-4, "the point is the noisy range along the beam");

  lidar_sim::TriangleMesh grid;
  constexpr int cells = 6;
  for (int z = 0; z <= cells; ++z) {
    for (int y = 0; y <= cells; ++y) {
      grid.vertices.emplace_back(5.0f, -50.0f + 100.0f * y / cells, -50.0f + 100.0f * z / cells);
    }
  }
  for (int z = 0; z < cells; ++z) {
    for (int y = 0; y < cells; ++y) {
      const int row = cells + 1;
      const int a = z * row + y;
      const int b = a + 1;
      const int c = a + row + 1;
      const int d = a + row;
      grid.triangles.emplace_back(a, b, c);
      grid.triangles.emplace_back(a, c, d);
    }
  }
  const lidar_sim::MeshBvh grid_bvh = lidar_sim::buildMeshBvh(grid);
  expect(grid_bvh.nodes.size() > 1, "a subdivided wall should have internal BVH nodes");
  lidar_sim::GpuMeshScanner grid_gpu(grid);
  lidar_sim::LidarScanner grid_scanner(beams());
  grid_gpu.scan(grid_scanner, poses, returns);
  std::vector<lidar_sim::FiringColumn> grid_columns;
  grid_scanner.firingColumns(poses, grid_columns);
  int grid_hits = 0;
  for (int column = 0; column < grid_scanner.config().num_azimuth_steps; ++column) {
    const Eigen::Vector3f origin = grid_columns[static_cast<std::size_t>(column)].origin.cast<float>();
    const Eigen::Vector3f direction = (grid_columns[static_cast<std::size_t>(column)].rotation *
                                       grid_scanner.beamDirections()[static_cast<std::size_t>(column)])
                                          .cast<float>();
    const float cpu = lidar_sim::castMeshRay(grid_bvh, origin, direction);
    const lidar_sim::LidarReturn& hit = returns[static_cast<std::size_t>(column)];
    if (!std::isfinite(cpu)) {
      expect(!hit.valid, "grid column " + std::to_string(column) + " should miss");
      continue;
    }
    ++grid_hits;
    expect(hit.valid && std::abs(hit.distance - cpu) < 2.0e-2f,
           "grid column " + std::to_string(column) + " GPU " + std::to_string(hit.distance) + " CPU " +
               std::to_string(cpu));
  }
  expect(grid_hits >= 2, "the moving sensor should hit the subdivided wall more than once");

  if (g_failures == 0) {
    std::cout << "mesh scan ok\n";
  }
  return g_failures == 0 ? 0 : 1;
}
