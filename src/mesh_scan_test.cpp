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

void writePpm(const std::string& path, int width, int height, const unsigned char* rgb) {
  std::ofstream out(path, std::ios::binary);
  out << "P6\n" << width << " " << height << "\n255\n";
  out.write(reinterpret_cast<const char*>(rgb), static_cast<std::streamsize>(width * height * 3));
}

void expectThrow(const std::string& path, const std::string& message) {
  bool threw = false;
  try {
    lidar_sim::loadTriangleMesh(path);
  } catch (const std::runtime_error&) {
    threw = true;
  }
  expect(threw, message);
}

lidar_sim::TriangleMesh swatchMesh() {
  lidar_sim::TriangleMesh mesh;
  mesh.vertices = {{0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}};
  mesh.triangles = {{0, 1, 2}};
  lidar_sim::MeshImage image;
  image.width = 2;
  image.height = 2;
  // Top row is stored first: black, red, then green, white.
  image.rgb = {0, 0, 0, 255, 0, 0, 0, 255, 0, 255, 255, 255};
  mesh.images.push_back(std::move(image));
  lidar_sim::MeshMaterial material;
  material.diffuse = Eigen::Vector3f(0.2f, 0.4f, 0.6f);
  material.has_diffuse = true;
  material.image = 0;
  mesh.materials.push_back(material);
  mesh.triangle_material = {0};
  mesh.triangle_has_uv = {1};
  // Barycentric (u, v) maps onto the same texture coordinate.
  mesh.corner_uvs = {{0.0f, 0.0f}, {1.0f, 0.0f}, {0.0f, 1.0f}};
  return mesh;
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
  expect(lidar_sim::isTriangleMeshPath("room.OBJ"), ".OBJ is a mesh path");
  expect(!lidar_sim::isTriangleMeshPath("room.yaml"), "yaml is not a mesh path");
  expect(!lidar_sim::isTriangleMeshPath("room.mtl"), "a material library is not a mesh path");

  const float vertex_rho = (10.0f + 20.0f + 30.0f) / 3.0f / 255.0f;
  expect(ascii.vertex_colors.size() == 4, "ASCII PLY should keep vertex colors");
  expect(std::abs(lidar_sim::meshReflectivity(ascii, 0, 0.2f, 0.3f, 1.0f) - vertex_rho) < 1e-5f,
         "vertex color reflectivity is the average channel");
  expect(std::abs(lidar_sim::meshReflectivity(binary, 0, 0.2f, 0.3f, 0.35f) - 0.35f) < 1e-6f,
         "a mesh with no color uses the fallback reflectivity");

  {
    std::ofstream out("/tmp/lidar_sim_face_color.ply");
    out << "ply\nformat ascii 1.0\n"
        << "element vertex 3\nproperty float x\nproperty float y\nproperty float z\n"
        << "property uchar red\nproperty uchar green\nproperty uchar blue\n"
        << "element face 1\nproperty list uchar int vertex_indices\n"
        << "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n"
        << "0 0 0 255 255 255\n1 0 0 255 255 255\n0 1 0 255 255 255\n"
        << "3 0 1 2 255 0 0\n";
  }
  const lidar_sim::TriangleMesh face_color = lidar_sim::loadTriangleMesh("/tmp/lidar_sim_face_color.ply");
  expect(std::abs(lidar_sim::meshReflectivity(face_color, 0, 0.2f, 0.2f, 1.0f) - 1.0f / 3.0f) < 1e-5f,
         "face color should win over vertex color");

  {
    std::ofstream out("/tmp/lidar_sim_face_color_bin.ply", std::ios::binary);
    out << "ply\nformat binary_little_endian 1.0\n"
        << "element vertex 3\nproperty float x\nproperty float y\nproperty float z\n"
        << "element face 1\nproperty list uchar int vertex_indices\n"
        << "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
    const float vertices[3][3] = {{0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}};
    out.write(reinterpret_cast<const char*>(vertices), sizeof(vertices));
    const unsigned char count = 3;
    const int indices[3] = {0, 1, 2};
    const unsigned char rgb[3] = {0, 255, 0};
    out.write(reinterpret_cast<const char*>(&count), 1);
    out.write(reinterpret_cast<const char*>(indices), sizeof(indices));
    out.write(reinterpret_cast<const char*>(rgb), sizeof(rgb));
  }
  const lidar_sim::TriangleMesh binary_face = lidar_sim::loadTriangleMesh("/tmp/lidar_sim_face_color_bin.ply");
  expect(std::abs(lidar_sim::meshReflectivity(binary_face, 0, 0.1f, 0.1f, 1.0f) - 1.0f / 3.0f) < 1e-5f,
         "binary face color should map to reflectivity");

  {
    std::ofstream obj("/tmp/lidar_sim_flat.obj");
    std::ofstream mtl("/tmp/lidar_sim_flat.mtl");
    mtl << "newmtl flat\nKd 0.2 0.4 0.6\n";
    obj << "mtllib lidar_sim_flat.mtl\n"
        << "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\n"
        << "usemtl flat\nf 1 2 3 4\nf -4 -2 -1\n";
  }
  const lidar_sim::TriangleMesh flat = lidar_sim::loadTriangleMesh("/tmp/lidar_sim_flat.obj");
  expect(flat.triangles.size() == 3, "an OBJ quad fans into two triangles, plus one more face");
  expect(std::abs(lidar_sim::meshReflectivity(flat, 0, 0.2f, 0.2f, 0.9f) - 0.4f) < 1e-5f,
         "OBJ Kd should become reflectivity when there is no texture");
  const Eigen::Vector3i last = flat.triangles.back();
  expect(last.x() == 0 && last.y() == 2 && last.z() == 3, "negative OBJ indices count from the end");

  {
    const unsigned char rgb[12] = {0, 0, 0, 255, 0, 0, 0, 255, 0, 255, 255, 255};
    writePpm("/tmp/lidar_sim_swatch.ppm", 2, 2, rgb);
    std::ofstream mtl("/tmp/lidar_sim_swatch.mtl");
    std::ofstream obj("/tmp/lidar_sim_swatch.obj");
    mtl << "newmtl painted\nKd 0.2 0.4 0.6\nmap_Kd lidar_sim_swatch.ppm\n";
    obj << "mtllib lidar_sim_swatch.mtl\n"
        << "v 0 0 0 1 0 0\nv 1 0 0 1 0 0\nv 0 1 0 1 0 0\n"
        << "vt 0 0\nvt 1 0\nvt 0 1\n"
        << "usemtl painted\nf 1/1 2/2 3/3\n";
    std::ofstream missing("/tmp/lidar_sim_missing.obj");
    std::ofstream missing_mtl("/tmp/lidar_sim_missing.mtl");
    missing_mtl << "newmtl gone\nmap_Kd does_not_exist.png\n";
    missing << "mtllib lidar_sim_missing.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\nusemtl gone\nf 1 2 3\n";
  }
  const lidar_sim::TriangleMesh painted = lidar_sim::loadTriangleMesh("/tmp/lidar_sim_swatch.obj");
  expect(std::abs(lidar_sim::meshReflectivity(painted, 0, 0.75f, 0.25f, 0.5f) - 1.0f) < 1e-4f,
         "texture sample at the white texel should be full reflectivity");
  expect(std::abs(lidar_sim::meshReflectivity(painted, 0, 0.25f, 0.75f, 0.5f) - 0.0f) < 1e-4f,
         "texture sample at the black texel should be zero reflectivity");
  expect(std::abs(lidar_sim::meshReflectivity(painted, 0, 0.25f, 0.25f, 0.5f) - 1.0f / 3.0f) < 1e-3f,
         "texture sample at the green texel should be one third");
  expectThrow("/tmp/lidar_sim_missing.obj", "a missing texture should fail the load");

  const lidar_sim::TriangleMesh swatch = swatchMesh();
  expect(lidar_sim::meshTextureIndex(swatch, 0) == 0, "the swatch triangle is textured");
  expect(std::abs(lidar_sim::meshReflectivity(swatch, 0, 0.75f, 0.25f, 2.0f) -
                  lidar_sim::meshReflectivity(painted, 0, 0.75f, 0.25f, 2.0f)) < 1e-4f,
         "an in-memory texture matches the loaded OBJ texture");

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

  lidar_sim::TriangleMesh colored = wall();
  colored.face_colors = {{1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
  const lidar_sim::MeshBvh colored_bvh = lidar_sim::buildMeshBvh(colored);
  lidar_sim::GpuMeshScanner colored_gpu(colored, 2.0f);
  lidar_sim::LidarScanner color_scanner(beams());
  colored_gpu.scan(color_scanner, sensor, Eigen::Quaterniond::Identity(), returns);
  const lidar_sim::MeshHit colored_hit =
      lidar_sim::castMeshRayHit(colored_bvh, Eigen::Vector3f(0.0f, 2.0f, 0.0f), Eigen::Vector3f::UnitX());
  const float colored_rho =
      lidar_sim::meshReflectivity(colored, colored_hit.triangle, colored_hit.u, colored_hit.v, 2.0f);
  expect(colored_hit.triangle == 0 && std::abs(colored_rho - 1.0f / 3.0f) < 1e-5f,
         "the forward beam should hit the red triangle");
  expect(returns[0].valid && std::abs(returns[0].surface_reflectivity - colored_rho) < 1e-4f,
         "GPU face color reflectivity is " + std::to_string(returns[0].surface_reflectivity));

  lidar_sim::GpuMeshScanner plain_gpu(wall());
  plain_gpu.setDefaultReflectivity(0.35f);
  plain_gpu.scan(color_scanner, sensor, Eigen::Quaterniond::Identity(), returns);
  expect(returns[0].valid && std::abs(returns[0].surface_reflectivity - 0.35f) < 1e-5f,
         "an uncolored mesh uses default reflectivity");

  lidar_sim::TriangleMesh textured = wall();
  textured.images = swatch.images;
  textured.materials = swatch.materials;
  textured.triangle_material = {0, 0};
  textured.triangle_has_uv = {1, 1};
  textured.corner_uvs = {{0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 1.0f}};
  const lidar_sim::MeshBvh textured_bvh = lidar_sim::buildMeshBvh(textured);
  const lidar_sim::MeshHit textured_hit =
      lidar_sim::castMeshRayHit(textured_bvh, Eigen::Vector3f(0.0f, 2.0f, 0.0f), Eigen::Vector3f::UnitX());
  const float textured_rho =
      lidar_sim::meshReflectivity(textured, textured_hit.triangle, textured_hit.u, textured_hit.v, 2.0f);
  lidar_sim::GpuMeshScanner textured_gpu(textured, 2.0f);
  textured_gpu.scan(color_scanner, sensor, Eigen::Quaterniond::Identity(), returns);
  expect(textured_rho < 1.01f, "the texture sample should replace the fallback");
  expect(returns[0].valid && std::abs(returns[0].surface_reflectivity - textured_rho) < 2.0e-2f,
         "GPU texture reflectivity " + std::to_string(returns[0].surface_reflectivity) + " vs CPU " +
             std::to_string(textured_rho));

  if (g_failures == 0) {
    std::cout << "mesh scan ok\n";
  }
  return g_failures == 0 ? 0 : 1;
}
