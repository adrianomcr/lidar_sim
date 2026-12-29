#include "lidar_sim/gpu_mesh_scanner.h"

#include <cmath>
#include <stdexcept>
#include <utility>

#ifdef LIDAR_SIM_HAS_CUDA
#include "gpu_scene.h"
#endif

namespace lidar_sim {
namespace {

std::string unavailableReason() {
#ifdef LIDAR_SIM_HAS_CUDA
  const char* reason = "no CUDA device is available";
  if (!gpu_detail::deviceAvailable(reason)) {
    return reason;
  }
  return {};
#else
  return "this build has no CUDA toolkit";
#endif
}

}  // namespace

struct GpuMeshScanner::Impl {
  TriangleMesh mesh;
  float default_reflectivity = 1.0f;
#ifdef LIDAR_SIM_HAS_CUDA
  gpu_detail::DeviceScene* scene = nullptr;
  ~Impl() { gpu_detail::freeScene(scene); }
#endif
};

bool GpuMeshScanner::available(std::string* reason) {
  const std::string why = unavailableReason();
  if (!why.empty()) {
    if (reason != nullptr) {
      *reason = why;
    }
    return false;
  }
  return true;
}

GpuMeshScanner::GpuMeshScanner(const TriangleMesh& mesh, float default_reflectivity)
    : impl_(std::make_unique<Impl>()) {
  std::string reason;
  if (!available(&reason)) {
    throw std::runtime_error("A triangle mesh is ray-cast on the GPU, and " + reason);
  }
  impl_->mesh = mesh;
  impl_->default_reflectivity = default_reflectivity;
#ifdef LIDAR_SIM_HAS_CUDA
  const MeshBvh bvh = buildMeshBvh(mesh);
  const int n_triangles = static_cast<int>(bvh.triangles.size());
  const int n_nodes = static_cast<int>(bvh.nodes.size());
  std::vector<float> triangles(static_cast<std::size_t>(n_triangles) * 9);
  std::vector<float> bmin(static_cast<std::size_t>(n_nodes) * 3);
  std::vector<float> bmax(static_cast<std::size_t>(n_nodes) * 3);
  std::vector<int> left(static_cast<std::size_t>(n_nodes));
  std::vector<int> right(static_cast<std::size_t>(n_nodes));
  std::vector<int> start(static_cast<std::size_t>(n_nodes));
  std::vector<int> count(static_cast<std::size_t>(n_nodes));
  for (int i = 0; i < n_triangles; ++i) {
    const MeshTriangle& triangle = bvh.triangles[static_cast<std::size_t>(i)];
    float* out = triangles.data() + static_cast<std::size_t>(i) * 9;
    out[0] = triangle.v0.x();
    out[1] = triangle.v0.y();
    out[2] = triangle.v0.z();
    out[3] = triangle.e1.x();
    out[4] = triangle.e1.y();
    out[5] = triangle.e1.z();
    out[6] = triangle.e2.x();
    out[7] = triangle.e2.y();
    out[8] = triangle.e2.z();
  }
  for (int i = 0; i < n_nodes; ++i) {
    const MeshBvh::Node& node = bvh.nodes[static_cast<std::size_t>(i)];
    bmin[static_cast<std::size_t>(3 * i)] = node.bmin.x();
    bmin[static_cast<std::size_t>(3 * i + 1)] = node.bmin.y();
    bmin[static_cast<std::size_t>(3 * i + 2)] = node.bmin.z();
    bmax[static_cast<std::size_t>(3 * i)] = node.bmax.x();
    bmax[static_cast<std::size_t>(3 * i + 1)] = node.bmax.y();
    bmax[static_cast<std::size_t>(3 * i + 2)] = node.bmax.z();
    left[static_cast<std::size_t>(i)] = node.left;
    right[static_cast<std::size_t>(i)] = node.right;
    start[static_cast<std::size_t>(i)] = node.start;
    count[static_cast<std::size_t>(i)] = node.count;
  }
  impl_->scene = gpu_detail::uploadScene(triangles.data(), bvh.indices.data(), bmin.data(), bmax.data(),
                                         left.data(), right.data(), start.data(), count.data(), n_triangles,
                                         n_nodes);
#else
  (void)mesh;
#endif
}

GpuMeshScanner::~GpuMeshScanner() = default;

void GpuMeshScanner::setDefaultReflectivity(float reflectivity) {
  impl_->default_reflectivity = reflectivity;
}

void GpuMeshScanner::scan(LidarScanner& scanner, const std::vector<TimedPose>& poses,
                          std::vector<LidarReturn>& returns) {
#ifdef LIDAR_SIM_HAS_CUDA
  std::vector<FiringColumn> columns;
  scanner.firingColumns(poses, columns);
  const std::vector<Eigen::Vector3d>& beams = scanner.beamDirections();
  const int n_columns = static_cast<int>(columns.size());
  const int n_rings = scanner.config().num_rings;
  if (n_columns * n_rings != static_cast<int>(beams.size())) {
    throw std::logic_error("LiDAR beam count does not match the firing columns");
  }
  std::vector<float> origins(static_cast<std::size_t>(n_columns) * 3);
  std::vector<float> rotations(static_cast<std::size_t>(n_columns) * 9);
  std::vector<float> directions(beams.size() * 3);
  for (int i = 0; i < n_columns; ++i) {
    const FiringColumn& column = columns[static_cast<std::size_t>(i)];
    origins[static_cast<std::size_t>(3 * i)] = static_cast<float>(column.origin.x());
    origins[static_cast<std::size_t>(3 * i + 1)] = static_cast<float>(column.origin.y());
    origins[static_cast<std::size_t>(3 * i + 2)] = static_cast<float>(column.origin.z());
    const Eigen::Matrix3f rotation = column.rotation.cast<float>();
    for (int k = 0; k < 9; ++k) {
      rotations[static_cast<std::size_t>(9 * i + k)] = rotation.data()[k];
    }
  }
  for (std::size_t i = 0; i < beams.size(); ++i) {
    directions[3 * i] = static_cast<float>(beams[i].x());
    directions[3 * i + 1] = static_cast<float>(beams[i].y());
    directions[3 * i + 2] = static_cast<float>(beams[i].z());
  }
  std::vector<float> ranges(beams.size(), -1.0f);
  std::vector<float> bary_u(beams.size(), 0.0f);
  std::vector<float> bary_v(beams.size(), 0.0f);
  std::vector<int> hit_triangle(beams.size(), -1);
  gpu_detail::castScene(impl_->scene, origins.data(), rotations.data(), directions.data(), n_columns, n_rings,
                        ranges.data(), bary_u.data(), bary_v.data(), hit_triangle.data());
  std::vector<double> distances(ranges.size());
  std::vector<double> reflectivities(ranges.size(), static_cast<double>(impl_->default_reflectivity));
  for (std::size_t i = 0; i < ranges.size(); ++i) {
    if (ranges[i] < 0.0f) {
      distances[i] = -1.0;
      continue;
    }
    distances[i] = static_cast<double>(ranges[i]);
    reflectivities[i] = static_cast<double>(meshReflectivity(impl_->mesh, hit_triangle[i], bary_u[i], bary_v[i],
                                                             impl_->default_reflectivity));
  }
  scanner.writeReturns(distances, returns, &reflectivities);
#else
  (void)scanner;
  (void)poses;
  (void)returns;
  throw std::runtime_error("A triangle mesh is ray-cast on the GPU, and this build has no CUDA toolkit");
#endif
}

void GpuMeshScanner::scan(LidarScanner& scanner, const Eigen::Vector3d& position,
                          const Eigen::Quaterniond& orientation, std::vector<LidarReturn>& returns) {
  TimedPose pose;
  pose.position = position;
  pose.orientation = orientation;
  scan(scanner, std::vector<TimedPose>{pose}, returns);
}

}  // namespace lidar_sim
