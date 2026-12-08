#ifndef LIDAR_SIM_GPU_MESH_SCANNER_H
#define LIDAR_SIM_GPU_MESH_SCANNER_H

#include <memory>
#include <string>
#include <vector>

#include "lidar_sim/lidar_scanner.h"
#include "lidar_sim/triangle_mesh.h"

namespace lidar_sim {

/// Casts one LiDAR revolution against a triangle mesh on the GPU.
///
/// The beams, per-column poses, skew, range limits and range noise are the `LidarScanner`'s:
/// the device only returns a geometric distance per beam. A YAML world does not use this class.
class GpuMeshScanner {
 public:
  /// False when this binary was built without CUDA, or no device is visible.
  /// `reason` then says which, when it is not null.
  static bool available(std::string* reason = nullptr);

  /// Uploads `mesh`. @throws std::runtime_error when no device can take the mesh.
  explicit GpuMeshScanner(const TriangleMesh& mesh);
  ~GpuMeshScanner();

  GpuMeshScanner(const GpuMeshScanner&) = delete;
  GpuMeshScanner& operator=(const GpuMeshScanner&) = delete;

  /// One revolution. `poses` follows the same rules as `LidarScanner::scan`.
  void scan(LidarScanner& scanner, const std::vector<TimedPose>& poses,
            std::vector<LidarReturn>& returns);
  /// One revolution with the sensor frozen at the given pose.
  void scan(LidarScanner& scanner, const Eigen::Vector3d& position,
            const Eigen::Quaterniond& orientation, std::vector<LidarReturn>& returns);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace lidar_sim

#endif  // LIDAR_SIM_GPU_MESH_SCANNER_H
