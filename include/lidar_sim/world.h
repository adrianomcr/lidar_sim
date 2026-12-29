#ifndef LIDAR_SIM_WORLD_H
#define LIDAR_SIM_WORLD_H

#include <memory>
#include <vector>

#include <Eigen/Core>

#include "lidar_sim/geometry/primitive.h"

namespace lidar_sim {

/// Collection of primitives that make up the simulated scene.
/// See world_file.h to build one from a world file.
class World {
 public:
  void add(std::unique_ptr<Primitive> primitive) { primitives_.push_back(std::move(primitive)); }

  /// Distance to the closest primitive along the ray, or kNoHit.
  /// @param origin    Ray origin in the world frame.
  /// @param direction Unit ray direction in the world frame.
  double castRay(const Eigen::Vector3d& origin, const Eigen::Vector3d& direction) const;

  /// Closest hit. `reflectivity` is 1 for a 100% Lambertian surface, and is unused on a miss.
  struct RayHit {
    double distance = kNoHit;
    double reflectivity = 1.0;
  };
  RayHit closestHit(const Eigen::Vector3d& origin, const Eigen::Vector3d& direction) const;

  std::size_t size() const { return primitives_.size(); }

 private:
  std::vector<std::unique_ptr<Primitive>> primitives_;
};

}  // namespace lidar_sim

#endif  // LIDAR_SIM_WORLD_H
