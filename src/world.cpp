#include "lidar_sim/world.h"

#include <algorithm>

namespace lidar_sim {

double World::castRay(const Eigen::Vector3d& origin, const Eigen::Vector3d& direction) const {
  double closest = kNoHit;
  for (const auto& primitive : primitives_) {
    closest = std::min(closest, primitive->intersect(origin, direction));
  }
  return closest;
}

}  // namespace lidar_sim
