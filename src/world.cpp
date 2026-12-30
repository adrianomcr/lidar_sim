#include "lidar_sim/world.h"

#include <algorithm>

namespace lidar_sim {

double World::castRay(const Eigen::Vector3d& origin, const Eigen::Vector3d& direction) const {
  return closestHit(origin, direction).distance;
}

World::RayHit World::closestHit(const Eigen::Vector3d& origin,
                                const Eigen::Vector3d& direction) const {
  RayHit closest;
  for (const auto& primitive : primitives_) {
    const double distance = primitive->intersect(origin, direction);
    if (distance < closest.distance) {
      closest.distance = distance;
      closest.reflectivity = primitive->reflectivity();
    }
  }
  return closest;
}

}  // namespace lidar_sim
