#ifndef LIDAR_SIM_WORLD_FILE_H
#define LIDAR_SIM_WORLD_FILE_H

#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "lidar_sim/world.h"

namespace lidar_sim {

/// One object of a world file (see config/worlds/ for examples of the format).
///
/// The ray caster (`buildWorld`) and the viewer's tessellation read the same validated list,
/// so both always see the same scene.
struct PrimitiveSpec {
  enum class Type { Plane, Sphere, Cylinder, Cone, Ellipsoid };

  /// Half-space kept by a plane constraint, in the local frame of the primitive.
  struct Constraint {
    Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();  ///< Non-zero, not necessarily unit.
    Eigen::Vector3d point = Eigen::Vector3d::Zero();
  };

  Type type = Type::Plane;
  std::string description;
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();  ///< Local to world.
  double radius = 0.0;                                ///< Sphere and cylinder [m].
  double slope = 0.0;                                 ///< Cone.
  Eigen::Vector3d size = Eigen::Vector3d::Zero();     ///< Ellipsoid semi-axes [m].
  /// 1 is a 100% Lambertian target. Above 1 is a retroreflector. Defaults to 1.
  double reflectivity = 1.0;
  std::vector<Constraint> constraints;
};

/// Reads the objects of a world file and checks their parameters.
/// @throws std::runtime_error if the file cannot be read or an object is malformed.
std::vector<PrimitiveSpec> loadWorldSpec(const std::string& path);

/// Builds the ray-casting scene from a list of objects.
/// @throws std::runtime_error naming the object whose parameters are invalid.
World buildWorld(const std::vector<PrimitiveSpec>& objects);

/// `buildWorld(loadWorldSpec(path))`.
World loadWorldFile(const std::string& path);

}  // namespace lidar_sim

#endif  // LIDAR_SIM_WORLD_FILE_H
