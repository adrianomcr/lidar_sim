#include "lidar_sim/world_file.h"

#include <cmath>
#include <memory>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

#include "lidar_sim/geometry/cone.h"
#include "lidar_sim/geometry/cylinder.h"
#include "lidar_sim/geometry/ellipsoid.h"
#include "lidar_sim/geometry/plane.h"
#include "lidar_sim/geometry/sphere.h"
#include "lidar_sim/math_utils.h"

namespace lidar_sim {

namespace {

/// Prefixes errors with the object they come from, so bad entries are easy to find.
std::runtime_error objectError(std::size_t index, const std::string& description,
                               const std::string& message) {
  std::string name = "objects[" + std::to_string(index) + "]";
  if (!description.empty()) {
    name += " (" + description + ")";
  }
  return std::runtime_error(name + ": " + message);
}

Eigen::Vector3d readVector3(const YAML::Node& node) {
  if (!node.IsSequence() || node.size() != 3) {
    throw std::runtime_error("expected a list of 3 numbers");
  }
  return Eigen::Vector3d(node[0].as<double>(), node[1].as<double>(), node[2].as<double>());
}

Eigen::Vector3d readVector3(const YAML::Node& object, const std::string& key) {
  if (!object[key]) {
    throw std::runtime_error("missing '" + key + "'");
  }
  try {
    return readVector3(object[key]);
  } catch (const std::exception& e) {
    throw std::runtime_error("'" + key + "': " + e.what());
  }
}

double readPositive(const YAML::Node& object, const std::string& key) {
  if (!object[key]) {
    throw std::runtime_error("missing '" + key + "'");
  }
  const double value = object[key].as<double>();
  if (!(value > 0.0)) {
    throw std::runtime_error("'" + key + "' must be positive");
  }
  return value;
}

PrimitiveSpec::Type readType(const YAML::Node& object) {
  if (!object["type"]) {
    throw std::runtime_error("missing 'type'");
  }
  const std::string type = object["type"].as<std::string>();
  if (type == "plane") {
    return PrimitiveSpec::Type::Plane;
  }
  if (type == "sphere") {
    return PrimitiveSpec::Type::Sphere;
  }
  if (type == "cylinder") {
    return PrimitiveSpec::Type::Cylinder;
  }
  if (type == "cone") {
    return PrimitiveSpec::Type::Cone;
  }
  if (type == "ellipsoid") {
    return PrimitiveSpec::Type::Ellipsoid;
  }
  throw std::runtime_error("unknown type '" + type + "'");
}

std::vector<PrimitiveSpec::Constraint> readConstraints(const YAML::Node& object) {
  std::vector<PrimitiveSpec::Constraint> result;
  const YAML::Node constraints = object["plane_constraints"];
  if (!constraints) {
    return result;
  }
  if (!constraints.IsSequence()) {
    throw std::runtime_error("'plane_constraints' must be a list");
  }
  for (const YAML::Node& node : constraints) {
    PrimitiveSpec::Constraint constraint;
    constraint.normal = readVector3(node, "normal");
    constraint.point = readVector3(node, "point");
    if (constraint.normal.norm() == 0.0) {
      throw std::runtime_error("plane constraint normal must be non-zero");
    }
    result.push_back(constraint);
  }
  return result;
}

PrimitiveSpec readObject(const YAML::Node& object) {
  PrimitiveSpec spec;
  spec.type = readType(object);
  spec.center = readVector3(object, "center");
  if (object["angles"]) {
    spec.orientation = quaternionFromRpy(readVector3(object, "angles"));
  }
  switch (spec.type) {
    case PrimitiveSpec::Type::Plane:
      break;
    case PrimitiveSpec::Type::Sphere:
    case PrimitiveSpec::Type::Cylinder:
      spec.radius = readPositive(object, "radius");
      break;
    case PrimitiveSpec::Type::Cone:
      spec.slope = readPositive(object, "slope");
      break;
    case PrimitiveSpec::Type::Ellipsoid:
      spec.size = readVector3(object, "size");
      if ((spec.size.array() <= 0.0).any()) {
        throw std::runtime_error("'size' must be positive");
      }
      break;
  }
  spec.constraints = readConstraints(object);
  if (object["reflectivity"]) {
    spec.reflectivity = object["reflectivity"].as<double>();
    if (!(spec.reflectivity >= 0.0) || !std::isfinite(spec.reflectivity)) {
      throw std::runtime_error("'reflectivity' must be zero or positive");
    }
  }
  return spec;
}

std::unique_ptr<Primitive> makePrimitive(const PrimitiveSpec& spec) {
  switch (spec.type) {
    case PrimitiveSpec::Type::Plane:
      return std::make_unique<Plane>(spec.center, spec.orientation);
    case PrimitiveSpec::Type::Sphere:
      return std::make_unique<Sphere>(spec.center, spec.orientation, spec.radius);
    case PrimitiveSpec::Type::Cylinder:
      return std::make_unique<Cylinder>(spec.center, spec.orientation, spec.radius);
    case PrimitiveSpec::Type::Cone:
      return std::make_unique<Cone>(spec.center, spec.orientation, spec.slope);
    case PrimitiveSpec::Type::Ellipsoid:
      return std::make_unique<Ellipsoid>(spec.center, spec.orientation, spec.size);
  }
  throw std::invalid_argument("unknown primitive type");
}

}  // namespace

std::vector<PrimitiveSpec> loadWorldSpec(const std::string& path) {
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::Exception& e) {
    throw std::runtime_error("Cannot read world file '" + path + "': " + e.what());
  }

  const YAML::Node objects = root["objects"];
  if (!objects || !objects.IsSequence()) {
    throw std::runtime_error("World file '" + path + "' must contain an 'objects' list");
  }

  std::vector<PrimitiveSpec> specs;
  specs.reserve(objects.size());
  for (std::size_t i = 0; i < objects.size(); ++i) {
    const YAML::Node object = objects[i];
    std::string description;
    try {
      if (object["description"]) {
        description = object["description"].as<std::string>();
      }
      specs.push_back(readObject(object));
      specs.back().description = description;
    } catch (const std::exception& e) {
      throw objectError(i, description, e.what());
    }
  }
  return specs;
}

World buildWorld(const std::vector<PrimitiveSpec>& objects) {
  World world;
  for (std::size_t i = 0; i < objects.size(); ++i) {
    const PrimitiveSpec& spec = objects[i];
    try {
      std::unique_ptr<Primitive> primitive = makePrimitive(spec);
      primitive->setReflectivity(spec.reflectivity);
      for (const PrimitiveSpec::Constraint& constraint : spec.constraints) {
        primitive->addPlaneConstraint(PlaneConstraint(constraint.normal, constraint.point));
      }
      world.add(std::move(primitive));
    } catch (const std::exception& e) {
      throw objectError(i, spec.description, e.what());
    }
  }
  return world;
}

World loadWorldFile(const std::string& path) { return buildWorld(loadWorldSpec(path)); }

}  // namespace lidar_sim
