#ifndef LIDAR_SIM_ROS_PARAMS_H
#define LIDAR_SIM_ROS_PARAMS_H

#include <stdexcept>
#include <string>

#include <ros/node_handle.h>
#include <yaml-cpp/yaml.h>

namespace lidar_sim {

/// Reads a parameter that must exist on the parameter server.
/// @throws std::runtime_error naming the fully resolved parameter if it is missing or mistyped.
template <typename T>
T getRequiredParam(const ros::NodeHandle& nh, const std::string& name) {
  T value;
  if (!nh.getParam(name, value)) {
    throw std::runtime_error("Missing or invalid parameter '" + nh.resolveName(name) +
                             "'. Is config/params.yaml loaded?");
  }
  return value;
}

/// Every parameter under the namespace of `nh`, as a YAML map. The parsers in sim_config.h read
/// it, so the nodes accept the same parameters as the standalone viewer.
/// @throws std::runtime_error if the namespace holds no parameters.
YAML::Node getNamespaceParams(const ros::NodeHandle& nh);

/// Prefix naming parameters of `nh` in error messages, such as "/sim_lidar/".
std::string paramPath(const ros::NodeHandle& nh);

}  // namespace lidar_sim

#endif  // LIDAR_SIM_ROS_PARAMS_H
