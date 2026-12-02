#include "lidar_sim/ros/params.h"

#include <limits>
#include <sstream>

#include <XmlRpcValue.h>

namespace lidar_sim {

namespace {

YAML::Node toYaml(XmlRpc::XmlRpcValue& value, const std::string& name) {
  switch (value.getType()) {
    case XmlRpc::XmlRpcValue::TypeBoolean:
      return YAML::Node(static_cast<bool>(value));
    case XmlRpc::XmlRpcValue::TypeInt:
      return YAML::Node(static_cast<int>(value));
    case XmlRpc::XmlRpcValue::TypeDouble: {
      std::ostringstream text;
      text.precision(std::numeric_limits<double>::max_digits10);
      text << static_cast<double>(value);
      return YAML::Node(text.str());
    }
    case XmlRpc::XmlRpcValue::TypeString:
      return YAML::Node(static_cast<std::string>(value));
    case XmlRpc::XmlRpcValue::TypeArray: {
      YAML::Node sequence(YAML::NodeType::Sequence);
      for (int i = 0; i < value.size(); ++i) {
        sequence.push_back(toYaml(value[i], name + "[" + std::to_string(i) + "]"));
      }
      return sequence;
    }
    case XmlRpc::XmlRpcValue::TypeStruct: {
      YAML::Node map(YAML::NodeType::Map);
      for (auto& member : value) {
        map[member.first] = toYaml(member.second, name + "/" + member.first);
      }
      return map;
    }
    default:
      throw std::runtime_error("Parameter '" + name + "' has an unsupported type");
  }
}

}  // namespace

YAML::Node getNamespaceParams(const ros::NodeHandle& nh) {
  const std::string& name = nh.getNamespace();
  XmlRpc::XmlRpcValue value;
  if (!nh.getParam(name, value) || value.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
    throw std::runtime_error("No parameters under '" + name + "'. Is config/params.yaml loaded?");
  }
  return toYaml(value, name);
}

std::string paramPath(const ros::NodeHandle& nh) { return nh.getNamespace() + "/"; }

}  // namespace lidar_sim
