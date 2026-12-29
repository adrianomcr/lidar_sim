#include "lidar_sim/motion/waypoint_mission.h"

#include <cmath>
#include <stdexcept>

namespace lidar_sim {

WaypointMission::WaypointMission(std::vector<Waypoint> waypoints)
    : waypoints_(std::move(waypoints)) {
  if (waypoints_.empty()) {
    throw std::invalid_argument("A mission needs at least one waypoint");
  }
  for (const Waypoint& waypoint : waypoints_) {
    if (!(waypoint.hold >= 0.0) || !std::isfinite(waypoint.hold)) {
      throw std::invalid_argument("Waypoint hold must be zero or positive");
    }
  }
}

const Waypoint& WaypointMission::at(int index) const {
  if (index < 0 || index >= size()) {
    throw std::out_of_range("Waypoint index is outside the mission");
  }
  return waypoints_[static_cast<std::size_t>(index)];
}

}  // namespace lidar_sim
