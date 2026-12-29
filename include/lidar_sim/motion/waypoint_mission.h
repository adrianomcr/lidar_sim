#ifndef LIDAR_SIM_MOTION_WAYPOINT_MISSION_H
#define LIDAR_SIM_MOTION_WAYPOINT_MISSION_H

#include <vector>

#include <Eigen/Core>

namespace lidar_sim {

struct Waypoint {
  double hold = 0.0;  ///< Seconds to stay after arrival, before the next waypoint.
  Eigen::Vector3d position = Eigen::Vector3d::Zero();  ///< World frame [m].
  double yaw = 0.0;                                     ///< Heading to hold [rad].
};

/// Ordered list of waypoints. The drone advances when it has arrived and waited `hold` seconds;
/// this class only stores and checks the list.
class WaypointMission {
 public:
  /// @throws std::invalid_argument if the list is empty or a hold is negative.
  explicit WaypointMission(std::vector<Waypoint> waypoints);

  int size() const { return static_cast<int>(waypoints_.size()); }
  const Waypoint& at(int index) const;

 private:
  std::vector<Waypoint> waypoints_;
};

}  // namespace lidar_sim

#endif  // LIDAR_SIM_MOTION_WAYPOINT_MISSION_H
