#!/usr/bin/env python3
"""Sliders and a yaw dial that publish a goal for sim_drone on `drone_goal`.

Every change is published at once as a geometry_msgs/PoseStamped. The knobs start at the
drone's current target (from `marker_setpoint` and `drone_odom_gt`), so opening the window does
not move the drone; the first change does.

Private parameters:
  ~frame_id  frame of the goal, the world_frame of sim_drone (default: world)
  ~min, ~max slider limits [x, y, z] in meters (default: [-50, -50, 0] and [50, 50, 30])
"""

import math
import signal
import sys

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from python_qt_binding.QtCore import Qt, QTimer
from python_qt_binding.QtWidgets import (QApplication, QDial, QDoubleSpinBox, QFormLayout,
                                         QHBoxLayout, QLabel, QSlider, QWidget)
from visualization_msgs.msg import Marker


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def current_target(timeout):
    """Position of the active target and yaw of the drone, or None when sim_drone is silent."""
    try:
        marker = rospy.wait_for_message("marker_setpoint", Marker, timeout=timeout)
        odometry = rospy.wait_for_message("drone_odom_gt", Odometry, timeout=timeout)
    except rospy.ROSException:
        return None
    p = marker.pose.position
    return [p.x, p.y, p.z], math.degrees(yaw_of(odometry.pose.pose.orientation))


class GoalKnobs(QWidget):
    def __init__(self, position, yaw_deg):
        super().__init__()
        self.frame_id = rospy.get_param("~frame_id", "world")
        low = rospy.get_param("~min", [-50.0, -50.0, 0.0])
        high = rospy.get_param("~max", [50.0, 50.0, 30.0])
        self.publisher = rospy.Publisher("drone_goal", PoseStamped, queue_size=1)
        self.publishing = False

        self.setWindowTitle("Drone goal")
        form = QFormLayout(self)
        form.addRow(QLabel("Publishes on %s" % rospy.resolve_name("drone_goal")))
        self.position = []
        for i, name in enumerate("XYZ"):
            # The slider counts decimeters; the box holds the value.
            slider = QSlider(Qt.Horizontal)
            slider.setRange(int(math.floor(low[i] * 10)), int(math.ceil(high[i] * 10)))
            slider.setMinimumWidth(260)
            box = QDoubleSpinBox()
            box.setRange(low[i], high[i])
            box.setDecimals(1)
            box.setSingleStep(0.1)
            box.setSuffix(" m")
            slider.valueChanged.connect(lambda value, box=box: box.setValue(value / 10.0))
            box.valueChanged.connect(lambda value, slider=slider: self.follow(slider, value * 10))
            row = QHBoxLayout()
            row.addWidget(slider, 1)
            row.addWidget(box)
            form.addRow(name, row)
            box.setValue(min(max(position[i], low[i]), high[i]))
            self.position.append(box)

        # Qt draws dial value 0 at the bottom, growing counterclockwise once inverted. The dial
        # holds yaw + 180, so yaw 0 (+x) points up and +90 (+y) left, as seen from above.
        self.dial = QDial()
        self.dial.setRange(0, 359)
        self.dial.setWrapping(True)
        self.dial.setNotchesVisible(True)
        self.dial.setNotchTarget(8.0)
        self.dial.setInvertedAppearance(True)
        self.dial.setFixedSize(90, 90)
        self.yaw = QDoubleSpinBox()
        self.yaw.setRange(-180.0, 180.0)
        self.yaw.setWrapping(True)
        self.yaw.setDecimals(0)
        self.yaw.setSingleStep(5.0)
        self.yaw.setSuffix(" deg")
        self.dial.valueChanged.connect(
            lambda value: self.yaw.setValue(math.remainder(value - 180, 360.0)))
        self.yaw.valueChanged.connect(
            lambda value: self.follow(self.dial, round(value + 180) % 360))
        row = QHBoxLayout()
        row.addWidget(self.dial)
        row.addStretch(1)
        row.addWidget(self.yaw)
        form.addRow("Yaw", row)
        self.yaw.setValue(math.remainder(yaw_deg, 360.0))
        self.publishing = True

    def follow(self, knob, value):
        knob.blockSignals(True)
        knob.setValue(int(round(value)))
        knob.blockSignals(False)
        self.publish()

    def publish(self):
        if not self.publishing:
            return
        msg = PoseStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = self.frame_id
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = (
            box.value() for box in self.position)
        half_yaw = math.radians(self.yaw.value()) / 2.0
        msg.pose.orientation.z = math.sin(half_yaw)
        msg.pose.orientation.w = math.cos(half_yaw)
        self.publisher.publish(msg)


def main():
    rospy.init_node("goal_knobs")
    app = QApplication(sys.argv)
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    target = current_target(timeout=10.0)
    if target is None:
        rospy.logwarn("No target from sim_drone yet; the knobs start at (0, 0, 2), yaw 0")
        target = ([0.0, 0.0, 2.0], 0.0)
    window = GoalKnobs(*target)
    window.show()
    timer = QTimer()
    timer.timeout.connect(lambda: rospy.is_shutdown() and app.quit())
    timer.start(200)
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
