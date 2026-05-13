#!/usr/bin/env python3
"""
Gazebo ground-truth pose → MAVROS vision_pose bridge,
plus IMU relay: /solo_0/mavros/imu/data → /livox/imu.
"""

import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Imu


class GazeboTruthBridge:
    def __init__(self):
        self._model_name = rospy.get_param("~model_name", "solo_0")
        self._pub_rate   = rospy.get_param("~rate_hz", 30.0)
        self._pub_topic  = rospy.get_param(
            "~vision_pose_topic", "/solo_0/mavros/vision_pose/pose")

        self._pub = rospy.Publisher(self._pub_topic, PoseStamped, queue_size=1)
        self._sub = rospy.Subscriber(
            "/gazebo/model_states", ModelStates, self._callback, queue_size=1)

        self._imu_pub = rospy.Publisher("/livox/imu", Imu, queue_size=10)
        self._imu_sub = rospy.Subscriber(
            "/solo_0/mavros/imu/data", Imu, self._imu_callback, queue_size=10)

        rospy.loginfo("[gazebo_truth_bridge] model=%s pub=%s rate=%.0f Hz",
                      self._model_name, self._pub_topic, self._pub_rate)

    def _callback(self, msg):
        try:
            idx = msg.name.index(self._model_name)
        except ValueError:
            return

        pose = msg.pose[idx]
        out = PoseStamped()
        out.header.stamp = rospy.Time.now()
        out.header.frame_id = "map"
        out.pose = pose
        self._pub.publish(out)

    def _imu_callback(self, msg):
        self._imu_pub.publish(msg)


if __name__ == "__main__":
    rospy.init_node("gazebo_truth_bridge")
    bridge = GazeboTruthBridge()
    rospy.spin()
