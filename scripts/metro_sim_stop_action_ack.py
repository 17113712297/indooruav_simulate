#!/usr/bin/env python3
"""Acknowledge the tracker's simulated stop actions in both metro flight modes."""

import math

import rospy
from std_msgs.msg import String, UInt32


def acknowledge_stop_action(message, publisher):
    # Tracker sends sequence, stop number, route index, pitch-present flag, pitch.
    try:
        sequence_text, number_text, index_text, flag_text, pitch_text = message.data.split(",")
        sequence = int(sequence_text)
        stop_number = int(number_text)
        route_index = int(index_text)
        has_pitch = int(flag_text)
        pitch = float(pitch_text)
    except ValueError:
        return
    if (not 0 <= sequence <= 0xFFFFFFFF or stop_number < 1 or route_index < 0
            or has_pitch not in (0, 1) or not math.isfinite(pitch)):
        return
    publisher.publish(UInt32(data=sequence))


def main():
    rospy.init_node("metro_sim_stop_action_ack")
    topic = "/indooruav_controller/waypoint_tracker/stop_action"
    publisher = rospy.Publisher(topic + "_done", UInt32, queue_size=5)
    rospy.Subscriber(topic, String, acknowledge_stop_action, callback_args=publisher, queue_size=5)
    rospy.spin()


if __name__ == "__main__":
    main()
