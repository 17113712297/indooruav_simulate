#!/usr/bin/env python3
"""Supply snapshot timing for the metro Gazebo MID360 avoidance stream."""

from livox_ros_driver2.msg import CustomMsg
import rospy


def publish_snapshot(message, publisher):
    stamp = message.header.stamp.to_nsec()
    caller = (message._connection_header or {}).get("callerid")
    if (caller != "/gazebo" or message.header.frame_id != "livox" or message.lidar_id != 0
            or not stamp or not message.point_num or message.point_num != len(message.points)):
        return
    # The plugin casts every ray from one Gazebo physics update. Its CustomMsg
    # timebase is the wall clock's nanosecond remainder and the per-point offsets
    # are synthetic. Use the original scan stamp for every ray in this stream.
    message.timebase = stamp
    for point in message.points:
        point.offset_time = 0
    publisher.publish(message)


def main():
    rospy.init_node("metro_sim2_livox_scan")
    publisher = rospy.Publisher("/metro_sim2/avoidance/livox", CustomMsg, queue_size=1)
    rospy.Subscriber("/livox/lidar", CustomMsg, publish_snapshot, callback_args=publisher,
                     queue_size=1, buff_size=2**22)
    rospy.spin()


if __name__ == "__main__":
    main()
