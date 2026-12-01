#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
import tf

def fastlio_callback(data):
    local_pose = PoseStamped()
    local_pose.header.frame_id = 'map'  # 或 'odom'
    local_pose.header.stamp = rospy.Time.now()
    
    # 直接使用FAST-LIO的输出
    local_pose.pose.position = data.pose.pose.position
    local_pose.pose.orientation = data.pose.pose.orientation
    
    position_pub.publish(local_pose)

def imu_callback(data):
    imu_pub.publish(data)

rospy.init_node('fastlio_to_mavros')

position_pub = rospy.Publisher("/solo_0/mavros/vision_pose/pose", PoseStamped, queue_size=1)
imu_pub = rospy.Publisher("/livox/imu", Imu, queue_size=10)

rospy.Subscriber("/Odometry", Odometry, fastlio_callback, queue_size=1)
rospy.Subscriber("/solo_0/mavros/imu/data", Imu, imu_callback, queue_size=10)

rospy.spin()
