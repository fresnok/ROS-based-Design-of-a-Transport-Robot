#!/usr/bin/env python
# coding:utf-8

import rospy
from std_msgs.msg import String
from sensor_msgs.msg import MagneticField

def callback(data):
    rospy.loginfo(data)

if __name__ == "__main__":

	rospy.init_node("Set")
	set_pub = rospy.Publisher("wit/cali", String, queue_size=10)
	while not rospy.is_shutdown():
		try:
			#set_pub.publish("set_yaw_0")
			rospy.sleep(0.1)

		except Exception as e:
			print(e)
