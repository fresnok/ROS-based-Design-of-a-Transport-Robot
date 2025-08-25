#!/usr/bin/env python3
# coding:utf-8

import cv2
import numpy as np
import rospy
from std_msgs.msg import Header
from sensor_msgs.msg import Image
from cv_bridge import CvBridge , CvBridgeError
import time

if __name__=="__main__":
    width = 640
    height = 480

    capture = cv2.VideoCapture(0) # 定义摄像头
    capture.set(cv2.CAP_PROP_FRAME_WIDTH,width)
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT,height)
    capture.set (cv2.CAP_PROP_FPS,30)

    rospy.init_node('usb_cam', anonymous=True) #定义节点
    image_pub=rospy.Publisher('/image_view/image_raw', Image, queue_size = 1) #定义话题

    while not rospy.is_shutdown(): # Ctrl C正常退出，如果异常退出会报错device busy！
        start = time.time()
        
        ret, frame = capture.read()
        if ret: # 如果有画面再执行
            #cv2.imshow('frame', frame)
            #cv2.waitKey(1)
            ros_frame = Image()
            header = Header(stamp = rospy.Time.now())
            header.frame_id = "Camera"
            ros_frame.header = header
            ros_frame.width = width
            ros_frame.height = height
            ros_frame.encoding = "bgr8"
            ros_frame.step = width*3
            ros_frame.data = np.array(frame).tostring() #图片格式转换
            
            image_pub.publish(ros_frame) #发布消息
            
            end = time.time()  
            #print("cost time:", end-start ) # 看一下每一帧的执行时间，从而确定合适的rate
            #rate = rospy.Rate(25) # 25hz 

    capture.release()
    cv2.destroyAllWindows()
    print("quit successfully!")