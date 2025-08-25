#!/usr/bin/env python3
# coding:utf-8

import os
import cv2
import math
import rospy
import signal
import numpy as np
from std_msgs.msg import String
from sensor_msgs.msg import Image
import threading

class GreenDetedctNode:
    def __init__(self, name):
        rospy.init_node(name, anonymous=True) # ros节点
        self.is_running = True
        self.if_start = False
        self.image = None
        #self.lower_green = np.array([43, 31, 109], dtype=np.uint8) # lower_green 702
        #self.upper_green = np.array([84, 85, 255], dtype=np.uint8) # upper_green 702
        '''
        self.lower_green_low = np.array([46, 76, 50], dtype=np.uint8) # lower_green 工训楼
        self.upper_green_low = np.array([73, 255, 255], dtype=np.uint8) # upper_green 工训楼
        '''
        self.lower_green_low = np.array([26, 25, 75], dtype=np.uint8) # lower_green 省赛
        self.upper_green_low = np.array([73, 255, 255], dtype=np.uint8) # upper_green 省赛      
        
        self.lower_green_high = np.array([35, 28, 108], dtype=np.uint8) # lower_green 工训楼
        self.upper_green_high = np.array([65, 255, 255], dtype=np.uint8) # upper_green 工训楼

        self.lower_green = self.lower_green_low
        self.upper_green = self.upper_green_low

        self.x = None
        self.y = None

        signal.signal(signal.SIGINT, self.shutdown) # ctrl+c关闭处理
        
        self.eyes_pub = rospy.Publisher("trust_my_eyes", String, queue_size=1) # trust_my_eyes话题发布

        rospy.Subscriber('/image_view/image_raw', Image, self.image_callback) # 摄像头订阅
        rospy.Subscriber("if_eyes", String, self.if_eyes_callback) # 开关指令接收
        rospy.Subscriber("up_low", String, self.up_low_callback) # 阈值接收

        self.image_proc()

    def shutdown(self, signum, frame): # ctrl+c关闭处理
        self.is_running = False
        rospy.loginfo('shutdown')
    
    def image_callback(self, ros_image): # 摄像头回调
        self.image = np.ndarray(shape=(ros_image.height, ros_image.width, 3), dtype=np.uint8, buffer=ros_image.data) # 原始 RGB 画面
    
    def if_eyes_callback(self, rosdata): # 开关指令回调
        if rosdata.data == "green_open":
            self.if_start = True
        else:
            self.if_start = False

    def up_low_callback(self, rosdata): # 阈值回调
        if rosdata.data == "0":
            self.lower_green = self.lower_green_low
            self.upper_green = self.upper_green_low
        if rosdata.data == "1":
            self.lower_green = self.lower_green_high
            self.upper_green = self.upper_green_high

    def image_proc(self):
        while self.is_running:
            if self.if_start:
                if self.image is not None:
                    try:
                        source_image = self.image
                        h, w = source_image.shape[:2]

                        img_blur = cv2.GaussianBlur(source_image, (3, 3), 3) # 高斯模糊
                        img_hsv = cv2.cvtColor(img_blur, cv2.COLOR_BGR2HSV) # 转换到 HSV 空间

                        mask = cv2.inRange(img_hsv, self.lower_green, self.upper_green) # 二值化
                        #cv2.imshow('mask', mask)
                        #cv2.waitKey(1)

                        canny = mask
                        kernel = np.ones((3, 3)) # 腐蚀膨胀的内核
                        canny = cv2.dilate(canny, kernel, iterations=15)  # 膨胀
                        #cv2.imshow('dilate', canny)
                        #cv2.waitKey(1)
                        canny = cv2.erode(canny, kernel, iterations=15)  # 腐蚀
                        #cv2.imshow('erode', canny)
                        #cv2.waitKey(1)
                        
                        _, contours, hierarchy = cv2.findContours(canny, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
                        if len(contours)!=0:
                            sorted_contours = sorted(contours, key=cv2.contourArea, reverse=True)
                            
                            (x, y), radius = cv2.minEnclosingCircle(sorted_contours[0])
                            center = (int(x), int(y))
                            radius = int(radius)
                            
                            #cv2.circle(source_image, center, 2, (0, 0, 255), 2)
                            #cv2.imshow('resault_green', source_image)
                            #cv2.waitKey(1)
                            
                            self.x = x/w
                            self.y = y/h
                        else:
                            self.x = None
                            self.y = None
                        self.eyes_pub.publish(str(self.x) + "," + str(self.y) + "," + "green")
                    except Exception as e:
                        rospy.logwarn(str(e))
                else:
                    self.x = None
                    self.y = None
                    rospy.sleep(0.01) # 不要写死循环，因此加sleep
            else:
                cv2.destroyWindow("resault_green")
                self.x = None
                self.y = None
                rospy.sleep(0.01) # 不要写死循环，因此加sleep
                    
if __name__ == "__main__":
    GreenDetedctNode('circle_green')