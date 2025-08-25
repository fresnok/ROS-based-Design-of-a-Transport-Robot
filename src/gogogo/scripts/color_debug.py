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

class ColorDebugNode:
    def __init__(self, name):
        rospy.init_node(name, anonymous=True) # ros节点
        self.is_running = True
        self.image = None
        self.color = rospy.get_param("~color", "red")

        self.lower_red1_low = np.array([0, 60, 50], dtype=np.uint8) # lower_red 省赛
        self.upper_red1_low = np.array([10, 255, 255], dtype=np.uint8) # upper_red 省赛
        self.lower_red2_low = np.array([159, 60, 50], dtype=np.uint8) # lower_red 省赛
        self.upper_red2_low = np.array([179, 255, 255], dtype=np.uint8) # upper_red 省赛
        self.lower_red1 = self.lower_red1_low
        self.upper_red1 = self.upper_red1_low
        self.lower_red2 = self.lower_red2_low
        self.upper_red2 = self.upper_red2_low

        self.lower_green_low = np.array([26, 25, 75], dtype=np.uint8) # lower_green 省赛
        self.upper_green_low = np.array([73, 255, 255], dtype=np.uint8) # upper_green 省赛
        self.lower_green = self.lower_green_low
        self.upper_green = self.upper_green_low
        
        self.lower_blue_low = np.array([80, 50, 50], dtype=np.uint8) # lower_blue 省赛
        self.upper_blue_low = np.array([130, 255, 255], dtype=np.uint8) # upper_blue 省赛
        self.lower_blue = self.lower_blue_low
        self.upper_blue = self.upper_blue_low

        signal.signal(signal.SIGINT, self.shutdown) # ctrl+c关闭处理

        rospy.Subscriber('/image_view/image_raw', Image, self.image_callback) # 摄像头订阅

        self.image_proc()

    def shutdown(self, signum, frame): # ctrl+c关闭处理
        self.is_running = False
        rospy.loginfo('shutdown')
    
    def image_callback(self, ros_image): # 摄像头回调
        self.image = np.ndarray(shape=(ros_image.height, ros_image.width, 3), dtype=np.uint8, buffer=ros_image.data) # 原始 RGB 画面
            
    def image_proc(self):
        while self.is_running:
            if self.image is not None:
                try:
                    source_image = self.image
                    h, w = source_image.shape[:2]

                    img_blur = cv2.GaussianBlur(source_image, (3, 3), 3) # 高斯模糊
                    img_hsv = cv2.cvtColor(img_blur, cv2.COLOR_BGR2HSV) # 转换到 HSV 空间

                    if self.color == "red":
                        mask1 = cv2.inRange(img_hsv, self.lower_red1, self.upper_red1) # 二值化
                        mask2 = cv2.inRange(img_hsv, self.lower_red2, self.upper_red2) # 二值化
                        mask = mask1 + mask2
                    elif self.color == "green":                        
                        mask = cv2.inRange(img_hsv, self.lower_green, self.upper_green) # 二值化
                    elif self.color == "blue":
                        mask = cv2.inRange(img_hsv, self.lower_blue, self.upper_blue) # 二值化
                    cv2.imshow('mask', mask)
                    cv2.waitKey(1)

                    canny = mask
                    kernel = np.ones((3, 3)) # 腐蚀膨胀的内核
                    canny = cv2.dilate(canny, kernel, iterations=15)  # 膨胀
                    #cv2.imshow('dilate', canny)
                    #cv2.waitKey(1)
                    canny = cv2.erode(canny, kernel, iterations=15)  # 腐蚀
                    cv2.imshow('erode', canny)
                    cv2.waitKey(1)

                    _, contours, hierarchy = cv2.findContours(canny, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
                    if len(contours)!=0:
                        sorted_contours = sorted(contours, key=cv2.contourArea, reverse=True)
                        
                        (x, y), radius = cv2.minEnclosingCircle(sorted_contours[0])
                        center = (int(x), int(y))
                        radius = int(radius)
                        print(str(x))
                        print(str(y))
                        
                        cv2.circle(source_image, center, 2, (0, 0, 255), 2)
                        cv2.imshow('resault', source_image)
                        cv2.waitKey(1)

                except Exception as e:
                    rospy.logwarn(str(e))
            else:
                rospy.sleep(0.01) # 不要写死循环，因此加sleep
                    
if __name__ == "__main__":
    ColorDebugNode('color_debug')