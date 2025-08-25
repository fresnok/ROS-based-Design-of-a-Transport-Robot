#!/usr/bin/env python3
# coding:utf-8

import rospy
import signal
from std_msgs.msg import String
import Adafruit_SSD1306
import time
from PIL import Image
from PIL import ImageDraw
from PIL import ImageFont

class OledNode:
    def __init__(self, name):
        rospy.init_node(name, anonymous=True) # ros节点

        self.is_running = True
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.xyz = "jzh88jhb"

        rospy.Subscriber("trust_my_eyes", String, self.eyes_callback) # 显示内容接收
        rospy.Subscriber("angle_z", String, self.angle_callback) # 角度接收

        self.OLED = Adafruit_SSD1306.SSD1306_128_32(rst=None, i2c_bus =1, gpio =1)
        self.OLED.begin()
        self.OLED.clear()
        self.OLED.display()
        rospy.sleep(0.1)
        self.font = ImageFont.load_default() # 设置字体为默认字体
        self.width = self.OLED.width # 设置屏幕长宽，并创建画布
        self.height = self.OLED.height
        self.image = Image.new("1",(self.width,self.height))

        self.show()

    def shutdown(self, signum, frame): # ctrl+c关闭处理
        self.is_running = False
        rospy.loginfo('shutdown')
    
    def eyes_callback(self, rosdata): # 显示内容回调
        str_x_y = rosdata.data.split(",")
        if str_x_y[0] == "None":
            self.x = None
        else:
            self.x = round(float(str_x_y[0]), 5)
        if str_x_y[1] == "None":
            self.y = None
        else:
            self.y = round(float(str_x_y[1]), 5)

    def angle_callback(self, rosdata): # 角度回调
        self.z = float(rosdata.data)

    def show(self): # 内容显示
        while self.is_running:
            self.xyz = str(self.x) + " " + str(self.y) + "\n" + str(self.z)
            Draw = ImageDraw.Draw(self.image) # 设置刷新区域，并写入字符串
            Draw.rectangle((0, 0, self.width, self.height), outline = 0, fill = 0)
            Draw.text((0, 0), self.xyz, font = self.font, fill = 255)
        
            self.OLED.image(self.image) #最后将内存刷新到屏幕上
            self.OLED.display()
            rospy.sleep(0.1)
                    
if __name__ == "__main__":
    OledNode('oled')