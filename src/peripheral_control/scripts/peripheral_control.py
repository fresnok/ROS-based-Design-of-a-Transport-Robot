#!/usr/bin/env python3
# coding:utf-8

import os
import cv2
import math
import rospy
import signal
import serial
import threading
import numpy as np
import serial.tools.list_ports
from std_msgs.msg import String
from std_msgs.msg import Float32

class P_CNode:
    def __init__(self, name):
        rospy.init_node(name, anonymous=True) # ros节点

        #self.port = rospy.get_param("~port", "/dev/ttyUSB1")
        self.port = rospy.get_param("~port", "/dev/ttyTHS1")
        self.baudrate = rospy.get_param("~baud", 9600)
        self.ser = serial.Serial(port=self.port, baudrate=self.baudrate, timeout=0.1)

        self.is_running = True # 节点运行条件变量（这个只能关一次，关了之后循环就停了，节点也就嘎了）
        self.if_start = False
        self.task = [[0 for _ in range(3)] for _ in range(2)] # 任务号
        self.v_x = 0.0 # 纵向速度
        self.v_y = 0.0 # 横向速度
        self.v_z = 0.0 # 旋转速度
        self.angle_servo = [0, 0, 0] # 舵机角度
        self.motorl1 = 0 # l1转速
        self.motorr1 = 0 # r1转速
        self.motorl2 = 0 # l2转速
        self.motorr2 = 0 # r2转速
        self.motor5 = 0 # 5转速
        self.if_led = 0
        self.if_gm65 = 0

        self.v_x_back = 0.0 # 纵向回传速度
        self.v_y_back = 0.0 # 横向回传速度

        self.send = 1 # 通信开关
        self.send_hand = 0 # 电机5转速传输开关
        self.send_servo = 0 # 舵机角度传输开关
        self.send_led = 0 # led信息传输开关
        self.send_gm65 = 0 # gm65信息传输开关

        self.com_in_pub = rospy.Publisher("com_in", String, queue_size=1) # 下位机信息传递话题
        self.v_back_pub = rospy.Publisher("v_back", String, queue_size=1) # 速度回传话题

        rospy.Subscriber("v_x", String, self.v_x_callback) # v_x话题
        rospy.Subscriber("v_y", String, self.v_y_callback) # v_y话题
        rospy.Subscriber("v_z", String, self.v_z_callback) # v_z话题
        rospy.Subscriber("hand_h", String, self.hand_h_callback) # hand_h话题
        rospy.Subscriber("angle_servo", String, self.angle_servo_callback) # angle_servo话题
        rospy.Subscriber("if_led", String, self.if_led_callback) # if_led话题
        rospy.Subscriber("if_gm65", String, self.if_gm65_callback) # if_gm65话题

        signal.signal(signal.SIGINT, self.shutdown) # ctrl+c关闭处理

        self.start_com() # 节点主要程序函数（jhb倾情提醒该函数必须放在init的最后一行）

    def shutdown(self, signum, frame): # ctrl+c关闭处理
        self.is_running = False
        self.motorl1 = 0
        self.motorr1 = 0
        self.motorl2 = 0
        self.motorr2 = 0
        cmd = bytearray()
        # 底盘电机协议头
        cmd.append(0x55)
        cmd.append(0x52)
        # 底盘电机转速
        bytes_motorl1 = self.motorl1.to_bytes(2, byteorder='big', signed=True)
        bytes_motorl2 = self.motorl2.to_bytes(2, byteorder='big', signed=True)
        bytes_motorr1 = self.motorr1.to_bytes(2, byteorder='big', signed=True)
        bytes_motorr2 = self.motorr2.to_bytes(2, byteorder='big', signed=True)
        cmd.append(bytes_motorl1[0]) # 电机l1转速高8位
        cmd.append(bytes_motorl1[1]) # 电机l1转速低8位
        cmd.append(bytes_motorl2[0]) # 电机l2转速高8位
        cmd.append(bytes_motorl2[1]) # 电机l2转速低8位
        cmd.append(bytes_motorr1[0]) # 电机r1转速高8位
        cmd.append(bytes_motorr1[1]) # 电机r1转速低8位
        cmd.append(bytes_motorr2[0]) # 电机r2转速高8位
        cmd.append(bytes_motorr2[1]) # 电机r2转速低8位
        # 通信协议尾
        cmd.append(0x55)
        cmd.append(0x57)
        # 发送
        self.ser.write(cmd)
        rospy.sleep(0.2)

    def com_in(self): # 串口信息接收
        while self.is_running:
            if self.ser.in_waiting > 0: # 接收到信息
                try:
                    txt = self.ser.readline().decode('utf-8').rstrip()
                    msg_jzh = txt.split(",")
                    if msg_jzh[0] == "jhb!": # 验证协议头，确保信息是任务码或者wakeup
                        self.com_in_pub.publish(msg_jzh[1])
                        if msg_jzh[1] == "wake up!":
                            self.if_start = True
                    elif msg_jzh[0] == "j": # 下位机反馈
                        if msg_jzh[1] == "0":
                            self.send = 1
                            v_txt = str(self.v_x_back) + "," + str(self.v_y_back)
                            self.v_back_pub.publish(v_txt)
                        elif msg_jzh[1] == "1":
                            self.send_hand = 0
                        elif msg_jzh[1] == "2":
                            self.send_servo = 0
                        elif msg_jzh[1] == "3":
                            self.send_led = 0
                            self.send_gm65 = 0
                except Exception as e:
                    print("exception:" + str(e))
            else:
                rospy.sleep(0.01)

    def v_x_callback(self, rosdata): # 纵向速度回调
        self.v_x = float(rosdata.data)

    def v_y_callback(self, rosdata): # 横向速度回调
        self.v_y = float(rosdata.data)

    def v_z_callback(self, rosdata): # 旋转速度回调
        self.v_z = float(rosdata.data)

    def hand_h_callback(self, rosdata): # 升降台电机回调
        self.send_hand = 1
        self.motor5 = int(rosdata.data)

    def angle_servo_callback(self, rosdata): # 总线舵机角度回调
        self.send_servo = 1
        str_angle = rosdata.data.split(',')
        self.angle_servo[0] = int(str_angle[0])
        self.angle_servo[1] = int(str_angle[1])
        self.angle_servo[2] = int(str_angle[2])

    def if_led_callback(self, rosdata): # led回调
        self.send_led = 1
        if rosdata.data == "True":
            self.if_led = 1 # 01
        else:
            self.if_led = 0 # 00
    
    def if_gm65_callback(self, rosdata): # gm65回调
        self.send_gm65 = 1
        if rosdata.data == "True":
            self.if_gm65 = 2 # 10
        else:
            self.if_gm65 = 0 # 00

    def v_to_motorspeed(self): # 电机转速计算
        self.motorl1 = round(-(self.v_x + self.v_y - self.v_z)) # l1转速
        self.motorr1 = round(self.v_x - self.v_y + self.v_z) # r1转速
        self.motorl2 = round(-(self.v_x - self.v_y - self.v_z)) # l2转速
        self.motorr2 = round(self.v_x + self.v_y + self.v_z) # r2转速

    def send_to_jzh_as_string(self): # 给下位机发送指令(方案一)
        self.v_to_motorspeed()
        self.v_x_back = round(self.v_x)
        self.v_y_back = round(self.v_y)

        msg_jhb = "jzh!," + str(self.motorl1) + ","
        msg_jhb = msg_jhb + str(self.motorl2) + ","
        msg_jhb = msg_jhb + str(self.motorr1) + ","
        msg_jhb = msg_jhb + str(self.motorr2) + ","
        msg_jhb = msg_jhb + str(self.motor5) + ","
        msg_jhb = msg_jhb + str(self.angle_servo[0]) + ","
        msg_jhb = msg_jhb + str(self.angle_servo[1]) + ","
        msg_jhb = msg_jhb + str(self.angle_servo[2]) + ","
        msg_jhb = msg_jhb + str(self.if_led) + ","
        msg_jhb = msg_jhb + str(self.if_gm65) + ","
        msg_jhb = msg_jhb + "over!"
        msg_jhb = msg_jhb + "\n"
        self.ser.write(msg_jhb.encode('ascii'))

    def send_to_jzh_as_bytes(self): # 给下位机发送指令(方案二)
        self.v_to_motorspeed()
        self.v_x_back = round(self.v_x)
        self.v_y_back = round(self.v_y)

        bytes_motorl1 = self.motorl1.to_bytes(2, byteorder='big', signed=True)
        bytes_motorl2 = self.motorl2.to_bytes(2, byteorder='big', signed=True)
        bytes_motorr1 = self.motorr1.to_bytes(2, byteorder='big', signed=True)
        bytes_motorr2 = self.motorr2.to_bytes(2, byteorder='big', signed=True)
        byte_motor5 = self.motor5.to_bytes(1, byteorder='big', signed=True)
        byte_led_and_gm65 = (self.if_gm65 + self.if_led).to_bytes(1, byteorder='big', signed=False)
        bytes_angle_servo_1 = self.angle_servo[0].to_bytes(2, byteorder='big', signed=False)
        bytes_angle_servo_2 = self.angle_servo[1].to_bytes(2, byteorder='big', signed=False)
        bytes_angle_servo_3 = self.angle_servo[2].to_bytes(2, byteorder='big', signed=False)

        cmd = bytearray(18)
        cmd[0] = 0xcc # 双姬通信协议头
        cmd[1] = byte_led_and_gm65[0] # led与gm65合成字节
        cmd[2] = bytes_motorl1[0] # 电机l1转速高8位
        cmd[3] = bytes_motorl1[1] # 电机l1转速低8位
        cmd[4] = bytes_motorl2[0] # 电机l2转速高8位
        cmd[5] = bytes_motorl2[1] # 电机l2转速低8位
        cmd[6] = bytes_motorr1[0] # 电机r1转速高8位
        cmd[7] = bytes_motorr1[1] # 电机r1转速低8位
        cmd[8] = bytes_motorr2[0] # 电机r2转速高8位
        cmd[9] = bytes_motorr2[1] # 电机r2转速低8位
        cmd[10] = byte_motor5[0] # 电机5转速
        cmd[11] = bytes_angle_servo_1[0] # 舵机1角度高8位
        cmd[12] = bytes_angle_servo_1[1] # 舵机1角度低8位
        cmd[13] = bytes_angle_servo_2[0] # 舵机2角度高8位
        cmd[14] = bytes_angle_servo_2[1] # 舵机2角度低8位
        cmd[15] = bytes_angle_servo_3[0] # 舵机3角度高8位
        cmd[16] = bytes_angle_servo_3[1] # 舵机3角度低8位
        self.ser.write(cmd)

    def send_to_jzh_as_modules(self): # 给下位机发送指令(方案三)
        self.v_to_motorspeed()
        self.v_x_back = round(self.v_x)
        self.v_y_back = round(self.v_y)
        cmd = bytearray()

        if self.send:
            self.send = 0
            # 底盘电机协议头
            cmd.append(0x55)
            cmd.append(0x52)
            # 底盘电机转速
            bytes_motorl1 = self.motorl1.to_bytes(2, byteorder='big', signed=True)
            bytes_motorl2 = self.motorl2.to_bytes(2, byteorder='big', signed=True)
            bytes_motorr1 = self.motorr1.to_bytes(2, byteorder='big', signed=True)
            bytes_motorr2 = self.motorr2.to_bytes(2, byteorder='big', signed=True)
            cmd.append(bytes_motorl1[0]) # 电机l1转速高8位
            cmd.append(bytes_motorl1[1]) # 电机l1转速低8位
            cmd.append(bytes_motorl2[0]) # 电机l2转速高8位
            cmd.append(bytes_motorl2[1]) # 电机l2转速低8位
            cmd.append(bytes_motorr1[0]) # 电机r1转速高8位
            cmd.append(bytes_motorr1[1]) # 电机r1转速低8位
            cmd.append(bytes_motorr2[0]) # 电机r2转速高8位
            cmd.append(bytes_motorr2[1]) # 电机r2转速低8位
            
            if self.send_hand:
                # 升降台电机协议头
                cmd.append(0x53)
                # 升降台电机转速
                byte_motor5 = self.motor5.to_bytes(1, byteorder='big', signed=False)
                cmd.append(byte_motor5[0]) # 电机5转速
            
            if self.send_servo:
                # 舵机协议头
                cmd.append(0x54)
                # 舵机角度
                bytes_angle_servo_1 = self.angle_servo[0].to_bytes(2, byteorder='big', signed=False)
                bytes_angle_servo_2 = self.angle_servo[1].to_bytes(2, byteorder='big', signed=False)
                bytes_angle_servo_3 = self.angle_servo[2].to_bytes(2, byteorder='big', signed=False)
                cmd.append(bytes_angle_servo_1[0]) # 舵机1角度高8位
                cmd.append(bytes_angle_servo_1[1]) # 舵机1角度低8位
                cmd.append(bytes_angle_servo_2[0]) # 舵机2角度高8位
                cmd.append(bytes_angle_servo_2[1]) # 舵机2角度低8位
                cmd.append(bytes_angle_servo_3[0]) # 舵机3角度高8位
                cmd.append(bytes_angle_servo_3[1]) # 舵机3角度低8位

            if self.send_led or self.send_gm65:
                # led协议头
                cmd.append(0x56)
                # led&gm65信息
                byte_led_and_gm65 = (self.if_gm65 + self.if_led).to_bytes(1, byteorder='big', signed=False)
                cmd.append(byte_led_and_gm65[0]) # led与gm65合成字节

            # 通信协议尾
            cmd.append(0x55)
            cmd.append(0x57)
            # 发送
            self.ser.write(cmd)
   
    def start_com(self):
        com_in_thread = threading.Thread(target = self.com_in) # 为串口设置线程，使其可以一直接收下位机发来的信息
        com_in_thread.start()

        rospy.set_param('pph_init_finish', True) # 告诉其他节点加载完成，可以通信

        while self.is_running:
            if self.if_start:
                try:
                    self.send_to_jzh_as_modules()
                    #rospy.sleep(0.1)
                except Exception as e:
                    rospy.logwarn(str(e))
            else:
                rospy.sleep(0.01)
                    
if __name__ == "__main__":
    P_CNode('pp_control')