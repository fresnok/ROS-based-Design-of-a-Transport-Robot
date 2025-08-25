#!/usr/bin/env python3
# coding:utf-8

import os
import time
import cv2
import math
import rospy
import signal
import threading
import numpy as np
import j2_sdk.j2_pid as pid
from std_msgs.msg import String
from std_msgs.msg import Float32
from std_msgs.msg import Bool

class J2RunWinNode:
    def __init__(self, name):
        rospy.init_node(name, anonymous=True) # ros节点

        self.x_pid = pid.PID(10, 0.0, 0, 5)
        self.y_pid = pid.PID(10, 0.0, 0, 5)
        self.z0_pid = pid.PID(3.0, 1, 12.8, 2) # 转弯pid
        self.z0_pid1 = pid.PID(2, 0, 2, 0) # 转弯pid
        self.z1_pid = pid.PID(5.6, 0, 8.8, 0.5) # 纠偏外环pid
        self.z1_pid1 = pid.PID(0.0198, 0, 0.2828, 0.1) # 旋转角速度内环pid

        self.is_running = True # 节点运行条件变量（这个只能关一次，关了之后循环就停了，节点也就嘎了）
        self.if_start = False # 运行开关（这个可以反复开关，初始置false，等待信号回调置为true）
        #self.if_start = True # 运行开关（调试时使用，比赛时注释）
        self.task = [[0 for _ in range(3)] for _ in range(2)] # 任务号
        self.task_color = ["red", "green", "blue"] # 1红 2绿 3蓝
        self.task_get = False

        self.actual_angle = 0.0 # 实际角度
        self.target_angle = 0.0 # 目标角度
        self.actual_angle_v = 0.0 # 实际角速度
        self.error_angle = 0.0 # 全局角度误差

        self.actual_x = None # 实际x
        self.target_x = 0.5 # 目标x
        self.actual_y = None # 实际y
        self.target_y = 0.5 # 目标y
        self.xy_color = None # 目前坐标的颜色
        self.x_center = 0.465 # 相机x中心
        self.y_center = 0.595 # 相机y中心
        #self.x_center = 0.475 # 相机x中心
        #self.y_center = 0.615 # 相机y中心

        self.turn = False
        self.turn_1 = False
        self.if_sp = True
        self.pick_up = False
        self.if_put_it_in = False

        self.v_x = 0.0 # 纵向速度
        self.v_y = 0.0 # 横向速度
        self.v_z = 0.0 # 旋转速度

        self.servo_1 = 197
        self.servo_2 = 400
        self.servo_3 = 250

        self.servo1 = [190, 820] # 云台舵机 内 外
        self.servo2 = [240, 550] # 爪子 抓 放
        self.servo3 = [0, 500, 1000] # 容器舵机 1 2 3

        self.v_x_back = 0.0 # 纵向回传速度
        self.v_y_back = 0.0 # 横向回传速度

        self.l_x = 0.0 # 纵向位移
        self.l_y = 0.0 # 横向位移
        self.wheel_d = 80 # 机器人轮子直径(mm)
        self.wheel_l = math.pi*self.wheel_d # 机器人轮子周长(mm)
        self.wheel_lx = 0.12 # 轮子距底盘中心的横向距离
        self.wheel_ly = 0.11 # 轮子距底盘中心的纵向距离

        self.color_pos = [0, 150, 300] # 红、绿、蓝的色环位置，用于物料取回

        self.is_get_l_x = False
        self.is_get_l_y = False

        self.if_x_pid = False
        self.if_y_pid = False

        self.set_pub = rospy.Publisher("wit/cali", String, queue_size=1) # 设置陀螺仪话题发布
        self.v_x_pub = rospy.Publisher("v_x", String, queue_size=1) # v_x话题发布
        self.v_y_pub = rospy.Publisher("v_y", String, queue_size=1) # v_y话题发布
        self.v_z_pub = rospy.Publisher("v_z", String, queue_size=1) # v_z话题发布
        self.hand_h_pub = rospy.Publisher("hand_h", String, queue_size=1) # hand_h话题发布
        self.angle_servo_pub = rospy.Publisher("angle_servo", String, queue_size=1) # angle_servo话题发布
        self.if_led_pub = rospy.Publisher("if_led", String, queue_size=1) # if_led话题发布
        self.if_eyes_pub = rospy.Publisher("if_eyes", String, queue_size=1) # if_eyes话题发布
        self.up_low_pub = rospy.Publisher("up_low", String, queue_size=1) # 阈值话题发布
        self.if_gm65_pub = rospy.Publisher("if_gm65", String, queue_size=1) # if_gm65话题发布

        rospy.Subscriber("angle_z", String, self.angle_callback) # 角度接收
        rospy.Subscriber("angle_z_v", String, self.angle_v_callback) # 角速度接收
        rospy.Subscriber("com_in", String, self.com_in_callback) # 下位机信息接收
        rospy.Subscriber("v_back", String, self.v_back_callback) # 速度回传信息接收
        rospy.Subscriber("trust_my_eyes", String, self.eyes_callback) # 视觉信息接收

        self.straight_thread = threading.Thread(target = self.straight_pid) # 为直走pid设置线程，使其一直处于微调状态
        self.l_x_thread = threading.Thread(target = self.get_l_x) # x里程计线程
        self.l_y_thread = threading.Thread(target = self.get_l_y) # y里程计线程

        signal.signal(signal.SIGINT, self.shutdown) # ctrl+c关闭处理

        while self.is_running: # 等待其他必要节点初始化完成
            try:
                if rospy.get_param('angle_init_finish') and rospy.get_param('pph_init_finish'):
                    break
            except:
                rospy.sleep(0.1)

        self.set_angle_zero()
        #self.set_baud(115200)
        self.set_rate(200) # 陀螺仪数据传输速率设为200hz

        self.start_run() # 节点主要程序函数（jhb倾情提醒该函数必须放在init的最后一行）

    def angle_callback(self, rosdata): # 角度回调
        self.actual_angle = float(rosdata.data) + self.error_angle
        #self.actual_angle = float(rosdata.data)
        #print(self.actual_angle)

    def angle_v_callback(self, rosdata): # 角速度回调
        self.actual_angle_v = float(rosdata.data)
        #print(self.actual_angle_v)

    def eyes_callback(self, rosdata): # 视觉信息回调
        str_x_y = rosdata.data.split(',')
        self.xy_color = str_x_y[2]
        if str_x_y[0] == "None":
            self.actual_x = None
        else:
            self.actual_x = float(str_x_y[0])
        if str_x_y[1] == "None":
            self.actual_y = None
        else:
            self.actual_y = float(str_x_y[1])

    def com_in_callback(self, rosdata): # 下位机信息回调
        if rosdata.data == "wake up!": # 按下了一键启动按钮，打开程序开关
            self.set_angle_zero() # 陀螺仪刚开始会跳变，因此再次置0
            rospy.sleep(0.1)
            self.if_start = True
        elif not self.task_get:
            self.task_get = True
            str_task = rosdata.data.split('+')
            task0 = int(str_task[0])
            task1 = int(str_task[1])
            self.task[0][0] = int(task0 / 100) % 10
            self.task[0][1] = int(task0 / 10) % 10
            self.task[0][2] = task0 % 10
            self.task[1][0] = int(task1 / 100) % 10
            self.task[1][1] = int(task1 / 10) % 10
            self.task[1][2] = task1 % 10

    def v_back_callback(self, rosdata): # 速度回传信息回调
        v_xy = rosdata.data.split(",")
        self.v_x_back = float(v_xy[0])
        self.v_y_back = float(v_xy[1])
    
    def shutdown(self, signum, frame): # ctrl+c关闭处理
        self.is_running = False
        rospy.loginfo('shutdown')

    def get_l_x(self): # x里程计
        current_time = time.time()
        last_time = current_time
        delta_time = 0.0
        v_x = 0
        v_y = 0
        while self.is_running:
            if self.is_get_l_x:
                last_time = current_time

                angle_pi = math.radians(self.actual_angle - self.target_angle) # 弧度制偏航角(顺负逆正)
                cos = math.cos(angle_pi)
                sin = math.sin(angle_pi)
                self.l_x += delta_time*self.wheel_l*cos*(v_x/60) + delta_time*self.wheel_l*sin*(v_y/60) # 纵向位移增量(mm)
                
                v_x = self.v_x_back
                v_y = self.v_y_back
                current_time = time.time()
                delta_time = current_time - last_time  # 计算循环一次的时间
            else:
                self.l_x = 0.0
                rospy.sleep(0.01)

    def get_l_y(self): # y里程计
        current_time = time.time()
        last_time = current_time
        delta_time = 0.0
        v_x = 0
        v_y = 0
        while self.is_running:
            if self.is_get_l_y:
                last_time = current_time

                angle_pi = math.radians(self.actual_angle - self.target_angle) # 弧度制偏航角(顺负逆正)
                cos = math.cos(angle_pi)
                sin = math.sin(angle_pi)
                self.l_y += delta_time*self.wheel_l*cos*(v_y/60) - delta_time*self.wheel_l*sin*(v_x/60) # 横向位移增量(mm)
                
                v_x = self.v_x_back
                v_y = self.v_y_back
                current_time = time.time()
                delta_time = current_time - last_time  # 计算循环一次的时间
            else:
                self.l_y = 0.0
                rospy.sleep(0.01)

    def set_rate(self, rate): # 陀螺仪rate设置
        rosdata = "rate," + str(rate)
        self.set_pub.publish(rosdata)
    
    def set_baud(self, baud): # 陀螺仪baud设置
        rosdata = "baud" + str(baud)
        self.set_pub.publish(rosdata)

    def set_angle_zero(self): # 陀螺仪角度设为0度
        self.set_pub.publish("set_yaw_0")
        rospy.sleep(0.5)
        self.target_angle = 0.0

    def straight_pid(self): # 直走pid
        rospy.logwarn("启动直线pid")
        start_time = 0.0
        while self.is_running: # 保证循环一直开启而不能退出
            start_time = time.time()
            if self.if_start: # 让你跑你才能跑，得听话
                self.z1_pid.setpoint = self.target_angle # 先设定目标角度再进行转弯判断，确保目标角度不是设定的转弯角度
                if not self.turn and self.if_sp: # 转弯时不运行
                    self.z1_pid.update(self.actual_angle)
                    #self.v_z = self.z1_pid.output
                    self.z1_pid1.setpoint = (self.z1_pid.output / 180) * math.pi # 外环输出为内环输入
                    #self.z1_pid1.setpoint = 1 # 调参时使用，比赛时注释
                    self.z1_pid1.update(self.actual_angle_v)
                    self.v_z += self.rpm((self.z1_pid1.output * (self.wheel_ly + self.wheel_lx)) * 1000) # 逆运动学解算后转换为转/分钟
                    #print(self.actual_angle_v)
                    self.v_z_pub.publish(str(self.v_z))
                    if time.time() - start_time < 0.005:
                        rospy.sleep(0.005 - (time.time() - start_time))
                elif self.turn:
                    self.z1_pid.clear()
                    rospy.sleep(0.01)
                elif not self.if_sp:
                    self.z1_pid.clear()
                    self.z1_pid1.clear()
                    self.v_z = 0
                    self.v_z_pub.publish(str(self.v_z))
                    rospy.sleep(0.01)
            else:
                self.z1_pid.clear()
                self.z1_pid1.clear()
                self.v_z = 0
                self.v_z_pub.publish(str(self.v_z))
                rospy.sleep(0.01)
        rospy.logwarn("退出直线pid")

    def turn_pid1(self, angle): # 转弯pid
        self.turn = True
        self.turn_1 = True
        self.target_angle = angle
        self.z0_pid1.setpoint = self.target_angle
        start_time = 0.0
        n = 0
        while self.turn:
            start_time = time.time()
            self.z0_pid1.update(self.actual_angle)
            self.z1_pid1.setpoint = (self.z0_pid1.output / 180) * math.pi # 外环输出为内环输入
            self.z1_pid1.update(self.actual_angle_v)
            self.v_z += self.rpm((self.z1_pid1.output * (self.wheel_ly + self.wheel_lx)) * 1000) # 逆运动学解算后转换为转/分钟
            self.v_z_pub.publish(str(self.v_z))
            if abs(self.actual_angle - self.target_angle) < 0.5: # 稳定性判断
                n += 1
                if n >= 20: # 保证稳定验证的可靠性，防止误判断
                    self.z0_pid1.clear()
                    self.z1_pid1.clear()
                    self.v_z = 0
                    self.v_z_pub.publish(str(self.v_z))
                    rospy.sleep(0.1)
                    n = 0
                    self.error_angle = (self.actual_angle - self.target_angle) # 在陀螺仪角度置零之前保存目前的误差
                    #print(self.error_angle)
                    self.set_angle_zero() # 陀螺仪角度置零
                    rospy.sleep(0.1)
                    self.turn_1 = False
                    self.turn = False # 稳定之后，停止转弯
                    break
            else:
                n = 0
            if time.time() - start_time < 0.005:
                rospy.sleep(0.005 - (time.time() - start_time))

    def turn_pid(self, angle): # 转弯pid
        self.turn = True
        self.turn_1 = True
        self.target_angle = angle
        self.z0_pid.setpoint = self.target_angle
        start_time = 0.0
        n = 0
        acl = 0
        while self.turn:
            start_time = time.time()
            if abs(self.actual_angle - self.target_angle) > 45:
                self.z1_pid1.setpoint = 1.5 * (angle / abs(angle))
                self.z1_pid1.update(self.actual_angle_v)
                self.v_z += self.rpm((self.z1_pid1.output * (self.wheel_ly + self.wheel_lx)) * 1000) # 逆运动学解算后转换为转/分钟
                self.v_z_pub.publish(str(self.v_z))
            else:
                if acl == 0:
                    acl = 1
                    self.z1_pid1.clear()
                self.z0_pid.update(self.actual_angle)
                self.z1_pid1.setpoint = (self.z0_pid.output / 180) * math.pi # 外环输出为内环输入
                self.z1_pid1.update(self.actual_angle_v)
                self.v_z += self.rpm((self.z1_pid1.output * (self.wheel_ly + self.wheel_lx)) * 1000) # 逆运动学解算后转换为转/分钟
                self.v_z_pub.publish(str(self.v_z))
                if abs(self.actual_angle - self.target_angle) < 0.5: # 稳定性判断
                    n += 1
                    if n >= 20: # 保证稳定验证的可靠性，防止误判断
                        self.z0_pid.clear()
                        self.z1_pid1.clear()
                        self.v_z = 0
                        self.v_z_pub.publish(str(self.v_z))
                        rospy.sleep(0.1)
                        n = 0
                        self.error_angle = (self.actual_angle - self.target_angle) # 在陀螺仪角度置零之前保存目前的误差
                        self.set_angle_zero() # 陀螺仪角度置零
                        rospy.sleep(0.1)
                        self.turn_1 = False
                        self.turn = False # 稳定之后，停止转弯
                        break
                else:
                    n = 0
            if time.time() - start_time < 0.005:
                rospy.sleep(0.005 - (time.time() - start_time))

    def circle_x_pid(self): # x靶向pid
        self.if_x_pid = True
        while self.if_start:
            if self.actual_x is not None:
                self.x_pid.setpoint = self.target_x
                self.x_pid.update(self.actual_x)
                self.v_x = self.x_pid.output
                self.v_x_pub.publish(str(self.v_x))
                if not self.if_x_pid:
                    self.x_pid.clear()
                    self.v_x = 0
                    self.v_x_pub.publish(str(self.v_x))
                    break
            else:
                self.x_pid.clear()
                self.v_x = self.x_pid.output
                self.v_x_pub.publish(str(self.v_x))
                rospy.sleep(0.01)

    def circle_y_pid(self): # y靶向pid
        self.if_y_pid = True
        while self.if_start:
            if self.actual_y is not None:
                self.y_pid.setpoint = self.target_y
                self.y_pid.update(self.actual_y)
                self.v_y = self.y_pid.output
                self.v_y_pub.publish(str(self.v_y))
                if not self.if_y_pid:
                    self.y_pid.clear()
                    self.v_y = 0
                    self.v_y_pub.publish(str(self.v_y))
                    break
            else:
                self.y_pid.clear()
                self.v_y = self.y_pid.output
                self.v_y_pub.publish(str(self.v_y))
                rospy.sleep(0.01)
    
    def circle_pid(self, x = 0.5, y = 0.5, color = "all", P = 10, I = 0.0, D = 0.0, up_i = 5, error = 0.05): # 靶心定位
        n = 0
        m = 0
        self.x_pid.change(P, I, D, up_i)
        self.y_pid.change(P, I, D, up_i)
        directive = color + "_open"
        self.if_eyes_pub.publish(directive)
        self.target_x = x
        self.target_y = y
        threading.Thread(target=self.circle_x_pid).start()
        threading.Thread(target=self.circle_y_pid).start()
        while 1:
            if all((
                self.actual_x is not None and abs(self.actual_x - self.target_x) < error,
                self.actual_y is not None and abs(self.actual_y - self.target_y) < error
            )):
                n += 1
                #self.x_pid.clear()
                #self.y_pid.clear()
            else:
                n = 0
            if abs(round(self.v_x + self.v_y)) == 0 and abs(round(self.v_x - self.v_y)) == 0:
                m += 1
            else:
                m = 0
            #if n >= 5 and m >= 5: # 保证稳定验证的可靠性，防止误判断
            if n >= 30 or m >= 30: # 保证稳定验证的可靠性，防止误判断
            #if n >= 10: # 保证稳定验证的可靠性，防止误判断
                self.if_y_pid = False
                self.if_x_pid = False
                directive = color + "_close"
                self.if_eyes_pub.publish(directive)
                self.actual_x = None
                self.actual_y = None
                n = 0
                m = 0
                break
            else:
                rospy.sleep(0.01)

    def go_straight_change_t(self, v, t): # 纵向变速t秒至v
        start_time = time.time()
        last_time = time.time()
        target_v = v
        while time.time() - start_time < t:
            current_time = time.time()
            delta_time = current_time - last_time  # 计算循环一次的时间

            gap_v = target_v - self.v_x
            gap_time = t - (last_time - start_time)
            a = gap_v/gap_time
            last_time = current_time

            self.v_x += a*delta_time

            if a >= 0:
                self.v_x = min(self.v_x, target_v)
                self.v_x_pub.publish(str(self.v_x))
            else:
                self.v_x = max(self.v_x, target_v)
                self.v_x_pub.publish(str(self.v_x))
        self.v_x = target_v
        self.v_x_pub.publish(str(self.v_x))

    def go_straight_fixed_t(self, v, t): # 定时间的纵向匀速行驶
        start_time = time.time()
        while time.time() - start_time < t:
            self.v_x = v
            self.v_x_pub.publish(str(self.v_x))

    def go_straight_t(self, v, t, up_time, down_time): # 定时间的加——匀——减纵向运动
        time0 = t*up_time
        time2 = t*down_time
        time1 = t - (time0 + time2)
        self.go_straight_change_t(v, time0)
        self.go_straight_fixed_t(v, time1)
        self.go_straight_change_t(0.0, time2)

    def go_lateral_change_t(self, v, t): # 横向变速t秒至v
        start_time = time.time()
        last_time = time.time()
        target_v = v
        while time.time() - start_time < t:
            current_time = time.time()
            delta_time = current_time - last_time  # 计算循环一次的时间

            gap_v = target_v - self.v_y
            gap_time = t - (last_time - start_time)
            a = gap_v/gap_time
            last_time = current_time

            self.v_y += a*delta_time

            if a >= 0:
                self.v_y = min(self.v_y, target_v)
                self.v_y_pub.publish(str(self.v_y))
            else:
                self.v_y = max(self.v_y, target_v)
                self.v_y_pub.publish(str(self.v_y))
        self.v_y = target_v
        self.v_y_pub.publish(str(self.v_y))

    def go_lateral_fixed_t(self, v, t): # 定时间的横向匀速行驶
        start_time = time.time()
        while time.time() - start_time < t:
            self.v_y = v
            self.v_y_pub.publish(str(self.v_y))

    def go_lateral_t(self, v, t, up_time, down_time): # 定时间的加——匀——减横向运动
        time0 = t*up_time
        time2 = t*down_time
        time1 = t - (time0 + time2)
        self.go_lateral_change_t(v, time0)
        self.go_lateral_fixed_t(v, time1)
        self.go_lateral_change_t(0.0, time2)

    def rpm(self, v): # mm/s转成转/分钟
        v_rpm = 60*v/self.wheel_l
        return v_rpm

    def mms(self, v): # 转/分钟转成mm/s
        v_mms = self.wheel_l*v/60
        return v_mms

    def go_straight_change_l(self, v, l): # 纵向变速至v行驶l毫米
        current_l = abs(self.l_x)
        last_l = current_l
        target_v = v
        current_time = time.time()
        last_time = current_time
        delta_time = 0.0
        last_v_x = 0.5
        rospy.logwarn("变速x向直行")
        while abs(self.l_x) < l:
            current_l = abs(self.l_x)
            last_time = current_time

            gap_l = l - last_l
            if self.l_x < 0:
                gap_l = - gap_l
            a = (self.mms(target_v)**2 - self.mms(self.v_x)**2)/(2*gap_l)
            last_l = current_l
            
            self.v_x = self.rpm(self.mms(self.v_x) + a*delta_time)

            if a >= 0:
                self.v_x = min(self.v_x, target_v)
            else:
                self.v_x = max(self.v_x, target_v)
            if target_v == 0:
                if abs(self.v_x) >= 0.5:
                    last_v_x = self.v_x
                else:
                    self.v_x = last_v_x
            self.v_x_pub.publish(str(self.v_x))

            current_time = time.time()
            delta_time = current_time - last_time  # 计算循环一次的时间
        print("x速度:" + str(self.v_x))
        print("x位移:" + str(self.l_x))
        self.v_x = target_v
        self.v_x_pub.publish(str(self.v_x))
    
    def go_straight_fixed_l(self, v, l): # 纵向匀速行驶l毫米
        last_time = time.time() # 放第一行误差比较小
        delta_l = 0.0
        last_l = abs(self.l_x)
        rospy.logwarn("匀速x向直行")
        while abs(self.l_x) < l - delta_l:
            last_l = abs(self.l_x)
            self.v_x = v
            self.v_x_pub.publish(str(self.v_x))
            delta_l = abs(self.l_x) - last_l  # 计算循环一次的路程
        print("x速度:" + str(self.v_x))
        print("x位移:" + str(self.l_x))

    def go_straight_l(self, v, l, up_l, down_l): # 定距离的加——匀——减纵向运动
        l0 = l*up_l
        l2 = l*down_l
        l1 = l - l2
        self.l_x = 0.0
        self.is_get_l_x = True
        self.go_straight_change_l(v, l0)
        self.go_straight_fixed_l(v, l1)
        self.go_straight_change_l(0.0, l)
        self.is_get_l_x = False

    def go_lateral_change_l(self, v, l): # 横向变速至v行驶l毫米
        current_l = abs(self.l_y)
        last_l = current_l
        target_v = v
        current_time = time.time()
        last_time = current_time
        delta_time = 0.0
        last_v_y = 0.5
        rospy.logwarn("变速y向直行")
        while abs(self.l_y) < l:
            current_l = abs(self.l_y)
            last_time = current_time

            gap_l = l - last_l
            if self.l_y < 0:
                gap_l = - gap_l
            a = (self.mms(target_v)**2 - self.mms(self.v_y)**2)/(2*gap_l)
            last_l = current_l
            
            self.v_y = self.rpm(self.mms(self.v_y) + a*delta_time)

            if a >= 0:
                self.v_y = min(self.v_y, target_v)
            else:
                self.v_y = max(self.v_y, target_v)
            if target_v == 0:
                if abs(self.v_y) >= 0.5:
                    last_v_y = self.v_y
                else:
                    self.v_y = last_v_y
            self.v_y_pub.publish(str(self.v_y))

            current_time = time.time()
            delta_time = current_time - last_time  # 计算循环一次的时间
        print("y速度:" + str(self.v_y))
        print("y位移:" + str(self.l_y))
        self.v_y = target_v
        self.v_y_pub.publish(str(self.v_y))

    def go_lateral_fixed_l(self, v, l): # 横向匀速行驶l毫米
        last_time = time.time() # 放第一行误差比较小
        delta_l = 0.0
        last_l = abs(self.l_y)
        rospy.logwarn("匀速y向直行")
        while abs(self.l_y) < l - delta_l:
            last_l = abs(self.l_y)
            self.v_y = v
            self.v_y_pub.publish(str(self.v_y))
            delta_l = abs(self.l_y) - last_l  # 计算循环一次的路程
        print("y速度:" + str(self.v_y))
        print("y位移:" + str(self.l_y))

    def go_lateral_l(self, v, l, up_l, down_l): # 定距离的加——匀——减横向运动
        l0 = l*up_l
        l2 = l*down_l
        l1 = l - l2
        self.l_y = 0.0
        self.is_get_l_y = True
        self.go_lateral_change_l(v, l0)
        self.go_lateral_fixed_l(v, l1)
        self.go_lateral_change_l(0.0, l)
        self.is_get_l_y = False

    def go_round(self, angle, r, d): # 依据v = wr在角度pid的同时直走实现差速转弯，d控制旋向
        threading.Thread(target=self.turn_pid, args = (angle, )).start()
        while self.turn:
            self.v_x = d * self.rpm(self.actual_angle_v * r * 1000) # r的单位是米
            self.v_x_pub.publish(str(self.v_x))
        self.v_x_pub.publish("0")

    def go_fuck(self, angle1, v, l, angle2): # 旋转的同时沿某方向行走
        threading.Thread(target=self.turn_pid1, args = (angle1, )).start()
        last_time = time.time()
        l_now = 0.0
        while abs(l_now) < l:
            delta_time = time.time() - last_time
            last_time = time.time()
            l_now += delta_time * self.wheel_l * (v/60)
            if self.turn_1:
                angle = angle2
            else:
                angle = angle2 - angle1
                if angle < -180:
                    angle = angle + 360
            delta_angle = math.radians(angle - self.actual_angle)
            self.v_x = v * math.cos(delta_angle)
            self.v_y = -(v * math.sin(delta_angle))
            self.v_x_pub.publish(str(self.v_x))
            self.v_y_pub.publish(str(self.v_y))
        self.v_x_pub.publish("0")
        self.v_y_pub.publish("0")
        while self.turn:
            rospy.sleep(0.005)

    def set_servo(self, angle1, angle2, angle3): # 控制舵机
        msg = str(angle1) + ',' + str(angle2) + ',' + str(angle3)
        self.angle_servo_pub.publish(msg)
        self.servo_1 = angle1
        self.servo_2 = angle2
        self.servo_3 = angle3

    def control_led(self, move): # 开关灯操作
        if move == 1:
            self.if_led_pub.publish("True")
        elif move == 0:
            self.if_led_pub.publish("False")

    def control_gm65(self, move): # 控制扫码
        if move == 1:
            self.if_gm65_pub.publish("True")
        elif move == 0:
            self.if_gm65_pub.publish("False")

    def start_run(self):
        self.straight_thread.start() # 开始直线pid
        self.l_x_thread.start() # 开启x里程计
        self.l_y_thread.start() # 开启y里程计

        while self.is_running:
            if self.if_start: # 运行开关
                try:
                    # ----------一----------

                    # ----------出库到达扫码区----------
                    self.control_led(1)

                    #threading.Thread(target=self.go_lateral_l, args = (-40, 180, 0.5, 0.5, )).start()
                    self.go_lateral_l(-50, 180, 0.5, 0.5)
                    rospy.sleep(0.1)
                    self.go_straight_l(-150, 600, 0.5, 0.5)
                    rospy.sleep(0.1)

                    # 扫码
                    self.if_sp = False
                    self.v_z_pub.publish(str(0))
                    self.control_gm65(1)
                    while 1:
                        if self.task_get:
                            self.control_gm65(0)
                            self.if_sp = True
                            break
                        else:
                            rospy.sleep(0.01)

                    # ----------前往原料区----------
                    threading.Thread(target=self.go_lateral_l, args = (20, 20, 0.5, 0.5, )).start()
                    self.set_servo(self.servo1[1], self.servo2[1], self.servo3[self.task[0][0] - 1]) # 容器转到位
                    self.go_straight_l(-150, 500, 0.5, 0.5)
                    rospy.sleep(0.1)

                    # 瞄准物料
                    self.hand_h_pub.publish("150") # 爪子放下
                    self.circle_pid(self.x_center, self.y_center, "all", 20, 0, 0, 5)
                    self.circle_pid(self.x_center, self.y_center, "all", 20, 0, 0, 5)
                    self.circle_pid(self.x_center, self.y_center, "all", 20, 0, 0, 5)

                    # 抓第一个
                    self.pick_up_from_rma(self.task[0][0] - 1)
                    #threading.Thread(target=self.pick_up_detect, args = (self.task[0][0] - 1, )).start()
                    self.put_it_in(self.task[0][0] - 1)
                    self.set_servo(self.servo1[1], self.servo2[1], self.servo3[self.task[0][0] - 1]) # 云台转到外面
                    rospy.sleep(0.5)
                    self.hand_h_pub.publish("150") # 爪子放下
                    if self.task[0][1] == 2:
                        rospy.sleep(3)
                    else:
                        rospy.sleep(0.5)

                    # 抓第二个
                    self.pick_up_from_rma(self.task[0][1] - 1)
                    self.put_it_in(self.task[0][1] - 1)
                    self.set_servo(self.servo1[1], self.servo2[1], self.servo3[self.task[0][1] - 1]) # 云台转到外面
                    rospy.sleep(0.5)
                    self.hand_h_pub.publish("150") # 爪子放下
                    if self.task[0][2] == 2:
                        rospy.sleep(3)
                    else:
                        rospy.sleep(0.5)

                    # 抓第三个
                    self.pick_up_from_rma(self.task[0][2] - 1)
                    self.put_it_in(self.task[0][2] - 1)
                    rospy.sleep(0.1)

                    # ----------前往粗加工区----------
                    self.hand_h_pub.publish("0")
                    self.go_lateral_l(-50, 20, 0.5, 0.5)
                    rospy.sleep(0.1)
                    self.go_straight_l(-125, 800, 0.5, 0.5)
                    rospy.sleep(0.1)
                    self.turn_pid(-90)
                    rospy.sleep(0.1)

                    self.go_straight_l(-125, 900, 0.5, 0.5)
                    rospy.sleep(0.1)

                    # 转云台往前走
                    self.set_servo(self.servo1[1], self.servo2[1], self.servo3[self.task[0][0] - 1])
                    self.go_lateral_l(50, 20, 0.5, 0.5)
                    rospy.sleep(0.1)

                    # 依次放地上
                    self.put_it_on_gnd(0, 0, 255)

                    # 依次从地上拿回来
                    self.put_it_from_gnd(0)
                    self.hand_h_pub.publish("0")

                    # ----------前往暂存区----------
                    self.go_lateral_l(-50, 80, 0.5, 0.5)
                    rospy.sleep(0.1)

                    #self.set_servo(self.servo1[0], self.servo2[1], self.servo3[self.task[0][2] - 1]) # 云台转到里面

                    self.go_fuck(-90, 70, 690, -175)
                    rospy.sleep(0.1)
                    #self.go_straight_l(-150, 820, 0.5, 0.5)
                    #rospy.sleep(0.1)
                    #self.turn_pid(-90)
                    #rospy.sleep(0.1)

                    self.go_straight_l(-125, 800, 0.5, 0.5)
                    rospy.sleep(0.1)

                    # 变身！
                    self.set_servo(self.servo1[1], self.servo2[1], self.servo3[self.task[0][0] - 1]) # 云台转到外面
                    self.hand_h_pub.publish("0")
                    rospy.sleep(0.1)

                    # 依次放地上
                    self.put_it_on_gnd(0, 0, 255)

                    # 到绿色
                    self.hand_h_pub.publish("0")
                    self.move_from_a_to_b(self.color_pos[self.task[0][2] - 1], self.color_pos[1])
                    rospy.sleep(0.1)
                    self.aim_2(1, "150")
                    rospy.sleep(0.1)
                    self.go_lateral_l(-50, 20, 0.5, 0.5)

                    # ----------二----------

                    # ----------前往原料区----------
                    self.hand_h_pub.publish("0")
                    self.turn_pid(90)
                    rospy.sleep(0.1)

                    #self.set_servo(self.servo1[0], self.servo2[1], self.servo3[self.task[0][2] - 1]) # 云台转到里面

                    self.go_straight_l(300, 1800, 0.2, 0.5)
                    rospy.sleep(0.1)
                    #self.go_straight_l(-150, 880, 0.5, 0.5)
                    #rospy.sleep(0.1)
                    #self.turn_pid(-90)
                    #rospy.sleep(0.1)

                    self.set_servo(self.servo1[1], self.servo2[1], self.servo3[self.task[1][0] - 1]) # 容器转到位
                    self.turn_pid(90)
                    rospy.sleep(0.1)
                    self.go_lateral_l(50, 20, 0.5, 0.5)
                    rospy.sleep(0.1)

                    # 瞄准物料
                    self.hand_h_pub.publish("150") # 爪子放下
                    self.circle_pid(self.x_center, self.y_center, "all", 20, 0, 0, 5)
                    self.circle_pid(self.x_center, self.y_center, "all", 20, 0, 0, 5)
                    self.circle_pid(self.x_center, self.y_center, "all", 20, 0, 0, 5)

                    # 抓第一个
                    self.pick_up_from_rma(self.task[1][0] - 1)
                    self.put_it_in(self.task[1][0] - 1)
                    self.set_servo(self.servo1[1], self.servo2[1], self.servo3[self.task[1][0] - 1]) # 云台转到外面
                    rospy.sleep(0.5)
                    self.hand_h_pub.publish("150") # 爪子放下
                    if self.task[1][1] == 2:
                        rospy.sleep(3)
                    else:
                        rospy.sleep(0.5)

                    # 抓第二个
                    self.pick_up_from_rma(self.task[1][1] - 1)
                    self.put_it_in(self.task[1][1] - 1)
                    self.set_servo(self.servo1[1], self.servo2[1], self.servo3[self.task[1][1] - 1]) # 云台转到外面
                    rospy.sleep(0.5)
                    self.hand_h_pub.publish("150") # 爪子放下
                    if self.task[1][2] == 2:
                        rospy.sleep(3)
                    else:
                        rospy.sleep(0.5)

                    # 抓第三个
                    self.pick_up_from_rma(self.task[1][2] - 1)
                    self.put_it_in(self.task[1][2] - 1)
                    rospy.sleep(0.1)

                    # ----------前往粗加工区----------
                    self.hand_h_pub.publish("0")
                    self.go_lateral_l(-50, 20, 0.5, 0.5)
                    rospy.sleep(0.1)
                    self.go_straight_l(-125, 800, 0.5, 0.5)
                    rospy.sleep(0.1)
                    self.turn_pid(-90)
                    rospy.sleep(0.1)

                    self.go_straight_l(-125, 900, 0.5, 0.5)
                    rospy.sleep(0.1)

                    # 转云台往前走
                    self.set_servo(self.servo1[1], self.servo2[1], self.servo3[self.task[0][0] - 1])
                    self.go_lateral_l(50, 20, 0.5, 0.5)
                    rospy.sleep(0.1)

                    # 依次放地上
                    self.put_it_on_gnd(1, 0, 255)

                    # 依次从地上拿回来
                    self.put_it_from_gnd(1)
                    self.hand_h_pub.publish("0")

                    # ----------前往暂存区----------
                    self.go_lateral_l(-40, 80, 0.5, 0.5)
                    rospy.sleep(0.1)

                    #self.set_servo(self.servo1[0], self.servo2[1], self.servo3[self.task[0][2] - 1]) # 云台转到里面

                    self.go_fuck(-90, 70, 690, -175)
                    rospy.sleep(0.1)
                    #self.go_straight_l(-150, 820, 0.5, 0.5)
                    #rospy.sleep(0.1)
                    #self.turn_pid(-90)
                    #rospy.sleep(0.1)

                    self.go_straight_l(-125, 800, 0.5, 0.5)
                    rospy.sleep(0.1)

                    # 变身！
                    self.set_servo(self.servo1[1], self.servo2[1], self.servo3[self.task[1][0] - 1]) # 云台转到外面
                    self.hand_h_pub.publish("0")
                    rospy.sleep(0.1)

                    # 依次放地上
                    self.put_it_on_gnd(1, 1, 150)

                    # 到红色
                    self.hand_h_pub.publish("50")
                    self.move_from_a_to_b(self.color_pos[self.task[1][2] - 1], self.color_pos[0])
                    rospy.sleep(0.1)
                    
                    # ----------回家！！！----------
                    self.hand_h_pub.publish("0")
                    self.go_lateral_l(-40, 80, 0.5, 0.5)
                    rospy.sleep(0.1)

                    #self.set_servo(self.servo1[0], self.servo2[1], self.servo3[self.task[0][2] - 1]) # 云台转到里面

                    self.go_fuck(-90, 80, 730, -175)
                    rospy.sleep(0.1)

                    self.go_straight_l(-300, 1910, 0.2, 0.5)
                    rospy.sleep(0.1)
                    self.go_lateral_l(150, 140, 0.5, 0.5)
                    self.if_start = False # 流程结束

                except Exception as e:
                    rospy.logwarn(str(e))
            else:
                rospy.sleep(0.1) # 加sleep防止过度占用cpu

    def put_it_out(self, n, h = "255"): # 放置物块
        self.hand_h_pub.publish("0") # 爪子升起
        rospy.sleep(0.5)
        self.set_servo(self.servo1[0], self.servo2[1], self.servo3[n]) # 容器转到位
        rospy.sleep(0.8)
        self.hand_h_pub.publish("40") # 爪子放下
        rospy.sleep(0.2)
        self.set_servo(self.servo1[0], self.servo2[0], self.servo3[n]) # 抓！
        rospy.sleep(0.4)
        self.hand_h_pub.publish("0") # 爪子生气
        rospy.sleep(0.2)
        self.set_servo(self.servo1[1], self.servo2[0], self.servo3[n]) # 云台转到外面
        rospy.sleep(0.5)
        self.hand_h_pub.publish(h) # 爪子放下
        rospy.sleep(0.8)
        self.set_servo(self.servo1[1], self.servo2[1], self.servo3[n]) # 放！

    def put_it_in(self, n): # 收纳物块
        self.if_put_it_in = True
        self.set_servo(self.servo1[0], self.servo2[0], self.servo3[n]) # 容器转到位
        rospy.sleep(0.8)
        self.hand_h_pub.publish("40") # 爪子放下
        rospy.sleep(0.1)
        self.set_servo(self.servo1[0], self.servo2[1], self.servo3[n]) # 放！
        rospy.sleep(0.2)
        self.hand_h_pub.publish("0") # 爪子生气
        rospy.sleep(0.2)
        self.if_put_it_in = False

    def put_it_in_from_gnd(self, n): # 从地面收纳物块
        self.set_servo(self.servo1[1], self.servo2[0], self.servo3[n]) # 抓！
        rospy.sleep(0.4)
        self.hand_h_pub.publish("0")
        rospy.sleep(0.5)
        self.put_it_in(n)
        self.set_servo(self.servo1[1], self.servo2[1], self.servo3[n]) # 云台转到外面

    def pick_up_from_rma(self, color_n): # 从圆盘机抓取物料
        directive = self.task_color[color_n] + "_open"
        self.if_eyes_pub.publish(directive)
        n = 0
        while (1):
            try:
                if self.xy_color == self.task_color[color_n]:
                    if self.actual_x is not None and self.actual_y is not None and abs(self.actual_x - self.x_center) <= 0.15 and abs(self.actual_y - self.y_center) <= 0.15:
                        n += 1
                        if n >= 20:
                            self.set_servo(self.servo1[1], self.servo2[0], self.servo3[color_n]) # 抓
                            rospy.sleep(0.5)
                            self.hand_h_pub.publish("0") # 爪子生气
                            rospy.sleep(0.5)
                            break
                    else:
                        n = 0
                else:
                    rospy.sleep(0.01)
            except Exception as e:
                rospy.logwarn(str(e))
        directive = self.task_color[color_n] + "_close"
        self.if_eyes_pub.publish(directive)

    def pick_up_detect(self, color_n): # 夹持检测
        directive = self.task_color[color_n] + "_open"
        self.if_eyes_pub.publish(directive)
        n = 0
        rospy.sleep(0.5)
        while (1):
            if self.if_put_it_in:
                try:
                    if self.xy_color == self.task_color[color_n]:
                        if self.actual_x is not None and self.actual_y is not None and abs(self.actual_x - self.x_center) <= 0.01 and abs(self.actual_y - self.y_center) <= 0.01:
                            n += 1
                    else:
                        rospy.sleep(0.01)
                except Exception as e:
                    rospy.logwarn(str(e))
            else:
                break
        if n >= 20:
            self.pick_up = True
        directive = self.task_color[color_n] + "_close"
        self.if_eyes_pub.publish(directive)

    def move_from_a_to_b(self, a, b): # 色环两两之间相对运动
        if b - a < 0:
            self.go_straight_l(-50, abs(a - b), 0.5, 0.5)
        elif b - a > 0:
            self.go_straight_l(50, abs(a - b), 0.5, 0.5)
        else:
            rospy.sleep(0.01)

    def aim_0(self, n, h = 255): # 精确瞄准
        self.up_low_pub.publish("0") # 低位阈值
        self.hand_h_pub.publish(str(h))
        self.circle_pid(self.x_center, self.y_center, self.task_color[n], 40, 0, 30, 0, 0.0005)
        #self.circle_pid(self.x_center, self.y_center, self.task_color[n], 40, 0, 30, 0, 0.01)
        rospy.sleep(0.1)

    def aim_1(self, n, h = 255): # 非精确瞄准1
        self.up_low_pub.publish("0") # 低位阈值
        self.hand_h_pub.publish(str(h))
        self.circle_pid(self.x_center, 0.65, self.task_color[n], 40, 0, 30, 0)
        rospy.sleep(0.1)

    def aim_2(self, n, h = 255): # 非精确瞄准2
        self.up_low_pub.publish("0") # 低位阈值
        self.hand_h_pub.publish(str(h))
        self.circle_pid(self.x_center, self.y_center, self.task_color[n], 40, 0, 10, 0, 0.01)
        rospy.sleep(0.1)

    def aim_middle(self, n = 1, h = 255): # 瞄准任务点中心（大致定位，非精确）,初赛地图为绿色
        self.up_low_pub.publish("1") # 高位阈值
        self.hand_h_pub.publish(str(h - 100))
        self.circle_pid(self.x_center, self.y_center, self.task_color[n], 78, 0, 168, 5, 0.002)
        rospy.sleep(0.1)

    def put_it_on_gnd(self, n, m, h = 255): # 放地上
        # 瞄准绿环
        #self.aim_middle(1, h)
        # 到达顺序一色环
        self.move_from_a_to_b(self.color_pos[1], self.color_pos[self.task[n][0] - 1])
        # 瞄准
        if m == 0:
            self.aim_0(self.task[n][0] - 1, h)
        else:   
            self.aim_2(self.task[n][0] - 1, h)
        # 容器到地上
        self.if_sp = False
        self.v_z_pub.publish(str(0))
        self.put_it_out(self.task[n][0] - 1, str(h))
        rospy.sleep(0.5)
        self.if_sp = True
        # 到达顺序二色环
        self.hand_h_pub.publish(str(h - 100))
        rospy.sleep(0.2)
        self.move_from_a_to_b(self.color_pos[self.task[n][0] - 1], self.color_pos[self.task[n][1] - 1])
        rospy.sleep(0.1)
        # 瞄准
        if m == 0:
            self.aim_0(self.task[n][1] - 1, h)
        else:   
            self.aim_2(self.task[n][1] - 1, h)
        # 容器到地上
        self.if_sp = False
        self.v_z_pub.publish(str(0))
        self.put_it_out(self.task[n][1] - 1, str(h))
        rospy.sleep(0.5)
        self.if_sp = True
        # 到达顺序三色环
        self.hand_h_pub.publish(str(h - 100))
        rospy.sleep(0.2)
        self.move_from_a_to_b(self.color_pos[self.task[n][1] - 1], self.color_pos[self.task[n][2] - 1])
        rospy.sleep(0.1)
        # 瞄准
        if m == 0:
            self.aim_0(self.task[n][2] - 1, h)
        else:   
            self.aim_2(self.task[n][2] - 1, h)
        # 容器到地上
        self.if_sp = False
        self.v_z_pub.publish(str(0))
        self.put_it_out(self.task[n][2] - 1, str(h))
        rospy.sleep(0.5)
        self.if_sp = True
       
    def put_it_from_gnd(self, n): # 从地上拿回来
        # 到达顺序一色环
        self.hand_h_pub.publish("155")
        rospy.sleep(0.2)
        self.move_from_a_to_b(self.color_pos[self.task[n][2] - 1], self.color_pos[self.task[n][0] - 1])
        rospy.sleep(0.1)
        # 瞄准
        self.aim_1(self.task[n][0] - 1, 255)
        # 放回容器
        self.put_it_in_from_gnd(self.task[n][0] - 1)
        # 到达顺序二色环
        self.move_from_a_to_b(self.color_pos[self.task[n][0] - 1], self.color_pos[self.task[n][1] - 1])
        rospy.sleep(0.1)
        # 瞄准
        self.aim_1(self.task[n][1] - 1, 255)
        # 放回容器
        self.put_it_in_from_gnd(self.task[n][1] - 1)
        # 到达顺序三色环
        self.move_from_a_to_b(self.color_pos[self.task[n][1] - 1], self.color_pos[self.task[n][2] - 1])
        rospy.sleep(0.1)
        # 瞄准
        self.aim_1(self.task[n][2] - 1, 255)
        # 放回容器
        self.put_it_in_from_gnd(self.task[n][2] - 1)
        # 到红色
        self.move_from_a_to_b(self.color_pos[self.task[n][2] - 1], self.color_pos[0])
        rospy.sleep(0.1)

if __name__ == "__main__":
    J2RunWinNode('j2runwin')
