#!/usr/bin/env python3
# coding:utf-8

import time

class PID:
    def __init__(self, P=0.2, I=0.0, D=0.0, up_i=20.0):
        self.Kp = P
        self.Ki = I
        self.Kd = D
        self.windup_guard = up_i

        self.sample_time = 0.00
        self.current_time = time.time()
        self.last_time = self.current_time

        self.clear()

    def clear(self):
        self.PTerm = 0.0
        self.ITerm = 0.0
        self.DTerm = 0.0
        self.last_error = 0.0
        self.llast_error = 0.0
        self.output = 0.0

    def change(self, P=0.2, I=0.0, D=0.0, up_i=20.0):
        self.Kp = P
        self.Ki = I
        self.Kd = D
        self.windup_guard = up_i

        self.sample_time = 0.00
        self.current_time = time.time()
        self.last_time = self.current_time

        self.clear()

    def update(self, feedback_value):
        error = self.setpoint - feedback_value

        self.current_time = time.time()
        delta_time = self.current_time - self.last_time
        delta_error = error - self.last_error
        self.last_time = self.current_time

        if (delta_time >= self.sample_time):
            self.PTerm = self.Kp * error

            self.ITerm += error
            if (self.ITerm < -self.windup_guard):
                self.ITerm = -self.windup_guard
            elif (self.ITerm > self.windup_guard):
                self.ITerm = self.windup_guard

            self.DTerm = 0.0

            if delta_time > 0:
                self.DTerm = delta_error

            self.last_error = error

            self.output = self.PTerm + (self.Ki * self.ITerm) + (self.Kd * self.DTerm)

    def setKp(self, proportional_gain):
        self.Kp = proportional_gain

    def setKi(self, integral_gain):
        self.Ki = integral_gain

    def setKd(self, derivative_gain):
        self.Kd = derivative_gain

    def setWindup(self, windup):
        self.windup_guard = windup

    def setSampleTime(self, sample_time):
        self.sample_time = sample_time


if __name__ == '__main__':
    ppp = PID(P=0.2, I=0, D=0, up_i=20.0)