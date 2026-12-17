#!/usr/bin/env python3
"""Standalone local ROS 2 sensor monitor; no control outputs."""
import math
import time
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32


class SensorMonitor(Node):
    def __init__(self):
        super().__init__('farmmate_sensor_monitor')
        self.values = {key: None for key in ('temperature', 'humidity', 'light')}
        self.times = dict.fromkeys(self.values, 0.0)
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subs = [self.create_subscription(Float32, '/farmmate/sensor/' + topic,
                    lambda msg, name=name: self.receive(name, msg), qos)
                    for name, topic in (('temperature', 'temperature_c'),
                                        ('humidity', 'humidity_percent'), ('light', 'light_raw'))]
        self.root = tk.Tk()
        self.root.title('FarmMate - Sensor Monitor')
        self.root.geometry('420x260')
        self.status = tk.StringVar(value='Waiting for sensor data...')
        ttk.Label(self.root, text='FarmMate 센서 확인', font=('', 18, 'bold')).pack(pady=20)
        ttk.Label(self.root, textvariable=self.status, justify='left', font=('', 14)).pack(pady=10)
        ttk.Label(self.root, text='조도는 lux가 아닌 ADC 원시값 (0~4095)').pack(pady=10)
        self.root.protocol('WM_DELETE_WINDOW', self.root.destroy)
        self.tick()

    def receive(self, name, msg):
        if math.isfinite(msg.data) and (name != 'light' or 0 <= msg.data <= 4095):
            self.values[name], self.times[name] = msg.data, time.monotonic()

    def tick(self):
        rclpy.spin_once(self, timeout_sec=0)
        now = time.monotonic()
        values = {k: (v if v is not None and now - self.times[k] < 8 else None)
                  for k, v in self.values.items()}
        temperature = '--' if values['temperature'] is None else f"{values['temperature']:.1f} °C"
        humidity = '--' if values['humidity'] is None else f"{values['humidity']:.1f} %"
        light = '--' if values['light'] is None else str(round(values['light']))
        self.status.set(f'온도: {temperature}\n습도: {humidity}\n조도 RAW: {light}')
        self.root.after(100, self.tick)


def main():
    rclpy.init()
    node = SensorMonitor()
    try:
        node.root.mainloop()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
