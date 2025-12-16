#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
松灵Tracer2底盘数据收集脚本
订阅底盘状态、里程计和控制命令话题，并将数据保存到CSV文件
"""

import rospy
import csv
import os
from datetime import datetime
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tracer_msgs.msg import TracerStatus
import signal
import sys


class TracerDataCollector:
    def __init__(self, output_dir="~/tracer_data"):
        """
        初始化数据收集器
        
        Args:
            output_dir: 数据保存目录
        """
        
        # 展开用户目录
        self.output_dir = os.path.expanduser(output_dir)
        os.makedirs(self.output_dir, exist_ok=True)
        
        # 生成文件名（带时间戳）
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.csv_file = os.path.join(self.output_dir, f"tracer_data_{timestamp}.csv")
        
        # 数据缓存
        self.latest_status = None
        self.latest_odom = None
        self.latest_cmd_vel = None
        
        # CSV文件设置
        self.csv_file_handle = None
        self.csv_writer = None
        self.setup_csv()
        
        # 订阅话题
        rospy.Subscriber('/tracer_status', TracerStatus, self.status_callback)
        rospy.Subscriber('/odom', Odometry, self.odom_callback)
        rospy.Subscriber('/cmd_vel', Twist, self.cmd_vel_callback)
        
        # 注册信号处理
        signal.signal(signal.SIGINT, self.signal_handler)
        signal.signal(signal.SIGTERM, self.signal_handler)
        
        rospy.loginfo(f"数据收集器已启动，数据将保存到: {self.csv_file}")
        rospy.loginfo("按 Ctrl+C 停止收集并保存数据")
        
    def setup_csv(self):
        """设置CSV文件并写入表头"""
        self.csv_file_handle = open(self.csv_file, 'w', newline='', encoding='utf-8')
        self.csv_writer = csv.writer(self.csv_file_handle)
        
        # 写入表头
        header = [
            'timestamp',  # 时间戳
            # 控制命令
            'cmd_linear_x', 'cmd_linear_y', 'cmd_angular_z',
            # 底盘状态
            'linear_velocity', 'angular_velocity',
            'base_state', 'control_mode', 'fault_code', 'battery_voltage',
            'left_odometer', 'right_odometer',
            # 电机状态
            'motor_0_rpm', 'motor_1_rpm',
            # 里程计数据
            'odom_x', 'odom_y', 'odom_z',
            'odom_quat_x', 'odom_quat_y', 'odom_quat_z', 'odom_quat_w',
            'odom_linear_x', 'odom_linear_y', 'odom_angular_z',
            # 灯光状态
            'light_control_enabled', 'front_light_mode', 'front_light_custom'
        ]
        self.csv_writer.writerow(header)
        self.csv_file_handle.flush()
        
    def status_callback(self, msg):
        """底盘状态回调函数"""
        self.latest_status = msg
        self.write_data()
        
    def odom_callback(self, msg):
        """里程计回调函数"""
        self.latest_odom = msg
        
    def cmd_vel_callback(self, msg):
        """控制命令回调函数"""
        self.latest_cmd_vel = msg
        
    def write_data(self):
        """将数据写入CSV文件"""
        if self.latest_status is None:
            return
            
        timestamp = rospy.Time.now().to_sec()
        
        # 提取控制命令数据
        cmd_linear_x = self.latest_cmd_vel.linear.x if self.latest_cmd_vel else 0.0
        cmd_linear_y = self.latest_cmd_vel.linear.y if self.latest_cmd_vel else 0.0
        cmd_angular_z = self.latest_cmd_vel.angular.z if self.latest_cmd_vel else 0.0
        
        # 提取底盘状态数据
        status = self.latest_status
        linear_velocity = status.linear_velocity
        angular_velocity = status.angular_velocity
        base_state = status.base_state
        control_mode = status.control_mode
        fault_code = status.fault_code
        battery_voltage = status.battery_voltage
        left_odometer = status.left_odomter
        right_odometer = status.right_odomter
        
        # 提取电机状态
        motor_0_rpm = status.motor_states[0].rpm if len(status.motor_states) > 0 else 0.0
        motor_1_rpm = status.motor_states[1].rpm if len(status.motor_states) > 1 else 0.0
        
        # 提取里程计数据
        odom_x = self.latest_odom.pose.pose.position.x if self.latest_odom else 0.0
        odom_y = self.latest_odom.pose.pose.position.y if self.latest_odom else 0.0
        odom_z = self.latest_odom.pose.pose.position.z if self.latest_odom else 0.0
        odom_quat_x = self.latest_odom.pose.pose.orientation.x if self.latest_odom else 0.0
        odom_quat_y = self.latest_odom.pose.pose.orientation.y if self.latest_odom else 0.0
        odom_quat_z = self.latest_odom.pose.pose.orientation.z if self.latest_odom else 0.0
        odom_quat_w = self.latest_odom.pose.pose.orientation.w if self.latest_odom else 0.0
        odom_linear_x = self.latest_odom.twist.twist.linear.x if self.latest_odom else 0.0
        odom_linear_y = self.latest_odom.twist.twist.linear.y if self.latest_odom else 0.0
        odom_angular_z = self.latest_odom.twist.twist.angular.z if self.latest_odom else 0.0
        
        # 提取灯光状态
        light_control_enabled = 1 if status.light_control_enabled else 0
        front_light_mode = status.front_light_state.mode
        front_light_custom = status.front_light_state.custom_value
        
        # 写入一行数据
        row = [
            timestamp,
            cmd_linear_x, cmd_linear_y, cmd_angular_z,
            linear_velocity, angular_velocity,
            base_state, control_mode, fault_code, battery_voltage,
            left_odometer, right_odometer,
            motor_0_rpm, motor_1_rpm,
            odom_x, odom_y, odom_z,
            odom_quat_x, odom_quat_y, odom_quat_z, odom_quat_w,
            odom_linear_x, odom_linear_y, odom_angular_z,
            light_control_enabled, front_light_mode, front_light_custom
        ]
        
        self.csv_writer.writerow(row)
        self.csv_file_handle.flush()
        
    def signal_handler(self, sig, frame):
        """信号处理函数，用于优雅退出"""
        rospy.loginfo("\n正在停止数据收集...")
        self.cleanup()
        sys.exit(0)
        
    def cleanup(self):
        """清理资源"""
        if self.csv_file_handle:
            self.csv_file_handle.close()
            rospy.loginfo(f"数据已保存到: {self.csv_file}")
            
    def run(self):
        """运行数据收集"""
        try:
            rospy.spin()
        except rospy.ROSInterruptException:
            pass
        finally:
            self.cleanup()


if __name__ == '__main__':
    try:
        # 初始化ROS节点
        rospy.init_node('tracer_data_collector', anonymous=True)
        
        # 从ROS参数获取输出目录
        output_dir = rospy.get_param('~output_dir', '~/tracer_data')
        
        collector = TracerDataCollector(output_dir=output_dir)
        collector.run()
    except rospy.ROSInterruptException:
        pass

