#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
松灵Tracer2底盘运动学数据收集脚本（简化版）
- 每次收集开始时自动重置里程计
- 只记录运动学相关信息（位置、速度、加速度等）
"""

import rospy
import csv
import os
from datetime import datetime
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tracer_msgs.msg import TracerStatus
from std_srvs.srv import Empty
import signal
import sys
import math


class SimpleTracerDataCollector:
    def __init__(self, output_dir="~/tracer_data"):
        """
        初始化简化的数据收集器
        
        Args:
            output_dir: 数据保存目录
        """
        
        # 展开用户目录
        self.output_dir = os.path.expanduser(output_dir)
        os.makedirs(self.output_dir, exist_ok=True)
        
        # 生成文件名（带时间戳）
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.csv_file = os.path.join(self.output_dir, f"tracer_kinematics_{timestamp}.csv")
        
        # 数据缓存
        self.latest_status = None
        self.latest_odom = None
        self.latest_cmd_vel = None
        
        # 运动学数据缓存（用于计算加速度）
        self.prev_linear_velocity = 0.0
        self.prev_angular_velocity = 0.0
        self.prev_time = None
        
        # 重置标记
        self.odom_reset_done = False
        
        # CSV文件设置
        self.csv_file_handle = None
        self.csv_writer = None
        self.setup_csv()
        
        # 获取坐标系参数（如果未在main中设置，使用默认值）
        try:
            self.odom_frame = rospy.get_param('~odom_frame', 'odom')
            self.base_frame = rospy.get_param('~base_frame', 'base_link')
        except:
            self.odom_frame = 'odom'
            self.base_frame = 'base_link'
        
        # 订阅话题
        rospy.Subscriber('/tracer_status', TracerStatus, self.status_callback)
        rospy.Subscriber('/odom', Odometry, self.odom_callback)
        rospy.Subscriber('/cmd_vel', Twist, self.cmd_vel_callback)
        
        # 注册信号处理
        signal.signal(signal.SIGINT, self.signal_handler)
        signal.signal(signal.SIGTERM, self.signal_handler)
        
        # 等待话题连接和服务可用
        rospy.loginfo("等待话题连接...")
        rospy.sleep(1.0)
        
        # 重置里程计（使用ROS服务）
        self.reset_odometry()
        
        rospy.loginfo(f"数据收集器已启动，数据将保存到: {self.csv_file}")
        rospy.loginfo("里程计已重置到原点")
        rospy.loginfo("按 Ctrl+C 停止收集并保存数据")
        
    def setup_csv(self):
        """设置CSV文件并写入表头"""
        self.csv_file_handle = open(self.csv_file, 'w', newline='', encoding='utf-8')
        self.csv_writer = csv.writer(self.csv_file_handle)
        
        # 写入表头（只包含运动学相关信息）
        header = [
            'timestamp',           # 时间戳（秒）
            'time_from_start',     # 从开始收集的时间（秒）
            # 位置信息
            'x', 'y', 'yaw',       # 位置和朝向（yaw为弧度）
            # 速度信息
            'linear_velocity',     # 线速度（m/s）
            'angular_velocity',    # 角速度（rad/s）
            'cmd_linear_x',        # 控制命令线速度（m/s）
            'cmd_angular_z',       # 控制命令角速度（rad/s）
            # 加速度信息
            'linear_acceleration',  # 线加速度（m/s²）
            'angular_acceleration', # 角加速度（rad/s²）
            # 里程计原始数据
            'odom_linear_x',       # 里程计线速度x
            'odom_angular_z',      # 里程计角速度
        ]
        self.csv_writer.writerow(header)
        self.csv_file_handle.flush()
        
        # 记录开始时间
        self.start_time = rospy.Time.now()
        
    def reset_odometry(self):
        """通过ROS服务重置里程计到原点"""
        try:
            # 等待服务可用
            rospy.loginfo("等待 /reset_odom 服务...")
            rospy.wait_for_service('/reset_odom', timeout=5.0)
            
            # 创建服务客户端并调用
            reset_service = rospy.ServiceProxy('/reset_odom', Empty)
            reset_service()
            self.odom_reset_done = True
            rospy.loginfo("里程计重置完成（通过ROS服务）")
        except rospy.ROSException as e:
            rospy.logwarn(f"无法连接到 /reset_odom 服务: {e}")
            rospy.logwarn("请确保 tracer_base_node 正在运行")
            self.odom_reset_done = False
    
        
    def quaternion_to_yaw(self, quat):
        """将四元数转换为yaw角（弧度）"""
        # 从四元数提取yaw角
        siny_cosp = 2.0 * (quat.w * quat.z + quat.x * quat.y)
        cosy_cosp = 1.0 - 2.0 * (quat.y * quat.y + quat.z * quat.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return yaw
        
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
        if self.latest_status is None or self.latest_odom is None:
            return
            
        current_time = rospy.Time.now()
        timestamp = current_time.to_sec()
        time_from_start = (current_time - self.start_time).to_sec()
        
        # 提取位置信息
        odom = self.latest_odom
        x = odom.pose.pose.position.x
        y = odom.pose.pose.position.y
        yaw = self.quaternion_to_yaw(odom.pose.pose.orientation)
        
        # 提取速度信息
        status = self.latest_status
        linear_velocity = status.linear_velocity
        angular_velocity = status.angular_velocity
        
        # 提取控制命令
        cmd_linear_x = self.latest_cmd_vel.linear.x if self.latest_cmd_vel else 0.0
        cmd_angular_z = self.latest_cmd_vel.angular.z if self.latest_cmd_vel else 0.0
        
        # 计算加速度
        linear_acceleration = 0.0
        angular_acceleration = 0.0
        
        if self.prev_time is not None:
            dt = (current_time - self.prev_time).to_sec()
            if dt > 0.0:
                linear_acceleration = (linear_velocity - self.prev_linear_velocity) / dt
                angular_acceleration = (angular_velocity - self.prev_angular_velocity) / dt
        
        # 更新缓存
        self.prev_linear_velocity = linear_velocity
        self.prev_angular_velocity = angular_velocity
        self.prev_time = current_time
        
        # 提取里程计原始速度数据
        odom_linear_x = odom.twist.twist.linear.x
        odom_angular_z = odom.twist.twist.angular.z
        
        # 写入一行数据
        row = [
            timestamp,
            time_from_start,
            x, y, yaw,
            linear_velocity,
            angular_velocity,
            cmd_linear_x,
            cmd_angular_z,
            linear_acceleration,
            angular_acceleration,
            odom_linear_x,
            odom_angular_z,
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
        rospy.init_node('tracer_data_collector_simple', anonymous=True)
        
        # 从ROS参数获取输出目录和坐标系
        output_dir = rospy.get_param('~output_dir', '~/tracer_data')
        odom_frame = rospy.get_param('~odom_frame', 'odom')
        base_frame = rospy.get_param('~base_frame', 'base_link')
        
        collector = SimpleTracerDataCollector(output_dir=output_dir)
        collector.run()
    except rospy.ROSInterruptException:
        pass

