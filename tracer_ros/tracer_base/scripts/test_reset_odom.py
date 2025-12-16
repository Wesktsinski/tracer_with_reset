#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
测试里程计重置功能的脚本
"""

import rospy
from std_srvs.srv import Empty
from nav_msgs.msg import Odometry


def test_reset_odom():
    """测试重置里程计服务"""
    rospy.init_node('test_reset_odom', anonymous=True)
    
    # 等待服务可用
    rospy.loginfo("等待 /reset_odom 服务...")
    rospy.wait_for_service('/reset_odom', timeout=5.0)
    
    # 创建服务客户端
    reset_service = rospy.ServiceProxy('/reset_odom', Empty)
    
    # 订阅里程计话题以查看重置效果
    def odom_callback(msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        rospy.loginfo(f"当前里程计位置: x={x:.3f}, y={y:.3f}")
    
    rospy.Subscriber('/odom', Odometry, odom_callback)
    
    rospy.sleep(2.0)  # 等待订阅建立
    
    # 调用重置服务
    rospy.loginfo("调用重置里程计服务...")
    try:
        response = reset_service()
        rospy.loginfo("里程计重置成功！")
    except rospy.ServiceException as e:
        rospy.logerr(f"服务调用失败: {e}")
    
    rospy.sleep(2.0)  # 观察重置后的位置
    rospy.loginfo("测试完成")


if __name__ == '__main__':
    try:
        test_reset_odom()
    except rospy.ROSInterruptException:
        pass

