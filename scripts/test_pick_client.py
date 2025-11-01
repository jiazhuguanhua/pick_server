#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Pick Server 测试客户端
======================

用于测试 Pick Server 的功能
"""

import rospy
import actionlib
from pick_server.msg import PickAction, PickGoal

def feedback_callback(feedback):
    """处理反馈"""
    print(f"📊 步骤 {feedback.current_step}/10: {feedback.step_description}")
    print(f"   高度: {feedback.current_altitude:.2f}m")
    if feedback.ball_detected:
        print(f"   目标: ({feedback.target_x:.1f}, {feedback.target_y:.1f})")
        zone = "✓ 在夹取区域" if feedback.in_gripper_zone else "✗ 不在夹取区域"
        print(f"   {zone}")
    print(f"   {feedback.status_message}")
    print("-" * 50)

def main():
    """主函数"""
    rospy.init_node('pick_client_test')
    
    print("=" * 70)
    print("🤖 Pick Server 测试客户端")
    print("=" * 70)
    
    # 创建Action客户端
    print("🔌 连接 Pick Server...")
    client = actionlib.SimpleActionClient('/pick_server/pick', PickAction)
    
    if not client.wait_for_server(timeout=rospy.Duration(10.0)):
        print("❌ 无法连接到 Pick Server")
        return
    
    print("✅ 已连接到 Pick Server")
    print()
    
    # 创建目标
    goal = PickGoal()
    
    # 悬停点（根据实际情况修改）
    goal.hover_x = 0.0
    goal.hover_y = 0.0
    goal.hover_z = 5.0
    
    # 抓取区域偏移（相对于悬停点）
    goal.grab_area_offset_x = 2.0
    goal.grab_area_offset_y = 1.0
    goal.grab_area_offset_z = 0.0
    
    # 高度参数
    goal.approach_altitude = 1.0
    goal.grab_altitude = 0.3
    goal.lift_altitude = 0.6
    goal.return_altitude = 5.0
    
    # 重试参数
    goal.max_retry = 2
    
    print("📝 任务参数:")
    print(f"   悬停点: ({goal.hover_x}, {goal.hover_y}, {goal.hover_z})")
    print(f"   抓取区域偏移: ({goal.grab_area_offset_x}, {goal.grab_area_offset_y}, {goal.grab_area_offset_z})")
    print(f"   接近高度: {goal.approach_altitude}m")
    print(f"   抓取高度: {goal.grab_altitude}m")
    print(f"   提升高度: {goal.lift_altitude}m")
    print(f"   返回高度: {goal.return_altitude}m")
    print(f"   最大重试: {goal.max_retry}次")
    print()
    
    # 确认启动
    response = input("是否发送抓取任务？(y/n): ")
    if response.lower() != 'y':
        print("❌ 任务已取消")
        return
    
    print()
    print("=" * 70)
    print("🚀 发送抓取任务...")
    print("=" * 70)
    print()
    
    # 发送目标
    client.send_goal(goal, feedback_cb=feedback_callback)
    
    # 等待结果
    print("⏳ 等待任务完成...")
    client.wait_for_result()
    
    # 获取结果
    result = client.get_result()
    
    print()
    print("=" * 70)
    if result.success:
        print("✅ 抓取成功！")
        print(f"   {result.message}")
        print(f"   重试次数: {result.retry_count}")
    else:
        print("❌ 抓取失败")
        print(f"   {result.message}")
        print(f"   重试次数: {result.retry_count}")
    print("=" * 70)

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        print("🛑 ROS中断")
    except KeyboardInterrupt:
        print("🛑 用户中断")
    except Exception as e:
        print(f"❌ 错误: {e}")
        import traceback
        traceback.print_exc()
