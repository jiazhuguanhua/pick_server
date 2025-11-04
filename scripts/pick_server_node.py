#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Pick Server Node - 无人机小球抓取服务节点
=========================================

功能说明：
1. 提供Action服务接口，接收抓取任务
2. 协调控制：夹爪控制、视觉引导、无人机飞行
3. 实现完整的抓取流程（10个步骤）
4. 提供实时进度反馈
5. 支持失败重试机制

依赖节点：
- gripper_controller: 夹爪控制
- cam_tracker: 视觉追踪与检测
- mavros: 无人机飞行控制

Action接口：
- pick_server/pick: 抓取任务

作者: ROS Developer
日期: 2025-11-01
版本: 1.0.0
"""

import rospy
import actionlib
import time
from enum import Enum
from typing import Optional

# ROS消息
from std_msgs.msg import Bool
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State, PositionTarget
from mavros_msgs.srv import CommandBool, SetMode

# Action消息
from pick_server.msg import PickAction, PickGoal, PickResult, PickFeedback
from gripper_controller.msg import GripperControlAction, GripperControlGoal
from cam_tracker.msg import Detection
from cam_tracker.srv import SingleDetection, SingleDetectionRequest

# ==================== 配置参数 ====================

# 飞行参数
POSITION_TOLERANCE = 0.1  # 位置容差（米）
MAX_VELOCITY = 0.5  # 最大速度（米/秒）
CONTROL_RATE = 20.0  # 控制频率（Hz）

# 视觉引导参数
IMAGE_CENTER_X = 320  # 图像中心X（像素，需根据实际相机调整）
IMAGE_CENTER_Y = 240  # 图像中心Y（像素）
PIXEL_TO_METER_RATIO = 0.001  # 像素到米的转换比例（需标定）
MAX_TRACKING_ERROR = 50  # 最大追踪误差（像素）

# 检测参数
DETECTION_TIMEOUT = 5.0  # 检测超时（秒）
TRACKING_WAIT_TIME = 2.0  # 等待追踪稳定时间（秒）

# 默认参数
DEFAULT_APPROACH_ALTITUDE = 1.0  # 默认接近高度
DEFAULT_GRAB_ALTITUDE = 0.3  # 默认抓取高度
DEFAULT_LIFT_ALTITUDE = 0.6  # 默认提升高度
DEFAULT_RETURN_ALTITUDE = 5.0  # 默认返回高度
DEFAULT_MAX_RETRY = 2  # 默认最大重试次数


# ==================== 枚举类 ====================

class PickStep(Enum):
    """抓取步骤"""
    STEP_1_OPEN_GRIPPER = 1  # 打开夹爪
    STEP_2_MOVE_TO_AREA = 2  # 移动到抓取区域
    STEP_3_START_TRACKER = 3  # 启动视觉追踪
    STEP_4_APPROACH_BALL = 4  # 接近小球
    STEP_5_VERTICAL_DESCEND = 5  # 垂直下降
    STEP_6_CLOSE_GRIPPER = 6  # 关闭夹爪
    STEP_7_LIFT_UP = 7  # 提升
    STEP_8_CHECK_BALL = 8  # 检查是否抓住
    STEP_9_RETURN_ALTITUDE = 9  # 返回高度
    STEP_10_COMPLETE = 10  # 完成


# ==================== 主节点类 ====================

class PickServerNode:
    """小球抓取服务节点"""
    
    def __init__(self):
        """初始化节点"""
        rospy.init_node('pick_server_node', anonymous=True)
        
        rospy.loginfo("=" * 70)
        rospy.loginfo("🤖 Pick Server 节点启动中...")
        rospy.loginfo("=" * 70)
        
        # ========== 状态变量 ==========
        self.current_step = PickStep.STEP_1_OPEN_GRIPPER
        self.retry_count = 0
        self.current_position = None
        self.target_position = None
        self.ball_position = None
        self.mavros_state = None
        self.latest_detection = None
        
        # ========== ROS参数 ==========
        # 命名空间前缀（用于多机或区分实例），例如 /iris_0
        # 可通过参数 ~ns_prefix 覆盖，传空字符串可使用全局话题
        self.ns_prefix = rospy.get_param('~ns_prefix', '/iris_0')

        self.control_rate = rospy.get_param('~control_rate', CONTROL_RATE)
        self.position_tolerance = rospy.get_param('~position_tolerance', POSITION_TOLERANCE)
        self.max_velocity = rospy.get_param('~max_velocity', MAX_VELOCITY)
        
        rospy.loginfo(f"⚙️  控制频率: {self.control_rate} Hz")
        rospy.loginfo(f"⚙️  位置容差: {self.position_tolerance} m")
        rospy.loginfo(f"⚙️  最大速度: {self.max_velocity} m/s")
        rospy.loginfo(f"🧭  命名空间前缀: '{self.ns_prefix}'")
        
        # 规范化并拼接命名空间前缀与相对话题名
        def _ns_join(prefix, topic):
            if not prefix:
                # 无前缀，返回以 / 开头的话题
                return topic if topic.startswith('/') else '/' + topic
            # 去掉多余的斜杠
            p = prefix if prefix.startswith('/') else '/' + prefix
            p = p[:-1] if p.endswith('/') else p
            t = topic[1:] if topic.startswith('/') else topic
            return f"{p}/{t}"
        self._ns_join = _ns_join
        
        # ========== 初始化Action客户端 ==========
        rospy.loginfo("🔌 连接 Action 客户端...")
        
        # 夹爪控制客户端
        self.gripper_client = actionlib.SimpleActionClient(
            '/gripper_controller/gripper_control',
            GripperControlAction
        )
        rospy.loginfo("⏳ 等待 gripper_controller...")
        self.gripper_client.wait_for_server(timeout=rospy.Duration(10.0))
        rospy.loginfo("✅ gripper_controller 已连接")
        
        # ========== 初始化服务客户端 ==========
        rospy.loginfo("🔌 连接服务客户端...")
        
        # 单次检测服务
        rospy.wait_for_service('/cam_tracker/single_detection', timeout=10.0)
        self.single_detection_client = rospy.ServiceProxy(
            '/cam_tracker/single_detection',
            SingleDetection
        )
        rospy.loginfo("✅ cam_tracker/single_detection 已连接")
        
        # MAVROS服务
        rospy.wait_for_service(self._ns_join(self.ns_prefix, 'mavros/cmd/arming'), timeout=10.0)
        self.arming_client = rospy.ServiceProxy(self._ns_join(self.ns_prefix, 'mavros/cmd/arming'), CommandBool)
        rospy.loginfo("✅ mavros/cmd/arming 已连接")
        
        rospy.wait_for_service(self._ns_join(self.ns_prefix, 'mavros/set_mode'), timeout=10.0)
        self.set_mode_client = rospy.ServiceProxy(self._ns_join(self.ns_prefix, 'mavros/set_mode'), SetMode)
        rospy.loginfo("✅ mavros/set_mode 已连接")
        
        # ========== 初始化订阅器 ==========
        rospy.loginfo("📡 初始化订阅器...")
        
        self.state_sub = rospy.Subscriber(
            self._ns_join(self.ns_prefix, 'mavros/state'),
            State,
            self._state_callback,
            queue_size=10
        )
        
        self.local_position_sub = rospy.Subscriber(
            self._ns_join(self.ns_prefix, 'mavros/local_position/pose'),
            PoseStamped,
            self._position_callback,
            queue_size=10
        )
        
        self.detection_sub = rospy.Subscriber(
            '/detection/target',
            Detection,
            self._detection_callback,
            queue_size=10
        )
        
        # ========== 初始化发布器 ==========
        rospy.loginfo("📡 初始化发布器...")
        
        self.setpoint_pub = rospy.Publisher(
            self._ns_join(self.ns_prefix, 'mavros/setpoint_position/local'),
            PoseStamped,
            queue_size=10
        )
        
        self.tracker_control_pub = rospy.Publisher(
            '/tracker_control',
            Bool,
            queue_size=10
        )
        
        # ========== 初始化Action服务器 ==========
        rospy.loginfo("🎯 初始化 Action 服务器...")
        
        self.action_server = actionlib.SimpleActionServer(
            '/pick_server/pick',
            PickAction,
            execute_cb=self._execute_pick,
            auto_start=False
        )
        self.action_server.start()
        
        rospy.loginfo("=" * 70)
        rospy.loginfo("✅ Pick Server 节点初始化完成")
        rospy.loginfo("📡 Action: /pick_server/pick")
        rospy.loginfo("⏸️  等待抓取任务...")
        rospy.loginfo("=" * 70)
    
    # ==================== 回调函数 ====================
    
    def _state_callback(self, msg: State):
        """MAVROS状态回调"""
        self.mavros_state = msg
    
    def _position_callback(self, msg: PoseStamped):
        """位置回调"""
        self.current_position = msg.pose.position
    
    def _detection_callback(self, msg: Detection):
        """视觉检测回调"""
        self.latest_detection = msg
    
    # ==================== Action执行 ====================
    
    def _execute_pick(self, goal: PickGoal):
        """
        执行抓取任务
        
        Args:
            goal: 抓取目标
        """
        rospy.loginfo("=" * 70)
        rospy.loginfo("🎯 收到抓取任务")
        rospy.loginfo("=" * 70)
        rospy.loginfo(f"悬停点: ({goal.hover_x:.2f}, {goal.hover_y:.2f}, {goal.hover_z:.2f})")
        rospy.loginfo(f"抓取区域偏移: ({goal.grab_area_offset_x:.2f}, "
                     f"{goal.grab_area_offset_y:.2f}, {goal.grab_area_offset_z:.2f})")
        
        # 初始化参数
        self.retry_count = 0
        max_retry = goal.max_retry if goal.max_retry > 0 else DEFAULT_MAX_RETRY
        approach_alt = goal.approach_altitude if goal.approach_altitude > 0 else DEFAULT_APPROACH_ALTITUDE
        grab_alt = goal.grab_altitude if goal.grab_altitude > 0 else DEFAULT_GRAB_ALTITUDE
        lift_alt = goal.lift_altitude if goal.lift_altitude > 0 else DEFAULT_LIFT_ALTITUDE
        return_alt = goal.return_altitude if goal.return_altitude > 0 else DEFAULT_RETURN_ALTITUDE
        
        result = PickResult()
        
        try:
            # ===== 步骤1: 打开夹爪 =====
            if not self._step_1_open_gripper():
                result.success = False
                result.message = "步骤1失败: 夹爪打开失败"
                result.retry_count = self.retry_count
                self.action_server.set_aborted(result)
                return
            
            # ===== 步骤2: 移动到抓取区域中心 =====
            grab_area_x = goal.hover_x + goal.grab_area_offset_x
            grab_area_y = goal.hover_y + goal.grab_area_offset_y
            grab_area_z = goal.hover_z + goal.grab_area_offset_z
            
            if not self._step_2_move_to_area(grab_area_x, grab_area_y, grab_area_z):
                result.success = False
                result.message = "步骤2失败: 无法移动到抓取区域"
                result.retry_count = self.retry_count
                self.action_server.set_aborted(result)
                return
            
            # ===== 步骤3-8: 抓取循环（支持重试） =====
            while self.retry_count <= max_retry:
                rospy.loginfo(f"🔄 抓取尝试 {self.retry_count + 1}/{max_retry + 1}")
                
                # 步骤3: 启动视觉追踪
                if not self._step_3_start_tracker():
                    result.success = False
                    result.message = "步骤3失败: 视觉追踪启动失败"
                    result.retry_count = self.retry_count
                    self.action_server.set_aborted(result)
                    return
                
                # 步骤4: 接近小球
                if not self._step_4_approach_ball(approach_alt):
                    rospy.logwarn(f"⚠️  步骤4失败: 接近小球失败（尝试 {self.retry_count + 1}/{max_retry + 1}）")
                    self.retry_count += 1
                    # 返回抓取区域中心，准备重试
                    self._move_to_position(grab_area_x, grab_area_y, grab_area_z)
                    continue
                
                # 步骤5: 垂直下降
                if not self._step_5_vertical_descend(grab_alt):
                    rospy.logwarn(f"⚠️  步骤5失败: 垂直下降失败（尝试 {self.retry_count + 1}/{max_retry + 1}）")
                    self.retry_count += 1
                    self._move_to_position(grab_area_x, grab_area_y, grab_area_z)
                    continue
                
                # 步骤6: 关闭夹爪
                if not self._step_6_close_gripper():
                    result.success = False
                    result.message = "步骤6失败: 夹爪关闭失败"
                    result.retry_count = self.retry_count
                    self.action_server.set_aborted(result)
                    return
                
                # 步骤7: 提升
                if not self._step_7_lift_up(lift_alt):
                    result.success = False
                    result.message = "步骤7失败: 提升失败"
                    result.retry_count = self.retry_count
                    self.action_server.set_aborted(result)
                    return
                
                # 步骤8: 检查是否抓住球
                ball_in_gripper = self._step_8_check_ball()
                
                if ball_in_gripper:
                    rospy.loginfo("✅ 确认球在夹爪内！")
                    break
                else:
                    rospy.logwarn(f"⚠️  步骤8失败: 球不在夹爪内（尝试 {self.retry_count + 1}/{max_retry + 1}）")
                    self.retry_count += 1
                    
                    if self.retry_count <= max_retry:
                        # 重新打开夹爪，准备重试
                        self._step_1_open_gripper()
                        self._move_to_position(grab_area_x, grab_area_y, grab_area_z)
                    else:
                        rospy.logerr(f"❌ 达到最大重试次数 ({max_retry})，放弃抓取")
                        result.success = False
                        result.message = f"抓取失败: 达到最大重试次数 ({max_retry})"
                        result.retry_count = self.retry_count
                        self.action_server.set_aborted(result)
                        return
            
            # ===== 步骤9: 上升到返回高度 =====
            if not self._step_9_return_altitude(return_alt):
                result.success = False
                result.message = "步骤9失败: 返回高度失败"
                result.retry_count = self.retry_count
                self.action_server.set_aborted(result)
                return
            
            # ===== 步骤10: 完成 =====
            self._step_10_complete()
            
            result.success = True
            result.message = f"抓取成功！重试次数: {self.retry_count}"
            result.retry_count = self.retry_count
            self.action_server.set_succeeded(result)
            
            rospy.loginfo("=" * 70)
            rospy.loginfo("🎉 抓取任务完成！")
            rospy.loginfo("=" * 70)
            
        except Exception as e:
            rospy.logerr(f"❌ 抓取任务异常: {e}")
            import traceback
            rospy.logerr(traceback.format_exc())
            
            result.success = False
            result.message = f"抓取异常: {str(e)}"
            result.retry_count = self.retry_count
            self.action_server.set_aborted(result)
    
    # ==================== 步骤实现 ====================
    
    def _step_1_open_gripper(self) -> bool:
        """步骤1: 打开夹爪"""
        self.current_step = PickStep.STEP_1_OPEN_GRIPPER
        rospy.loginfo("=" * 70)
        rospy.loginfo("📖 步骤1: 打开夹爪")
        rospy.loginfo("=" * 70)
        
        self._publish_feedback("打开夹爪")
        
        # 发送夹爪控制指令
        goal = GripperControlGoal()
        goal.target_angle = 180.0  # 完全打开
        goal.speed = 100
        
        self.gripper_client.send_goal(goal)
        success = self.gripper_client.wait_for_result(timeout=rospy.Duration(5.0))
        
        if success:
            result = self.gripper_client.get_result()
            if result.success:
                rospy.loginfo("✅ 步骤1完成: 夹爪已打开")
                return True
            else:
                rospy.logerr(f"❌ 步骤1失败: {result.message}")
                return False
        else:
            rospy.logerr("❌ 步骤1失败: 夹爪控制超时")
            return False
    
    def _step_2_move_to_area(self, x: float, y: float, z: float) -> bool:
        """步骤2: 移动到抓取区域中心"""
        self.current_step = PickStep.STEP_2_MOVE_TO_AREA
        rospy.loginfo("=" * 70)
        rospy.loginfo(f"📖 步骤2: 移动到抓取区域 ({x:.2f}, {y:.2f}, {z:.2f})")
        rospy.loginfo("=" * 70)
        
        self._publish_feedback(f"移动到抓取区域中心")
        
        return self._move_to_position(x, y, z)
    
    def _step_3_start_tracker(self) -> bool:
        """步骤3: 启动视觉追踪"""
        self.current_step = PickStep.STEP_3_START_TRACKER
        rospy.loginfo("=" * 70)
        rospy.loginfo("📖 步骤3: 启动视觉追踪")
        rospy.loginfo("=" * 70)
        
        self._publish_feedback("启动视觉追踪")
        
        # 发送启动信号
        msg = Bool()
        msg.data = True
        self.tracker_control_pub.publish(msg)
        
        rospy.loginfo("📡 发送追踪启动信号")
        
        # 等待追踪稳定
        rospy.loginfo(f"⏳ 等待追踪稳定 ({TRACKING_WAIT_TIME}s)...")
        time.sleep(TRACKING_WAIT_TIME)
        
        # 检查是否检测到目标
        start_time = time.time()
        while (time.time() - start_time) < DETECTION_TIMEOUT:
            if self.latest_detection and self.latest_detection.detection_id == 1:
                rospy.loginfo("✅ 步骤3完成: 视觉追踪已启动，目标已锁定")
                return True
            rospy.sleep(0.1)
        
        rospy.logerr("❌ 步骤3失败: 未检测到目标")
        return False
    
    def _step_4_approach_ball(self, approach_altitude: float) -> bool:
        """步骤4: 接近小球"""
        self.current_step = PickStep.STEP_4_APPROACH_BALL
        rospy.loginfo("=" * 70)
        rospy.loginfo(f"📖 步骤4: 接近小球（目标高度: {approach_altitude}m）")
        rospy.loginfo("=" * 70)
        
        self._publish_feedback(f"接近小球，下降至 {approach_altitude}m")
        
        rate = rospy.Rate(self.control_rate)
        start_altitude = self.current_position.z if self.current_position else approach_altitude + 1.0
        
        rospy.loginfo(f"📍 当前高度: {start_altitude:.2f}m，目标高度: {approach_altitude:.2f}m")
        
        # 边下降边追踪
        while not rospy.is_shutdown():
            if self.action_server.is_preempt_requested():
                rospy.logwarn("⚠️  任务被取消")
                return False
            
            if not self.current_position:
                rospy.logwarn("⚠️  无位置信息")
                rate.sleep()
                continue
            
            # 检查是否到达目标高度
            if self.current_position.z <= approach_altitude + self.position_tolerance:
                rospy.loginfo(f"✅ 步骤4完成: 已到达目标高度 {self.current_position.z:.2f}m")
                return True
            
            # 获取视觉引导
            if self.latest_detection and self.latest_detection.detection_id == 1:
                # 计算偏移（图像坐标转世界坐标）
                error_x = self.latest_detection.detection_x - IMAGE_CENTER_X
                error_y = self.latest_detection.detection_y - IMAGE_CENTER_Y
                
                offset_x = error_x * PIXEL_TO_METER_RATIO
                offset_y = error_y * PIXEL_TO_METER_RATIO
                
                # 发布目标位置（当前位置 + 偏移 + 下降）
                target_x = self.current_position.x + offset_x
                target_y = self.current_position.y + offset_y
                target_z = max(approach_altitude, self.current_position.z - 0.1)  # 逐步下降
                
                self._publish_setpoint(target_x, target_y, target_z)
                
                # 更新反馈
                feedback = PickFeedback()
                feedback.current_step = self.current_step.value
                feedback.step_description = "接近小球"
                feedback.current_altitude = self.current_position.z
                feedback.target_x = self.latest_detection.detection_x
                feedback.target_y = self.latest_detection.detection_y
                feedback.ball_detected = True
                feedback.in_gripper_zone = self.latest_detection.in_gripper_zone
                feedback.status_message = f"下降中，误差: ({error_x:.0f}, {error_y:.0f})px"
                self.action_server.publish_feedback(feedback)
                
            else:
                # 丢失目标
                rospy.logwarn("⚠️  目标丢失，保持当前位置")
                self._publish_setpoint(
                    self.current_position.x,
                    self.current_position.y,
                    self.current_position.z
                )
            
            rate.sleep()
        
        return False
    
    def _step_5_vertical_descend(self, grab_altitude: float) -> bool:
        """步骤5: 垂直下降到抓取高度"""
        self.current_step = PickStep.STEP_5_VERTICAL_DESCEND
        rospy.loginfo("=" * 70)
        rospy.loginfo(f"📖 步骤5: 垂直下降至 {grab_altitude}m")
        rospy.loginfo("=" * 70)
        
        self._publish_feedback(f"垂直下降至 {grab_altitude}m")
        
        if not self.current_position:
            rospy.logerr("❌ 步骤5失败: 无位置信息")
            return False
        
        # 垂直下降（保持XY位置不变）
        target_x = self.current_position.x
        target_y = self.current_position.y
        
        return self._move_to_position(target_x, target_y, grab_altitude)
    
    def _step_6_close_gripper(self) -> bool:
        """步骤6: 关闭夹爪"""
        self.current_step = PickStep.STEP_6_CLOSE_GRIPPER
        rospy.loginfo("=" * 70)
        rospy.loginfo("📖 步骤6: 关闭夹爪")
        rospy.loginfo("=" * 70)
        
        self._publish_feedback("关闭夹爪")
        
        # 发送夹爪控制指令
        goal = GripperControlGoal()
        goal.target_angle = 0.0  # 完全关闭
        goal.speed = 100
        
        self.gripper_client.send_goal(goal)
        success = self.gripper_client.wait_for_result(timeout=rospy.Duration(5.0))
        
        if success:
            result = self.gripper_client.get_result()
            if result.success:
                rospy.loginfo("✅ 步骤6完成: 夹爪已关闭")
                return True
            else:
                rospy.logerr(f"❌ 步骤6失败: {result.message}")
                return False
        else:
            rospy.logerr("❌ 步骤6失败: 夹爪控制超时")
            return False
    
    def _step_7_lift_up(self, lift_altitude: float) -> bool:
        """步骤7: 提升到检查高度"""
        self.current_step = PickStep.STEP_7_LIFT_UP
        rospy.loginfo("=" * 70)
        rospy.loginfo(f"📖 步骤7: 提升至 {lift_altitude}m")
        rospy.loginfo("=" * 70)
        
        self._publish_feedback(f"提升至 {lift_altitude}m")
        
        if not self.current_position:
            rospy.logerr("❌ 步骤7失败: 无位置信息")
            return False
        
        # 垂直上升
        target_x = self.current_position.x
        target_y = self.current_position.y
        
        return self._move_to_position(target_x, target_y, lift_altitude)
    
    def _step_8_check_ball(self) -> bool:
        """步骤8: 检查球是否在夹爪内"""
        self.current_step = PickStep.STEP_8_CHECK_BALL
        rospy.loginfo("=" * 70)
        rospy.loginfo("📖 步骤8: 检查球是否在夹爪内")
        rospy.loginfo("=" * 70)
        
        self._publish_feedback("检查球是否在夹爪内")
        
        # 停止追踪
        msg = Bool()
        msg.data = False
        self.tracker_control_pub.publish(msg)
        rospy.sleep(0.5)
        
        # 调用单次检测服务
        try:
            req = SingleDetectionRequest()
            response = self.single_detection_client(req)
            
            if response.detected and response.in_gripper_zone:
                rospy.loginfo(f"✅ 步骤8完成: 确认球在夹爪内！"
                             f"位置: ({response.detection_x:.1f}, {response.detection_y:.1f}), "
                             f"置信度: {response.confidence:.3f}")
                return True
            elif response.detected:
                rospy.logwarn(f"⚠️  检测到球，但不在夹爪区域 "
                             f"位置: ({response.detection_x:.1f}, {response.detection_y:.1f})")
                return False
            else:
                rospy.logwarn(f"⚠️  未检测到球: {response.message}")
                return False
                
        except Exception as e:
            rospy.logerr(f"❌ 单次检测服务调用失败: {e}")
            return False
    
    def _step_9_return_altitude(self, return_altitude: float) -> bool:
        """步骤9: 上升到返回高度"""
        self.current_step = PickStep.STEP_9_RETURN_ALTITUDE
        rospy.loginfo("=" * 70)
        rospy.loginfo(f"📖 步骤9: 上升至 {return_altitude}m")
        rospy.loginfo("=" * 70)
        
        self._publish_feedback(f"上升至 {return_altitude}m")
        
        if not self.current_position:
            rospy.logerr("❌ 步骤9失败: 无位置信息")
            return False
        
        # 垂直上升
        target_x = self.current_position.x
        target_y = self.current_position.y
        
        return self._move_to_position(target_x, target_y, return_altitude)
    
    def _step_10_complete(self):
        """步骤10: 完成"""
        self.current_step = PickStep.STEP_10_COMPLETE
        rospy.loginfo("=" * 70)
        rospy.loginfo("📖 步骤10: 任务完成")
        rospy.loginfo("=" * 70)
        
        self._publish_feedback("任务完成")
    
    # ==================== 辅助方法 ====================
    
    def _move_to_position(self, x: float, y: float, z: float, timeout: float = 30.0) -> bool:
        """
        移动到指定位置
        
        Args:
            x, y, z: 目标位置
            timeout: 超时时间
            
        Returns:
            是否成功
        """
        rospy.loginfo(f"🚁 移动到 ({x:.2f}, {y:.2f}, {z:.2f})")
        
        rate = rospy.Rate(self.control_rate)
        start_time = time.time()
        
        while not rospy.is_shutdown():
            if self.action_server.is_preempt_requested():
                rospy.logwarn("⚠️  任务被取消")
                return False
            
            # 检查超时
            if (time.time() - start_time) > timeout:
                rospy.logerr(f"❌ 移动超时 ({timeout}s)")
                return False
            
            if not self.current_position:
                rospy.logdebug("等待位置信息...")
                rate.sleep()
                continue
            
            # 计算距离
            dx = x - self.current_position.x
            dy = y - self.current_position.y
            dz = z - self.current_position.z
            distance = (dx**2 + dy**2 + dz**2) ** 0.5
            
            # 检查是否到达
            if distance < self.position_tolerance:
                rospy.loginfo(f"✅ 已到达目标位置")
                return True
            
            # 发布目标位置
            self._publish_setpoint(x, y, z)
            
            rospy.logdebug(f"距离: {distance:.3f}m")
            
            rate.sleep()
        
        return False
    
    def _publish_setpoint(self, x: float, y: float, z: float):
        """发布位置设定点"""
        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = "map"
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z
        pose.pose.orientation.w = 1.0
        
        self.setpoint_pub.publish(pose)
    
    def _publish_feedback(self, description: str):
        """发布Action反馈"""
        feedback = PickFeedback()
        feedback.current_step = self.current_step.value
        feedback.step_description = description
        
        if self.current_position:
            feedback.current_altitude = self.current_position.z
        
        if self.latest_detection:
            feedback.target_x = self.latest_detection.detection_x
            feedback.target_y = self.latest_detection.detection_y
            feedback.ball_detected = (self.latest_detection.detection_id == 1)
            feedback.in_gripper_zone = self.latest_detection.in_gripper_zone
        
        feedback.status_message = f"步骤 {self.current_step.value}/10: {description}"
        
        self.action_server.publish_feedback(feedback)
    
    # ==================== 主循环 ====================
    
    def run(self):
        """主循环"""
        rospy.loginfo("🚀 Pick Server 运行中...")
        rospy.spin()
    
    def shutdown(self):
        """关闭节点"""
        rospy.loginfo("🛑 关闭 Pick Server...")
        
        # 停止追踪
        msg = Bool()
        msg.data = False
        self.tracker_control_pub.publish(msg)
        
        rospy.loginfo("✅ Pick Server 已关闭")


# ==================== 主函数 ====================

def main():
    """主函数"""
    try:
        node = PickServerNode()
        node.run()
    except rospy.ROSInterruptException:
        rospy.loginfo("🛑 ROS中断")
    except Exception as e:
        rospy.logerr(f"❌ 节点启动失败: {e}")
        import traceback
        rospy.logerr(traceback.format_exc())


if __name__ == '__main__':
    main()
