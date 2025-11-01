# Pick Server - 无人机小球抓取服务

## 📋 概述

Pick Server 是一个完整的无人机小球抓取服务节点，协调控制夹爪、视觉追踪和无人机飞行，实现自动化的小球抓取任务。

### 系统架构

```
Pick Server (调度中心)
├── Gripper Controller (夹爪控制)
├── Cam Tracker (视觉追踪与检测)
└── MAVROS (无人机飞行控制)
```

---

## 🎯 功能特性

### 1. 完整抓取流程（10步骤）

1. **打开夹爪** - 准备抓取
2. **移动到抓取区域** - 到达预设的抓取区域中心
3. **启动视觉追踪** - 启动cam_tracker，锁定目标
4. **接近小球** - 边下降边跟随目标，至1.0m高度
5. **垂直下降** - 垂直下降至0.3m抓取高度
6. **关闭夹爪** - 执行抓取动作
7. **提升** - 上升至0.6m检查高度
8. **检查抓取** - 通过视觉检测确认球在夹爪内
9. **返回高度** - 上升至5.0m安全高度
10. **完成** - 任务完成

### 2. 智能重试机制

- 步骤4-8支持重试（默认最多重试2次）
- 失败后自动返回抓取区域中心重新尝试
- 达到最大重试次数后返回失败结果

### 3. 实时进度反馈

- 当前步骤编号（1-10）
- 步骤描述
- 当前高度
- 目标位置（像素坐标）
- 球检测状态
- 是否在夹取区域
- 状态消息

---

## 📦 依赖

### ROS包依赖

```xml
<depend>actionlib</depend>
<depend>actionlib_msgs</depend>
<depend>rospy</depend>
<depend>std_msgs</depend>
<depend>geometry_msgs</depend>
<depend>mavros_msgs</depend>
<depend>gripper_controller</depend>
<depend>cam_tracker</depend>
```

### 硬件依赖

- PX4飞控 + MAVROS
- 舵机夹爪 + USB串口
- USB摄像头
- 机载计算机（支持YOLO11推理）

---

## 🚀 安装与编译

### 步骤1: 克隆代码

```bash
cd ~/catkin_ws/src
# pick_server, gripper_controller, cam_tracker 应已存在
```

### 步骤2: 编译

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

### 步骤3: 设置权限

```bash
chmod +x ~/catkin_ws/src/pick_server/scripts/pick_server_node.py
chmod +x ~/catkin_ws/src/cam_tracker/scripts/ball_tracker_node.py
chmod +x ~/catkin_ws/src/gripper_controller/scripts/gripper_controller_node.py
```

---

## ⚙️ 配置参数

### Pick Server 参数

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `~control_rate` | float | 20.0 | 控制频率（Hz） |
| `~position_tolerance` | float | 0.1 | 位置容差（m） |
| `~max_velocity` | float | 0.5 | 最大速度（m/s） |

### Goal 参数（Action请求）

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `hover_x/y/z` | float | - | 悬停点坐标（必填） |
| `grab_area_offset_x/y/z` | float | - | 抓取区域相对悬停点偏移 |
| `approach_altitude` | float | 1.0 | 接近高度（m） |
| `grab_altitude` | float | 0.3 | 抓取高度（m） |
| `lift_altitude` | float | 0.6 | 提升高度（m） |
| `return_altitude` | float | 5.0 | 返回高度（m） |
| `max_retry` | uint8 | 2 | 最大重试次数 |

---

## 📡 话题与服务

### 订阅话题

| 话题 | 类型 | 说明 |
|------|------|------|
| `/mavros/state` | `mavros_msgs/State` | 无人机状态 |
| `/mavros/local_position/pose` | `geometry_msgs/PoseStamped` | 本地位置 |
| `/detection/target` | `cam_tracker/Detection` | 视觉检测目标 |

### 发布话题

| 话题 | 类型 | 说明 |
|------|------|------|
| `/mavros/setpoint_position/local` | `geometry_msgs/PoseStamped` | 位置设定点 |
| `/tracker_control` | `std_msgs/Bool` | 视觉追踪控制 |

### Action服务器

| Action | 类型 | 说明 |
|--------|------|------|
| `/pick_server/pick` | `pick_server/PickAction` | 抓取任务 |

### Action客户端

| Action | 类型 | 说明 |
|--------|------|------|
| `/gripper_controller/gripper_control` | `gripper_controller/GripperControlAction` | 夹爪控制 |

### 服务客户端

| 服务 | 类型 | 说明 |
|------|------|------|
| `/cam_tracker/single_detection` | `cam_tracker/SingleDetection` | 单次检测 |
| `/mavros/cmd/arming` | `mavros_msgs/CommandBool` | 解锁 |
| `/mavros/set_mode` | `mavros_msgs/SetMode` | 设置模式 |

---

## 🎮 使用方法

### 方法1: 命令行启动

```bash
# 终端1: 启动 MAVROS
roslaunch mavros px4.launch fcu_url:=/dev/ttyACM0:921600

# 终端2: 启动相机
roslaunch usb_cam usb_cam-test.launch

# 终端3: 启动夹爪控制器
rosrun gripper_controller gripper_controller_node.py

# 终端4: 启动视觉追踪器
rosrun cam_tracker ball_tracker_node.py

# 终端5: 启动 Pick Server
rosrun pick_server pick_server_node.py

# 终端6: 发送抓取任务
rostopic pub /pick_server/pick/goal pick_server/PickActionGoal "
goal:
  hover_x: 0.0
  hover_y: 0.0
  hover_z: 5.0
  grab_area_offset_x: 2.0
  grab_area_offset_y: 1.0
  grab_area_offset_z: 0.0
  approach_altitude: 1.0
  grab_altitude: 0.3
  lift_altitude: 0.6
  return_altitude: 5.0
  max_retry: 2
"
```

### 方法2: Python脚本调用

```python
#!/usr/bin/env python3
import rospy
import actionlib
from pick_server.msg import PickAction, PickGoal

rospy.init_node('pick_client_test')

# 创建Action客户端
client = actionlib.SimpleActionClient('/pick_server/pick', PickAction)
client.wait_for_server()

# 创建目标
goal = PickGoal()
goal.hover_x = 0.0
goal.hover_y = 0.0
goal.hover_z = 5.0
goal.grab_area_offset_x = 2.0
goal.grab_area_offset_y = 1.0
goal.grab_area_offset_z = 0.0
goal.approach_altitude = 1.0
goal.grab_altitude = 0.3
goal.lift_altitude = 0.6
goal.return_altitude = 5.0
goal.max_retry = 2

# 发送目标
print("发送抓取任务...")
client.send_goal(goal, feedback_cb=lambda fb: print(f"进度: {fb.step_description}"))

# 等待结果
client.wait_for_result()

# 获取结果
result = client.get_result()
if result.success:
    print(f"✅ 抓取成功！重试次数: {result.retry_count}")
else:
    print(f"❌ 抓取失败: {result.message}")
```

---

## 📊 状态监控

### 监听Action反馈

```bash
rostopic echo /pick_server/pick/feedback
```

**输出示例**：
```yaml
feedback:
  current_step: 4
  step_description: "接近小球"
  current_altitude: 2.5
  target_x: 325.3
  target_y: 245.8
  ball_detected: true
  in_gripper_zone: false
  status_message: "步骤 4/10: 接近小球"
```

### 监听Action结果

```bash
rostopic echo /pick_server/pick/result
```

**成功示例**：
```yaml
result:
  success: true
  message: "抓取成功！重试次数: 0"
  retry_count: 0
```

**失败示例**：
```yaml
result:
  success: false
  message: "抓取失败: 达到最大重试次数 (2)"
  retry_count: 2
```

---

## 🔧 参数调优

### 1. 视觉引导参数

在 `pick_server_node.py` 中调整：

```python
# 图像中心（需根据实际相机分辨率调整）
IMAGE_CENTER_X = 320  # 640x480相机的中心X
IMAGE_CENTER_Y = 240  # 640x480相机的中心Y

# 像素到米的转换比例（需实际标定）
PIXEL_TO_METER_RATIO = 0.001  # 1像素 = 0.001米
```

**标定方法**：
1. 在已知高度（如1m）拍摄已知尺寸的物体
2. 测量物体在图像中的像素尺寸
3. 计算：`PIXEL_TO_METER_RATIO = 实际尺寸(m) / 像素尺寸(px)`

### 2. 高度参数

根据实际场景调整各阶段高度：

```python
# 在Goal中设置
goal.approach_altitude = 1.5  # 增加接近高度，更安全
goal.grab_altitude = 0.25     # 降低抓取高度，更准确
goal.lift_altitude = 0.8      # 增加提升高度
goal.return_altitude = 6.0    # 增加返回高度
```

### 3. 容差参数

```python
# 在节点参数中设置
~position_tolerance: 0.05  # 降低容差，更精确（但可能需要更长时间）
~max_velocity: 0.3         # 降低速度，更稳定
```

---

## 🐛 故障排除

### 问题1: 夹爪控制失败

**现象**：
```
❌ 步骤1失败: 夹爪控制超时
```

**解决方法**：
```bash
# 检查夹爪控制器状态
rostopic echo /gripper_controller/status

# 检查串口连接
ls -l /dev/ttyUSB*

# 重启夹爪控制器
rosnode kill /gripper_controller_node
rosrun gripper_controller gripper_controller_node.py
```

### 问题2: 视觉追踪无目标

**现象**：
```
❌ 步骤3失败: 未检测到目标
```

**解决方法**：
```bash
# 检查相机图像
rqt_image_view

# 检查追踪器状态
rostopic echo /tracker_status

# 手动测试检测
rosservice call /cam_tracker/single_detection "{}"

# 调整置信度阈值
rosparam set /ball_tracker_node/confidence_threshold 0.3
```

### 问题3: 位置控制无响应

**现象**：
```
❌ 移动超时 (30s)
```

**解决方法**：
```bash
# 检查MAVROS连接
rostopic echo /mavros/state

# 检查位置反馈
rostopic echo /mavros/local_position/pose

# 检查飞控模式
rosservice call /mavros/set_mode "custom_mode: 'OFFBOARD'"

# 检查是否解锁
rosservice call /mavros/cmd/arming "value: true"
```

### 问题4: 重试次数耗尽

**现象**：
```
❌ 抓取失败: 达到最大重试次数 (2)
```

**解决方法**：
1. 增加重试次数：`goal.max_retry = 5`
2. 调整抓取高度：`goal.grab_altitude = 0.25`
3. 检查夹爪开合角度
4. 检查视觉检测准确性

---

## 📈 性能优化

### 1. 提高检测成功率

- 使用更好的YOLO模型（YOLO11m/l代替YOLO11n）
- 增加训练数据，提高模型精度
- 调整光照条件，避免强光/阴影

### 2. 提高抓取成功率

- 优化夹爪设计（增加摩擦力）
- 调整抓取高度和速度
- 使用深度相机获取更准确的3D位置

### 3. 提高飞行稳定性

- 调整PX4飞控参数（PID增益）
- 降低飞行速度
- 增加GPS/视觉定位精度

---

## 📚 进阶功能

### 1. 多目标抓取

```python
# 循环抓取多个目标
for i in range(num_targets):
    goal.grab_area_offset_x = target_offsets[i][0]
    goal.grab_area_offset_y = target_offsets[i][1]
    client.send_goal(goal)
    client.wait_for_result()
```

### 2. 动态目标追踪

修改步骤4，添加目标运动预测：

```python
# 计算目标速度
velocity_x = (current_x - last_x) / dt
velocity_y = (current_y - last_y) / dt

# 预测目标位置
predicted_x = current_x + velocity_x * prediction_time
predicted_y = current_y + velocity_y * prediction_time
```

### 3. 自适应抓取

根据目标大小调整夹爪角度：

```python
# 在检测结果中获取目标尺寸
target_width = detection.width
target_height = detection.height

# 计算合适的夹爪角度
gripper_angle = calculate_gripper_angle(target_width)
```

---

## 🔒 安全注意事项

1. **测试环境**：
   - 首次测试请在空旷、安全的区域进行
   - 准备紧急停止按钮

2. **飞行高度**：
   - 确保所有高度参数 > 0.2m
   - 避免触地或碰撞

3. **失控保护**：
   - 设置合理的超时时间
   - 监控电池电量
   - 启用RC遥控器接管

4. **人员安全**：
   - 测试时保持安全距离
   - 佩戴护目镜
   - 避免突然靠近飞行器

---

## 📝 开发计划

- [ ] 支持多目标批量抓取
- [ ] 添加障碍物避让
- [ ] 集成深度相机
- [ ] 添加任务日志记录
- [ ] Web界面监控
- [ ] 自动充电返航

---

## 📄 License

MIT License

---

## 👥 贡献

欢迎提交 Issue 和 Pull Request！

---

**更新时间**: 2025-11-01  
**版本**: 1.0.0
