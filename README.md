# PandyARM 全栈工作区

本项目集成：
- FLORES 底座桥接（多传输：udp/tcp/serial/sdk_module + 设备占位参数）
- 伸缩丝杆（立柱）控制（mock/udp/sdk/canopen_stub，内置梯形速度）
- 统一 TF：`odom → base_link → leadscrew_joint(prismatic) → body_link`，并在 `body_link` 固连双臂安装基座
- 手眼（D405，眼在手）静态外参发布，锚定 `body_link`
- MoveIt 规划根切换工具，将 SRDF 虚拟关节的 `child_link` 改为 `body_link`

## 快速开始（Humble+）
```bash
colcon build --symlink-install
source install/setup.bash

# 一键整机（含假底座、URDF/RSP、丝杆、手眼）
ros2 launch pandyarm_flores_bringup robot.launch.py

# 底座联调
ros2 topic pub -r 10 /cmd_vel geometry_msgs/Twist '{linear: {x: 0.2}, angular: {z: 0.3}}'
ros2 topic echo /odom

# 升降联调（单位 m）
ros2 topic pub -1 /leadscrew/command std_msgs/Float64 '{data: 0.30}'
ros2 topic echo /leadscrew/joint_states
```

## 连真机（示例：UDP）
```bash
ros2 launch pandyarm_flores_bringup flores_bridge.launch.py   robot_ip:=192.168.1.50 cmd_port:=45060 state_port:=45061 transport:=udp_json
# 也支持：transport:=tcp_json / serial_json / sdk_module
```

## MoveIt 规划根切到 `body_link`
```bash
ros2 run pandyarm_moveit_bodylink_patch srdf_patch.py   --in /ABS/PATH/your_robot.srdf   --out /ABS/PATH/your_robot_bodylink.srdf   --child body_link --parent world --name world_joint
# 在move_group 启动里，将 robot_description_semantic 指向 new SRDF
```

## 配置位置
- `pandyarm_base_flores_bridge/config/flores_bridge.yaml`：底座传输/话题
- `pandyarm_leadscrew_bridge/config/leadscrew.yaml`：丝杆上下限、速度、接口
- `pandyarm_flores_description/urdf/flores_with_dualarm.xacro`：双臂安装位姿（相对 body_link）
- `pandyarm_handeye/config/handeye_right.yaml`：D405 外参（ee→camera）

## 迭代优化方向
1) 底座协议固化（SDK/串口/TCP 细节、心跳/故障/恢复）  
2) 丝杆 CANopen 实装（CiA-402：Target Position/Controlword/Statusword/Homing 等）  
3) 双臂 MoveIt 场景合并（规划根 body_link，避障/Octomap）  
4) 手眼标定自动化（一键写回外参）  
5) 末端 ISO 9409-1-50 与工具快换（末端驱动/力矩传感/安全互锁）  
6) 故障管理/安全层与日志  
7) Gazebo/ignition 仿真（底座/丝杆/双臂/相机）
