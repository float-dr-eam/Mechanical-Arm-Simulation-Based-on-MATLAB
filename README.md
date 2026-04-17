# 机械臂仿真项目 (Mechanical Arm Simulation)

基于MATLAB的机械臂运动学、路径规划和碰撞检测仿真项目。

## 项目结构

- **collision_detection/**: 碰撞检测模块
  - `cube_collision_detection.m`: 立方体碰撞检测
  - `cylinder_collision_detection.m`: 圆柱体碰撞检测

- **forward_kinematics/**: 正向运动学模块
  - `arm_left.m`, `arm_right.m`: 左右臂正向运动学
  - `generate_workspace_scatter.m`: 工作空间散点生成
  - `my_arm.m`, `my_artm2.m`, `my_left_arm.m`, `my_right_arm.m`: 机械臂模型
  - `right_J.m`: 右臂雅可比矩阵
  - `right_work_space.m`: 右臂工作空间

- **inverse_kinematics/**: 逆向运动学模块
  - `gradient_kine.m`: 梯度法逆运动学
  - `inverse_kine.m`: 逆运动学求解

- **path_planning/**: 路径规划模块
  - `RRT.m`: 快速随机树算法
  - `RRTconnect.m`: RRT-Connect算法
  - `RRTstar.m`: RRT*算法
  - `RRTstarpro_arm.m`, `RRTstarpro.m`: RRT*改进算法

- **trajectory_planning/**: 轨迹规划模块
  - `circle_tra.m`: 圆形轨迹规划
  - `trajectory.m`: 轨迹规划

- **utils/**: 工具函数
  - `arm_test.m`: 机械臂测试
  - `display_demo.m`: 显示演示
  - `dual_arm.m`: 双臂操作
  - `temp.m`, `test.m`: 临时测试文件

## 演示文件

- `arm_path_animation.avi`: 机械臂路径动画
- `cuboid_collision.mp4`: 立方体碰撞检测视频
- `cylinder_collision.mp4`: 圆柱体碰撞检测视频
- `full_collision.mp4`: 完整碰撞检测视频
- `robotic_arm_collision_detection.mp4`: 机械臂碰撞检测视频
- `robot_arm_collision_simulation.mp4`: 机械臂碰撞仿真视频
- `trail22.gif`: 轨迹动画

## 环境要求

- MATLAB 
- Robotics Toolbox

## 使用方法

1. 打开MATLAB
2. 将项目文件夹添加到MATLAB路径
3. 运行相应模块的脚本文件

例如：
```matlab
% 运行正向运动学演示
run('forward_kinematics/my_arm.m')

% 运行路径规划
run('path_planning/RRT.m')
```

## 功能特性

- **运动学分析**: 正向和逆向运动学求解
- **路径规划**: 多种RRT算法实现
- **碰撞检测**: 支持立方体和圆柱体碰撞检测
- **轨迹规划**: 圆形和一般轨迹规划
- **可视化**: 提供动画和视频演示

## 贡献

欢迎提交问题和改进建议！

## 许可证

[请添加许可证信息]