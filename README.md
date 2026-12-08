# Dexbot-2 整机应用

Dexbot-2 是基于 Bindu 的移动双臂机器人应用，目标是复用 Bindu 的全部通用能力。Bindu 维护公共算法、执行契约和运行组件；本仓库维护 Dexbot-2 的本体模型、设备接口、配置和整机启动入口。Orin 通过 S600 接入关节控制器，移动场景可选配 Tracer 底盘。

目前已接入 Bindu 的双臂 VR 遥操作、逆运动学、共享执行和数据记录。导航与定位、感知、规划、VLA 和任务编排也在复用范围内，当前整机启动入口尚未装配这些能力。扩展时优先复用锁定版本的 Bindu 模块，在本仓库补齐对应的型号配置、输入输出映射和启动组合。[整机启动入口](launch/bringup.launch.py) · [Bindu 依赖锁](dependencies.repos)

- **复现双臂遥操**　用 `ros2 launch dexbot2_hardware rviz_teleop.launch.py` 在 RViz 查看原始整机模型，也可连接 PICO，在模拟后端查看双臂求解结果。[从零构建与启动](运行与验证.md#rviz-双臂遥操作复现) · [URDF 和网格](urdf/dexbot2/)
- **运行**　`ros2 launch dexbot2_hardware bringup.launch.py` 默认只读，Bindu 自动记录位置和速度。[速度日志](运行与验证.md#速度记录)
- **加算法**　独立 ROS 包通过 `execution/lease` 申请资源，通过 `execution/submit` 提交目标。[构建与扩展](运行与验证.md#构建与扩展)
- **上机**　写控制要求 Orin 和 S600 使用配套的 `RobotFeedback` 和带 `valid_until_ns` 的命令消息。S600 桥与实时控制程序使用共享内存 ABI 5。[Bindu 依赖锁](dependencies.repos) · [双机现场验收](运行与验证.md#双机现场验收)
