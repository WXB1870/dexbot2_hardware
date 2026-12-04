# Dexbot-2 硬件适配

Orin 上的 ROS 2 包，将 Bindu 接到 S600 关节控制器和可选的 Tracer 底盘。

- **运行**　`ros2 launch dexbot2_hardware bringup.launch.py` 默认只读，Bindu 自动记录位置和速度。[速度日志](运行与验证.md#速度记录)
- **加算法**　独立 ROS 包通过 `execution/lease` 申请资源，通过 `execution/submit` 提交目标。[构建与扩展](运行与验证.md#构建与扩展)
- **上机**　写控制要求 Orin 和 S600 使用配套的 `RobotFeedback` 和带 `valid_until_ns` 的命令消息。S600 桥与实时控制程序使用共享内存 ABI 5。[Bindu 依赖锁](dependencies.repos) · [双机现场验收](运行与验证.md#双机现场验收)
