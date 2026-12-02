# Dexbot-2 硬件适配

本包将 Bindu 的执行接口接到 Dexbot-2 的 S600 关节控制器和可选的 Tracer 底盘。Orin 端与 S600 版本 `a12c8ec` 配对。[Bindu 依赖版本](dependencies.repos)

## 开发入口

- **运行**　`ros2 launch dexbot2_hardware bringup.launch.py` 默认只读并自动记录。`dexbot2_sim` 用于固定底盘仿真。[运行与现场验收](运行与验证.md)
- **加算法**　新建独立 ROS 包，经 `execution/lease` 申请资源、`execution/submit` 提交目标，从 `execution/state` 读取反馈。
- **裁剪组件**　`BINDU_EXECUTION_ONLY=1` 只装执行所需依赖。完整安装可按需选择 PICO、MPC 和 Tracer 底盘。[构建与扩展](运行与验证.md#构建与扩展)

## 速度日志

Bindu 默认把每条收到的 `execution/state` 写入 `~/dexbot2-runs/<run_id>/episode.jsonl.gz`。状态标称 50 Hz，包含有效关节位置、差分速度及已配置的底盘反馈。长时看趋势可选 `recording_mode:=compact`。[记录方法与高频诊断](运行与验证.md#速度记录)
