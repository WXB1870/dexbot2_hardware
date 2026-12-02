# Dexbot-2 硬件适配

本包将 Bindu 的执行接口接到 Dexbot-2 的 S600 关节控制器和可选的 Tracer 底盘。Orin 端与 S600 版本 `a12c8ec` 配对。[Bindu 依赖版本](dependencies.repos)

## 开发入口

- **运行**　`dexbot2_real` 默认只读，`dexbot2_sim` 用于固定底盘仿真。[运行与现场验收](运行与验证.md)
- **加算法**　新建独立 ROS 包，经 `execution/lease` 申请资源、`execution/submit` 提交目标，从 `execution/state` 读取反馈。
- **裁剪组件**　`BINDU_EXECUTION_ONLY=1` 只装执行所需依赖。完整安装可按需选择 PICO、MPC 和 Tracer 底盘。[构建与扩展](运行与验证.md#构建与扩展)

## 速度日志

`dexbot2_real` 默认以 50 Hz 发布关节速度，移动会话还可提供底盘实测速度。写文件需另启 Bindu `recorder`。日常跟随分析用 `normal` 保存每条反馈，默认 `compact` 在状态稳定时最多保存 10 Hz。[记录方法与高频诊断](运行与验证.md#速度记录)
