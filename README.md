# Dexbot-2 硬件适配

Orin `.114` 的源码依赖由 [dependencies.repos](dependencies.repos) 固定。S600 `.118` 配对控制补丁为 `a12c8ec`。每台设备只有一个命令出口，本地 PICO、OCS2 和独立 ROS 算法共用该出口的租约。

### 新增算法或裁剪设备

新增 VLA、规划或示教算法时，把节点放在自己的 ROS 包，通过 `execution/lease` 申请双臂资源，
向 `execution/submit` 提交动作，订阅 `execution/state` 获取反馈。普通 `acquire` 的
`owner` 是调用方标识，本地 PICO／OCS2 由各自的私有服务显式选择。新人可从
[同一个 ROS 客户端接入两种执行后端的离线用例](tests/unit/test_dexbot2_execution.py) 开始。

纯执行部署在构建和启动环境设置 `BINDU_EXECUTION_ONLY=1`，从包含两个仓库和配套 S600 消息的
工作区运行 `colcon build --packages-up-to dexbot2_hardware`。此时本地源默认为空，双臂执行可单独运行。
完整安装可用只读参数 `local_sources` 选择 `teleop`、`mpc` 或两者。
`tracer_enabled` 默认关闭。启用底盘时按所选驱动安装依赖，`tracer_provider` 接受
`包.模块:工厂`，工厂接收当前节点，返回实现 [Tracer 设备接口](dexbot2_hardware/tracer.py) 的适配器。

每条本地或外部命令的首次接纳均发布到 `execution/accepted`。固定底盘双臂的
`events` 中，`TARGET_APPLIED / S600_RT_STREAM_ACK` 表示 S600 的接纳序号已覆盖该命令的首个输出样本。
移动联合命令还会在核对当前命令、租约和有效期后发送对应底盘速度。底盘自身的停车确认见
`~/state.stop`。位置跟踪看 `execution/state.joints` 和反馈时间，关节速度由相邻 RT 位置样本差分，
被动小腿角由躯干关节角推导。`execution/control` 支持 `stop`、`hold`，返回 `STOP_REQUESTED`
后继续等同一命令的终态。旧版 `dexbot2_sim` 仍使用共享内存模拟器的本地选源路径。

### Dexbot-2 固定底盘模拟器

[本体配置](config/robot_wheel_gen2.json) 的运动学取自 S600 安装目录
`s600_bringup/model/s600.urdf`。独立遥控两臂各七轴，身体四轴和手指通道以会话开始的反馈为线端保持值。
小腿角按现场模型的 `-0.5 × datui_joint` 推导。模型与线端均使用弧度，这一版控制模型只包含运动学和惯性。
保留旧版 16 关节映射供原只读入口使用。新的适配器使用 [Dexbot-2 映射](config/position_mapping_dexbot2.json)。

加载 ROS 2、Bindu 和 `soem_shm_control` 工作区后，在独立 ROS 域的各个终端设置
`ROS_DOMAIN_ID=94`、`ROS_LOCALHOST_ONLY=1`。桥和模拟器共用新的测试 SHM 名称：

```bash
ros2 run soem_shm_control shm_simulator --shm /dexbot2_orin_sim --auto-arm --print-rx
ros2 run soem_shm_control ros2_shm_bridge --ros-args \
  -p shm_name:=/dexbot2_orin_sim \
  -p command_topic:=/dexbot2_sim/joint_position_command \
  -p state_topic:=/dexbot2_sim/joint_states -p status_topic:=/dexbot2_sim/shm_status
ros2 run dexbot2_hardware dexbot2_sim
```

遥操作订阅同一命名空间的 `teleop/vr/input`。用 Bindu `vr_input` 产生
`runtime_mode=simulation`、`side=both` 的输入，Pinocchio/CasADi 需与该 ROS Python ABI 匹配。
选择控制源或取消分别调用 `/dexbot2_sim/teleop`、`/dexbot2_sim/mpc`、`/dexbot2_sim/cancel`，
服务类型为 `std_srvs/srv/Trigger`。需要 MPC 时，用配套算例启动 Orin 节点：

```bash
cfg="$(ros2 pkg prefix --share dexbot2_hardware)/config"
model="$(ros2 pkg prefix --share dexbot2_hardware)/urdf/dexbot2_kinematic.urdf"
codegen="$(mktemp -d)"
ros2 run dexbot2_hardware dexbot2_sim --ros-args \
  -p mpc_command:="['/absolute/path/ocs2_bridge','$cfg/mpc_fixed_base_sim.info','$model','$codegen','$cfg/mpc_wrist_probe_sim.txt','fixed-arm','1','1']"
```

OCS2 使用论文项目的 `仿真闭环/自主全流程/ocs2_bridge.cpp` 编译入口。算例在身体零位固定五个上下文关节，给右腕
一段几何参考。目标文件每行依次为时间、末端 XYZ 和四元数 XYZW。替换算例时，求解器的具名输出应覆盖双臂，
并将身体固定在与反馈相符的构型。

`/dexbot2_sim/state` 提供软件会话、上次发送时间、桥上游样本和 RT 接纳样本。结合模拟器 `--print-rx` 与
`/dexbot2_sim/joint_states` 可对照已接纳目标和实测。模拟器将已接纳位置作为设备参考，并对模拟实测限速。
真实 RT 的 CSP 内部参考需用现场的读数单独关联。
源切换先撤销旧软件会话，等待模拟器报告 Disarmed，再从新测量启动。反馈或计算失联时停流，由设备看门狗处理。

### Dexbot-2 固定底盘实机入口

Orin 的 `dexbot2_real` 直接向 `/robot/joint_position_command` 发布，S600 保留
`ros2_shm_bridge → SOEM RT`。台架启动前由操作者关闭旧 PICO 或 SDK 的命令发布者。
给 S600 的更新版关节桥设置 `arm_observation:=true`。
该参数扩展 `/robot/shm_status`，沿用两机安装的 `RobotCommand` 消息和 S600 当前共享内存协议。
用 `upstream_stamp_ns` 及同序号的 `upstream_sample`、`accepted` 对照上游命令。
`rt_ns`、`q48`、`csp_reference` 和 `drive_csp_kp` 来自同一个 RT 样本，分别记录时间、实测角、臂位置参考和
放行位置输出的臂轴已读回的原始驱动 Kp。缺少 `drive_csp_kp` 时入口仍可读反馈，`prepare` 返回
`DEXBOT2_RT_CSP_FEEDBACK_REQUIRED`。现场 RT 也会发布 `sim_restart=1` 表示支持主动释放。

```bash
# 观察 RT 状态。默认 command_enabled=false。
ros2 run dexbot2_hardware dexbot2_real
```

在 Orin 加载 ROS 2 Humble、已有 `soem_shm_control` 消息工作区，以及按
Bindu 的 `tools/requirements/requirements-teleop.txt` 准备的 Python 3.10 环境。
若通过 `PYTHONPATH` 暴露该环境的包，将 `/usr/lib/python3.10` 放在包目录前，避免 Vuer 的旧 `argparse` 覆盖标准库。
例如在已激活 Python 环境的终端，从 Bindu 源码根目录构建本入口实际使用的包：

```bash
teleop_site="$(python3 -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
export PYTHONPATH="/usr/lib/python3.10:$teleop_site:$teleop_site/cmeel.prefix/lib/python3.10/site-packages${PYTHONPATH:+:$PYTHONPATH}"
export LD_LIBRARY_PATH="$teleop_site/cmeel.prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
colcon build --base-paths \
  src/shared/bindu_interfaces src/shared/bindu_contracts \
  src/control/bindu_execution src/hardware/bindu_hardware src/hardware/bindu_description \
  src/capabilities/bindu_teleoperation src/capabilities/bindu_kinematics \
  src/integration/bindu_runtime ../dexbot2_hardware
source install/local_setup.bash
```

S600 需要同时重建关节桥和现场所选的 CSP RT 目标。回执用现有共享内存槽和保留能力字段，
`RobotCommand` 与共享内存布局保持兼容。控制工具本地快照与 `.118` 的躯干角度范围有差别，
需在现场源码上应用增量补丁，保留现场限位。Orin 首帧预检使用现场确认的 T1 −140° 至 +1°、
T2 −60° 至 +70°、T3/T4 ±30°。上机前核实实际装载的关节桥和 RT 都采用现场范围。在控制工具仓库根目录导出：

```bash
s600_package='工控机_控制/src/ros2_shm_control'
git diff --relative="$s600_package" efc5b20^ a12c8ec -- \
  "$s600_package/CMakeLists.txt" "$s600_package/ros2_shm_bridge.cpp" \
  "$s600_package/ipc_protocol.hpp" "$s600_package/ipc_mapping.hpp" \
  "$s600_package/right_arm_pdo.hpp" "$s600_package/msg/RightArmPdo.msg" \
  "$s600_package/robot_rt_shm.cpp" "$s600_package/rt_shm_adapter.inc" > /tmp/dexbot2-s600.patch
```

在现场 `~/Documents/SOEM-demo` 检查上下文，确认能保留该机改动后应用。在控制包目录运行既有
`build_ros.sh` 和 `build_rt.sh`。若沿用现场的 `--arm-csp-sliced-test`，还需构建该参数实际选中的目标：

```bash
git -C "$HOME/Documents/SOEM-demo" apply --check --directory=src/ros2_shm_control /tmp/dexbot2-s600.patch
git -C "$HOME/Documents/SOEM-demo" apply --directory=src/ros2_shm_control /tmp/dexbot2-s600.patch
cd "$HOME/Documents/SOEM-demo/src/ros2_shm_control"
bash build_ros.sh
bash build_rt.sh
CONDA_PREFIX=/home/mobilebot/miniconda3/envs/mujoco \
  xmake build -P "$PWD" -F "$PWD/xmake.lua" robot_rt_shm_arm_csp_sliced_test
```

现场启动关节桥时为 `run_bridge.sh` 追加 `--ros-args -p arm_observation:=true`。
现场操作者完成手部复位，保持 RT 在 Disarmed，待 Orin `prepare` 就绪后在 S600 本地接管。
原配方的 `--auto-start` 同时触发复位和接管，绕过了这两个步骤的等待顺序。
允许命令的 Orin 配方须显式设置 `command_enabled:=true` 和 14 路 `arm_kp_raw`。
现场分片 CSP 的模式 2 固定使用 14 路原始 Kp 300。Orin 核对 RT 读回的值并在不一致时结束接管。
遥操作沿用 Bindu `vr_input`，配置 `runtime_mode=real`、`side=both`。
固定底盘 MPC 只需提供本机编译的 `ocs2_bridge` 可执行路径，可用 `right_wrist_displacement_m`
指定基座系右腕位移，默认位移为零。配套任务使用右手末端 frame 和双臂各七轴。
活动 RT 会话内，PICO 和 MPC 从确认过的 RT 保持参考开始。MPC 继续用实测关节构型求解。
双臂的 MPC 积分目标同时满足当前 RT 位置参考的 ±2° 和实测位置的 ±3°。运行中已发目标越出实测跟随范围时，执行会话仍会停止。

| Orin 私有服务 | 行为 |
|---|---|
| `prepare` | 检查 S600 处于干净的 Disarmed 状态后建立唯一发布端点，等待现场在 S600 本地接管。进入 Waiting 后才发送实测姿态的零力首帧，等待 14 臂轴的已验证 CSP 增益和位置输出回执，再观察位置保持。 |
| `teleop` / `mpc` | 向同一执行器申请本地源 Lease。持有者先释放或取消，等待保持确认，再申请下一源。 |
| `cancel` | 撤销控制源 Lease，冻结 RT 参考并等待保持回执。有底盘时同时下发零速。 |
| `release` | 若正在控制，先保持并观察停稳。随后撤掉发布端点，等待 S600 的 Disarmed 回执。下一轮仍由现场接管。 |

远端关节客户端调用 `execution/lease` 获取、续期或释放 Lease，通过 `execution/submit` 或
`execution/targets` 发送带 `lease_id` 和 `epoch` 的 schema 2 目标。移动联合目标使用
`whole_body_target`，`resource_groups` 包含关节组和 `base`。底盘速度与关节位置共用一个来源时刻和有效期。
`~/state.stop` 分别报告关节和底盘的保持或停车证据。另一客户端持有或仍在结束 Lease 时返回 `BUSY`。

PICO 关节目标流由 Bindu 的 `stream_target()` 整形。OCS2 的关节目标用 `tracking_target()`，
根据同一 Lease 下已下发目标的源时间估算速度趋势，沿用已接纳参考的关节位置、速度和加速度。
VLA 按输出格式接入现有入口：

| 输出 | 使用的入口 |
|---|---|
| 实时绝对关节目标 | Lease 下的 `joint_target`，使用 `stream_target()`。带底盘速度则提交 `whole_body_target`，先等本帧 RT 回执再放行底盘。 |
| 有时间偏移的关节动作块 | 通过 `execution/submit` 提交 `finite_trajectory` 或 `joint_reference_segment`。保留点的时间和可选速度、加速度，分段续接携带 `execution/state.revision`。关节动作块使用不含底盘的 Lease。 |
| 带时间戳的末端位姿 | 固定段使用 `mpc/fixed_reference`，移动段使用已配置的 `mpc_reference_topic`。关节输出使用 MPC 的跟踪路径。 |

配置 `right_hand_release_rad` 后，任务可通过 `~/open_right_hand` 提交有限右手开合指令中的 open 动作。
配置填写经现场确认的 15 路设备弧度位置，按拇、食、中、无名、小指排列，每指为末节俯仰、关节俯仰、偏航。
服务复用 `bindu_interfaces/srv/GripperControl`。在 CSP 保持且无选中源时，发送 `operation="open"`、
`side="right"`、当前 `~/state` 的 `epoch`、请求时刻 `stamp` 和最长 0.4 秒 `valid_for`。
有 Tracer 时还需完成上一轮停车确认并有新鲜静止反馈。

开手前用 `execution/lease` 的 `acquire_right_hand` 操作申请保持态租约，`owner` 填调用方名称，并在动作完成前续租。既有手部客户端的 `acquire`、`owner=right_hand`、空资源列表组合也可申请该租约。开手请求携带
`lease_id` 和 `epoch`。服务成功表示 Orin 已发送。`~/state.right_hand` 记录动作号、结果和 RT 的 `[动作号, 阶段, 结果]`。
任务以 `outcome="reached"` 确认 RT 到位并回到待机。动作执行中切换控制源会被拒绝。
此时调用 `cancel` 或 `release` 释放整条 S600 RT 会话，由 RT 完成设备侧退出。新会话由现场重新接管。

上游会话中断后撤掉发布端点，等 RT 返回 Disarmed。重新 `prepare` 和本地接管后，用新鲜实测重建并确认保持。
控制服务支持 ROS 命名空间，同一台 S600 的设备话题仍由一个执行出口独占。
启动前确认设备域中只有部署约定的一个控制实例。
软件报告的 CSP 保持、RT 释放回执和现场确认的物理停稳分别记录。
整身命令先提交上身，收到对应 RT 接纳后才下发非零底盘速度。`sent_stamp_ns`、`rt_accepted_stamp_ns`、
`base_rt_accepted_stamp_ns` 与 `stop` 分别记录发布、接纳、底盘关联接纳与停稳状态。
`rt_ack_timeout_s` 默认 0.1 秒，内部选源的 `source_ready_timeout_s` 默认 10 秒。

2026-12-01，116 在独立 ROS 域用按 .118 协议编译的关节桥及无硬件 CSP 夹具完成接管、互切、取消、释放、
重新接管和断流，并复验原共享内存模拟链路。实机协议验证日志见
`116:/tmp/dexbot2-orin-sim.MjSRAg/real-protocol.8aE8Tr/graph.log`。
同机隔离的 Humble/Python 3.10 容器完成安装构建。通过 `ros2 run` 启动的只读实例与控制实例在不同
ROS 命名空间中共存，控制实例完成接管、IK 遥控、取消保持和释放。该轮使用 x86_64 和无硬件 RT 夹具，
记录见 `116:/tmp/dexbot2-orin-sim.MjSRAg/humble-install.7MKjEb/installed-graph.log`。
早期测试用保存的 `.118` 协议头在上述容器中复现了关节桥单文件补丁、`build_ros.sh` 安装和 `run_bridge.sh` 启动。
RT 夹具将大腿角置为 −90°，完成接管、CSP 保持和释放，指令保持该角度。
工具包自带测试有 13 项通过，GUI 项因容器缺 PyQt5 未能运行。
安装后接管日志见 `116:/tmp/dexbot2-orin-sim.MjSRAg/deployment-bridge.3WvEkp/site-entry-graph.log`。
回执修订后，116 Jazzy 用 600 ms 的增益读回延迟重测了零力接管、保持、遥操作和 MPC 互切、取消、释放、
再次接管与断流。另用保存的现场协议头编译链接本地分片 CSP RT 源码，未启动该二进制。
Humble/Python 3.10 用按修订协议编译安装的桥及更新的 Bindu 模块复验接管、保持和释放。
证据位于 `116:/tmp/dexbot2-orin-sim.MjSRAg/csp-feedback.lJ5Bjn/` 的
`real-protocol.XduYwb/graph.log`、`native-build.log` 和 `humble-site.1vKe80/site-entry-graph.log`。
现场依次确认双方编译和时间窗、48 路反馈、本地接管后的保持、小幅遥控、几何闭环、互切和停止，
再比较实机的 Orin 目标、RT 参考和实测，判断插值与跟随延迟。

#### Dexbot-2 右臂 PDO 遥测

右臂采样使用项目配对的 S600 控制包。从同一版本构建本机选定的 CSP RT 与关节桥，并在
Orin 的 Humble 工作区用对应的 `soem_shm_control` 生成消息。RT 参数 `--right-arm-pdo`
开启独立共享内存快照，关节桥参数 `right_arm_pdo_topic:=/robot/right_arm_pdo`
将最新样本通过 ROS 2 发布。关闭这两个选项即可按固定底盘配方运行。

`soem_shm_control/msg/RightArmPdo` 按 `arm_r_joint_1` 至 `arm_r_joint_7` 的顺序提供七轴位置、速度、
状态字、有符号原始 `0x6077` 和逐轴有效位。整条样本共用 S600 RT 周期号、接纳样本号和单调时间戳。
关节桥名义发布频率 250 Hz，使用源周期和时间戳判断间隔。全总线 WKC 无效或 RT 停止时有效位清零。
S600 现场标定前，以原始计数记录，避免把计数解释为 N·m。

最新版本同时带该快照的左臂、TiHu 四轴和右手位置，分组沿用 `RobotCommand` 顺序。
不可用的机体观测及短暂失效的手指位置以 NaN 表示。移动估计还需把 Tracer 观测与该 RT 时钟对齐，
并核对右手通道到估计模型关节的映射。

116 用保存的现场协议头完成分片 CSP RT 的编译链接。Jazzy 固定底盘回归收到 1,520 条右臂样本，
隔离 Humble 安装后收到 534 条。证据位于 `116:/tmp/dexbot2-orin-sim.MjSRAg/right-arm-pdo.hDML98/`。

#### Dexbot-2 Tracer 联动

`tracer_enabled:=true` 时，`mpc` 选择随包安装的 `mpc_tracer.info`。Orin 把在线腕部轨迹和
Tracer 里程计放在 `tracer_odom_frame`，默认 `odom`。在线轨迹的 `joint_names` 仍为 `[right_hand]`。
配置 `mpc_reference_topic`，填写实测 `tracer_track_m` 和本轮 `tracer_wheel_cap_m_s`，
核对 `tracer_cad_yaw_rad` 对应的 CAD 到驱动系转换。适配器从 `tracer_odom_topic` 读取位姿，
用 `tracer_can_interface` 被动读取 `0x221` 运动反馈，向 `tracer_command_topic` 发布 `Twist`。
默认话题为 `/odom` 和 `/cmd_vel`，CAN 接口默认 `can0`。

`mpc_nominal_base:=true` 时，移动参考使用 `joint_names=[right_hand, base_link]`，第二项为
`tracer_base_frame`。每点第二个变换填写 `tracer_odom_frame` 下的平面底盘位姿，第二个速度填写
车体系 `linear.x` 与 `angular.z`。第一项继续表示腕部。两项共享轨迹源时间和有效期限。
使用论文项目 `仿真闭环/自主全流程/ocs2_bridge.cpp` 构建支持在线 `--base-reference` 的桥接器。
Orin 把腕部、底盘位姿和速度参考一起交给 OCS2，实际速度由求解器产生，并受同一轮速限制。

只有移动 MPC 会话持有底盘发布端点。正常换源时先发零速，随后等待 S600 位置保持回执与 Tracer
新 CAN 速度样本的停稳窗口，再开启新源。状态字段 `base_phase` 表示底盘停止确认。
丢失有效 CAN 反馈时发零速并撤掉底盘发布端点，同时停止上身指令。
上身仍使用原 `RobotCommand`。默认移动配方保持实测腰颈构型。配置 `tracer_waist_enabled:=true`
选择 `mpc_tracer_waist.info`，开放 `datui_joint` 和 `qugan_joint`。S600 关节桥 `7851797`
在原 RT 快照中增加 `body_reference`，供 Orin 从 RT 实际位置参考建立腰腿停点。
被动小腿只参与模型，耦合关系沿用 `xiaotui_joint = -0.5 * datui_joint`，
现场需核对关系、零位和两路 TiHu 的跟随方向。
换回遥操作时采用该轮已确认的腰腿保持点，颈部继续保持。固定底盘估计器配置仍用于固定底盘顺应。

移动配方也提供 `~/mpc_fixed`。它使用 `mpc_fixed_task` 对应的固定底盘双臂任务，腕部参考从
`mpc/fixed_reference` 接入，坐标系为 `dipan_link`。先结束移动源，等上身保持和 Tracer 停车确认后，再从冻结的 RT 保持参考启动固定源。腰颈保持，底盘命令端点关闭。固定段监测 Tracer 的新鲜静止反馈。出现运动或反馈中断时
结束该段并释放 S600 指令流。`mpc/reference` 继续供移动 MPC 使用。

松灵 Humble 源码在收到 Twist 时写一帧命令，并以当前 ROS 时间发布来自 SDK 的缓存里程计。
CAN 接收端超时由底盘固件处理。厂商手册给出 500 ms，现场要核对在用 SDK、固件和断流后的实际行为。
[厂商驱动](https://github.com/agilexrobotics/tracer_ros2/blob/humble/tracer_base/include/tracer_base/tracer_messenger.hpp)
· [Tracer 2.0 手册](https://static.generation-robots.com/media/user-manual-tracer-2-0-agilex-robotics.pdf)


### 只读接口

```bash
cfg="$(ros2 pkg prefix --share dexbot2_hardware)/config"
ros2 run dexbot2_hardware soem_joint_feedback --mapping "$cfg/position_mapping_wheel_gen2.json"
ros2 run bindu_navigation airy_scan_bridge --config "$cfg/navigation_wheel_gen2_airy.json" --check
```

只读关节反馈校验来源状态和新鲜度，把 48 路设备反馈映射为 16 路模型状态。Airy 配方需要填写实测外参和高度范围。胸口雷达随躯干活动时，需要与扫描时间对齐的动态外参。

### 双机现场验收

- [ ] **配对构建和装载。** 在 `.114` 上用锁定的 Bindu 源码和配对 ROS 消息完成 Humble／ARM64 构建。核对 `.118` 实际加载的关节桥与 CSP RT 均包含 `a12c8ec`，关节桥启用 `arm_observation:=true`。锁定提交可通过包含该提交的 Git 仓库或离线源码交付取得。
- [ ] **路由与时钟。** 在 `.118` 和 `.114` 的 chrony 配置分别合入 [S600](deploy/chrony-s600.conf) 与 [Orin](deploy/chrony-orin.conf) 片段，放通到 `.118` 的 UDP 123。运动前用 `chronyc sources -v`、`chronyc tracking` 确认 `.114` 选中 `.118` 并记录偏差。时钟调整在使能前完成。
- [ ] **DDS 与回执。** 两机用相同 `ROS_DOMAIN_ID`、`RMW_IMPLEMENTATION=rmw_fastrtps_cpp` 和各自的 `FASTRTPS_DEFAULT_PROFILES_FILE`，选择 [Orin XML](deploy/fastdds-orin.xml) 或 [S600 XML](deploy/fastdds-s600.xml)。核对有线地址和双向 DDS UDP 可达，启动前清除仅本机发现的限定。两份模板都包含本机与对端的单播地址，供同机 PICO 和跨机桥发现。高频 `RobotCommand`（深度 1）、`joint_states` 和右臂 PDO 使用 Best Effort，`shm_status` 回执与 Lease／提交／停止服务使用 Reliable。现场关联 `upstream_stamp_ns`、`upstream_sample`、`accepted`、`csp_reference` 与实测，单独记录实体停稳。
- [ ] **先空载核验断流。** S600 本地 **200 ms** 超时或关节桥先写 `enable=0` 会结束上游会话。默认双臂仍处于 CSP 使能，并退回以每周期 `q_meas` 更新目标的重力补偿浮动。没有阻尼锁定，带载时会随外力位移。TiHu 躯干和颈部锁住断流瞬间的实测位置，手部撤销动作后回待机。现场确认是否实际传入 `--stop-on-command-loss`（协调停机），先空载确认行为与停稳，再验证重新接管以新鲜实测建锚。
- [ ] **右臂力矩与底盘。** 逐轴核对原始 `0x6077` 的零偏、符号、比例与 PDO 有效性，标定通过后才开启顺应闭环。分别验收 Tracer 归零、CAN 失联时的 `unconfirmed` 回执与实体停车。

[Fast DDS 2.6 单播配置](https://fast-dds.docs.eprosima.com/en/2.6.x/fastdds/transport/disabling_multicast.html) · [chrony 4.2 配置](https://chrony-project.org/doc/4.2/chrony.conf.html)
