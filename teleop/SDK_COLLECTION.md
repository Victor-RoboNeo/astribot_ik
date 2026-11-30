# Astribot SDK 遥操作与数采

[Pico 接入指南](../README_TELEOP.md)说明如何安装 PC Service 和 APK、启用输入，以及按键操作。这里说明共用的 SDK 采集入口、无头显的轨迹测试和数据格式。

```text
双手相对轨迹 / Pico → 世界系双手末端目标
SDK 实测反馈 + 仿真物理快照 → MINK 或 PolicyIK → SDK 分组位置目标（速度用于本地检查和录制）
  → Astribot.set_joints_position(..., control_way="direct", use_wbc=False)
  → 官方仿真 / 驱动 → 下一周期 SDK 反馈
  ↘ HDF5 + XRoboToolkit DataLogger PKL
```

入口为 `scripts/run_sdk_collect.sh simulation|real`，实际循环在 `teleop/sdk_collect.py`。SDK 继续负责通信与关节伺服。全身命令分组依次为 `astribot_arm_left`、`astribot_arm_right`、`astribot_torso`、`astribot_chassis`（7 + 7 + 4 + 3 维）。官方 T1 仿真在 `/<part>/joint_space_command` 接收 `RobotJointController`，在 `/<part>/joint_space_states` 发布 `RobotJointState`；例如左臂命令是 `/astribot_arm_left/joint_space_command`。对应定义见 [`src/simu_utils/robot_ros_interface.py`](../src/simu_utils/robot_ros_interface.py)。采集器通过 SDK 调用下发，ROS 订阅用来核对反馈来源和时间戳。

另有不连接 SDK、直接做模型轨迹回放与渲染的 [MINK 离线数采](controllers/MINK/COLLECTION.md)。

## 环境

在仿真仓库根目录按 [T1 全身遥操作依赖](../README_zh.md#t1-全身遥操作依赖)安装 Python 3.10 和 ROS 2 Humble 的共用环境 `.venv`。启动脚本自动选用 `.venv/bin/python`，也可用 `source .venv/bin/activate` 后直接运行 Python。`bash scripts/install_sdk_collect.sh` 默认从 `../astribot_sdk-v3.1.3-cp310-linux_x86_64/` 安装 SDK 3.1.3、Link 2.21.1、Deps 1.4.0，并安装 `msgpack==1.1.2`、`eclipse-zenoh==1.10.1` 和 `xrobotoolkit-sdk==1.1.0`。把 wheel 放在其它目录时，将路径作为安装脚本的第一个参数。

SDK wheel 声明 NumPy 1.22.4，而当前共用环境使用 1.26.4。脚本为 SDK wheel 使用 `--no-deps`，保留已测试的仿真关节和 FK 依赖组合。SDK 3.1.3 默认在创建客户端时申请控制权。采集后端推迟这次申请；预览不申请控制权，只有 `--execute` 在反馈与标定检查通过后才申请所需部位的控制权。

使用 **PolicyIK** 时安装推理依赖并验证两份权重：

```bash
bash scripts/install_policyik_teleop.sh
bash scripts/install_policyik_teleop.sh --check  # 已安装时只核对环境和权重
```

Pico 遥操作还需要 PC Service 在采集主机运行，头显连接后开启 Controller 和 Send。无需启动仿真即可检查输入：

```bash
bash scripts/check_xr_input.sh --wait 30 --duration 10
```

## 官方仿真

两个终端在同一台主机、同一仓库根目录运行。启动器默认用本机 loopback DDS（`ROS_LOCALHOST_ONLY=1`），仿真 ROS 域为 `87`，状态目录为 `.tmp`。下例使用独立状态目录和域 `115`；如果该域已使用，在两端一起更换。

**终端 1：** 启动官方 T1 MuJoCo 仿真。

```bash
export ASTRIBOT_COLLECT_SIM_DOMAIN=115
bash scripts/run_sdk_simulation.sh --headless --state-dir .tmp/sdk-doc-demo/state
```

移除 `--headless` 可在图形桌面打开仿真窗口。启动器从 SDK 的 T1 `poses.home` 初始化关节和 PD 目标，底盘位置增益设为 3，位置差分前馈设为 0；这些覆盖只作用于本次启动。`--print-profile` 可查看所用姿态及来源。运行 PolicyIK 时保留此默认配置；已经离开 SDK Home 的仿真需要先重启再接入 PolicyIK。

**终端 2：** 下例播放同一对相对轨迹，录制 SDK 状态和命令。退出采集后可改 `IK_BACKEND` 重跑，必要时先重启仿真。

```bash
export ASTRIBOT_COLLECT_SIM_DOMAIN=115
IK_BACKEND=mink  # 或 policyik
bash scripts/run_sdk_collect.sh simulation \
  --ik-backend "$IK_BACKEND" --source relative --with-base --with-torso \
  --left teleop/trajectories/relative/sdk_demo_left.npy \
  --right teleop/trajectories/relative/sdk_demo_right.npy \
  --sim-state-dir .tmp/sdk-doc-demo/state --hz 30 --execute
```

仿真的 `--state-dir` 和采集的 `--sim-state-dir` 必须指向同一目录。第二个仿真实例需同时使用不同的状态目录和空闲的 ROS 域。有图形桌面时可给采集加 `--viewer` 看实际反馈；省略 `--execute` 则只求解和记录，不发送命令。

示例轨迹为 6 秒前移 10 cm、半径 5 mm 的小螺线，默认再记录 1 秒收敛（`--settle-time`）。支持 Nx3 / Nx7 `.npy` 或带时间的 JSON，坐标约定见 [相对轨迹格式](controllers/MINK/COLLECTION.md#相对轨迹的准确含义)。SDK 入口要求首帧是零位移、零转角，以当前实测末端为锚点。Pico 启动命令和按键表见 [开始遥操作](../README_TELEOP.md#6-开始遥操作并自动采集)：单侧松开时，双臂 MINK 保持该侧上次关节指令，全身模式锁存实测末端位姿；B 停止跟随并清零点。全身 MINK 制动后让双臂和腰部回 Home，双臂 MINK 仅让双臂回 Home，PolicyIK 制动保持。恢复均需重新按 A。

| 控制器 | 频率与开关 | 默认配置 |
|---|---|---|
| `mink` | 默认 50 Hz；仿真加 `--with-base --with-torso` 启用全身策略 | [`coordinated.json`](controllers/MINK/config/coordinated.json) |
| `policyik` | 固定 30 Hz，自动启用腰和底盘，省略 `--motion-profile` | [`teleop.json`](controllers/PolicyIK/config/teleop.json) |

两者用 `--controller-config` 选择自定义 JSON。全身 MINK 也可用 `--motion-config`，两项不能同时给；PolicyIK 的 `checkpoint_dir` 相对于 JSON 所在目录，可用 `ASTRIBOT_POLICYIK_CHECKPOINT_DIR` 覆盖。

## 实机

双臂入口固定使用 Pico 和 MINK `direct`。仿真入口为 `bash scripts/run_mink_arms.sh simulation`，与配套仿真使用相同的 ROS 域和状态目录。PolicyIK 和 MINK 的 `coordinated` 全身分配仍使用原仿真入口。

真机接入前准备官方驱动及可读的 ROS 2 `/<part>/joint_space_states`，完成模型和工具标定。虽然只发双臂命令，仍需整机的七组状态来更新模型和校验反馈。
本入口除了 SDK 连接，还要求能订阅官方状态 topic，以验证反馈来源与新鲜度。
只建立 SDK 的远程连接、看不到 ROS topic 的部署暂不支持。

获得现场同意后，先运行无命令预览：

```bash
bash scripts/run_mink_arms.sh real
```

双臂入口在两种环境都使用 `guarded`，默认为 `--scale 0.2`，可以加 `--viewer` 查看反馈。预览不申请控制权，也不发送命令。现场完成模型、急停、控制权与运动范围核验并批准试动后，给同一命令加 `--execute`；控制权和下发对象均为 `astribot_arm_left` 和 `astribot_arm_right`。B 停止跟随、仅让双臂回 SDK Home。回位用实测反馈确认停稳和到位，按住或重复按 B 不会重启正在执行的回位。回位结束后停止发送关节指令，保持遥操作锁定；若未到位则报告 `HOME_INCOMPLETE`。按 A 以当前实测位姿重新标定并解锁，握对应 Grip 才开始跟随。Y 开始或保存录制，X 丢弃当前录制。
可传 `--ip` 给官方 SDK；ROS 状态网络仍需独立正确配置。
实机默认 domain 25，可用 `ASTRIBOT_COLLECT_REAL_DOMAIN` 修改。
**本次开发没有向实机发送动作；实机接口不等于已经通过实机验收。**

默认 `--sdk-chassis-transform 0 0 0.0562 0 0 0 1` 来自本机 SDK 3.1.3
T1 v3 profile 的 `astribot_torso.yaml: weld_to_base_pose`。
采集器用它把 MuJoCo chassis 坐标表达转换到 SDK chassis，再检查两套 FK 是否一致，
不会向双手轨迹添加 5.62 cm 的运动。实机硬件修订版或工具不同，需要提供实际标定值。
实机启动时，任一手位置差 > 2 cm 或姿态差 > 0.1 rad 会在申请控制权之前失败。
不提供跳过这项检查的开关。

## 求解、底盘与停止行为

- 两种仿真控制器读取官方物理快照，并在下发前复核候选命令。MINK 按模型轮组占地轮廓将重心、capture point、预测支撑力与制动余量纳入 QP；实测轮地间隙和接触轮数仅作诊断，不再触发 0.2 mm 硬停止，详见 [MINK 模型支撑检查](controllers/MINK/BALANCE.md)。PolicyIK 仍保留自身的实测轮地支撑检查，策略候选另经限速和非线性复核，必要时缩小或拒绝；详见 [PolicyIK 平衡与能力边界](controllers/PolicyIK/DESIGN.md#平衡与能力边界)。
- 通用入口的仿真默认 `--limit-policy urdf`，来自已安装 SDK 的整机 URDF，不叠加 `--max-*-velocity`、`--max-target-distance` 或底盘 lag 检查。命令位置按 URDF 范围截断，实测反馈原样记录。控制器仍各自检查底盘和平衡约束。实机默认 `guarded`，保留速度、单步变化及目标距离检查；当前没有碰撞避障。
- 平面里程计的 SDK `[x,y,yaw]` 是车体系速度的累计量。仿真控制器以物理快照中的世界位姿做反馈，并根据实测 SDK 累计量和已验证的底盘位置增益生成短步目标。SDK 里程计另行记录。
- 反馈必须新鲜，仿真消息的 `frame_id` 为 `simulation`，实机不得使用该标记。状态默认超时 0.3 秒，运行中 XR 默认超时 0.25 秒；启动 XR 默认等待 15 秒，可加 `--xr-startup-timeout` 延长。XR 读取的是整包时间戳，两个实体手柄必须分别确认可用。
- 仿真退出时尝试限时制动，实机退出时有效指令流尝试保持最后一个目标。已经停发指令的双臂模式退出时不会重发目标。停止过程中如果反馈失效或命令复核失败，释放控制权并记录错误。Y / X 管理录制，Ctrl+C 或反馈窗口 Q 结束会话。

## 数据

相对轨迹直接生成 `datasets/xrobotoolkit/sdk_simulation/episode_*`，实机使用 `sdk_real/`。
XR 生成 `session_*` 会话，按 Y 后才开始记录状态和动作。
再次按 Y 后，完成保存的片段在 `session_*/episodes/episode_*`。X 废弃片段进入 `discarded/`，
退出时尚未按 Y 保存的片段进入 `interrupted/`；这些不属于已保存数据集。
会话保留模型、代码、按钮事件和片段索引；每段共享模型硬链接，并单独记录定零编号。
Y/X 落盘由独立线程处理，队列满或写盘失败会停止采集，不能静默丢帧或假报保存成功。
目录不可覆盖。失败和中断保留数据，分别标为 `failed` / `aborted`。

XR 片段的 `time/elapsed_s` 从本次 Y 开始计时，`time/session_elapsed_s` 和
`time/session_frame` 保留会话坐标。`input/events` 位掩码 A=1、B=2、X=4、Y=8。

| 数据 | 含义 |
|---|---|
| `state/sdk_position, sdk_velocity, sdk_torque` | 官方 SDK current，固定部位顺序和 DOF 在 HDF5 属性中 |
| `state/eef_pose, model_qpos, base_odometry` | 从实际反馈做 FK 与里程计的结果 |
| `action/sdk_position, sdk_velocity` | 所选控制器生成的 SDK 关节命令 |
| `action/arm_reference, joint_reference` | MINK 求解起点：14 个臂关节；全身 `joint_reference` 追加 3 个腰俯仰关节。上一条接受指令优先，首帧用实测 |
| `action/submitted` | 该帧已调用下发 API；不代表硬件确认到达。双臂回位结束后和重新标定等待 Grip 时为 `false` |
| `target/eef_pose` | 本次双手目标 |
| `input/*` | 原始位姿、时间戳、grip/trigger、`buttons_abxy`、`events`、`calibration_id`、`calibrated`、逐手 `hand_enabled`、整体使能状态 |
| `time/*` | SDK 读取前后本机时钟、匹配到的各部位 ROS 源时钟、接收时间、下发时间 |
| `tracking/position_error_m` | 测得 EEF 与目标的误差 |
| `ik/*` | 预测误差、求解耗时及控制器诊断；MINK 全身分配用 `ik/coordinated`，PolicyIK 用 `ik/policyik_*` |

`state[t]` 在 `action[t]` 之前读取，下一次反馈是 `state[t+1]`；不能把同帧 state 当成
action 的执行结果。SDK 各 getter 顺序调用，不能宣称多个部位/速度/力矩是硬件原子快照。
源时间戳属于位置消息；位置匹配经过短暂等待处理 SDK 和观察订阅的 DDS 到达次序差。
末尾退出保持动作属于清理阶段，不是训练样本；最后一帧不保证有对应 next_state。

记录 HDF5、官方 XRoboToolkit PKL 分块、配置/版本/源码副本、完整解析后的 MJB 模型快照。
仿真采集保存匹配的启动配置。`metadata.json` 标明 `ik_backend` 和配置来源；MINK 的全身配置保存在 `provenance/motion_config.json`，PolicyIK 的配置和权重清单保存在 `provenance/PolicyIK/`。模型快照可通过硬链接共享。

```bash
PYTHONNOUSERSITE=1 .venv/bin/python \
  -m teleop.inspect_sdk_episode datasets/xrobotoolkit/sdk_simulation/session_实际目录名/episodes/episode_实际目录名
```

该检查器核对帧数、时间次序、维度、提交标志、PKL 文件校验和及模型校验和。
它不会反序列化外部 PKL。

当前 SDK 入口采集状态和动作，**不包含相机数据**。官方仿真当前不发布相机；实机相机也尚未
接入本入口。原有离线采集器的三路 MuJoCo 渲染图像仍可使用，但不能将其标成实机/SDK 传感器图像。

## 对照的官方接口

SDK 参考为 `../astribot_sdk/examples/105-set_joint_position_direct.py`、
`../astribot_sdk/examples/202-chassis_joy_control_local.py`、
`../astribot_sdk/examples/203-chassis_joy_control_global.py` 和安装的 3.1.3 公开接口。
XR 输入来自固定版本 `../XRoboToolkit-Teleop-Sample-Python/xrobotoolkit_teleop/common/xr_client.py`。
不复用该示例的 Placo 求解器。

## 本机验证结果

- 2026-11-23 的官方 T1 MuJoCo 联调中，同一相对双腕轨迹分别用 MINK 和 PolicyIK 执行，成功录制 102 帧和 106 帧。两个自定义 JSON 各完成 24 帧预览，未申请控制权。遥操作与 SDK 采集相关的 40 项回归通过。
- 此前已从实际 Pico 收到双手位姿和两侧 grip/trigger 输入。按键、逐手跟随和录制另做了脚本输入联调；上述双后端回放使用轨迹文件，没有做双后端的实体手柄对比或实机执行。
