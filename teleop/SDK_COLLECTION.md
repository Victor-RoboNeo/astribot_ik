# Mink + 官方 SDK：遥操作与采集

**首次接入 PICO 4 Ultra 企业版，请先看 [完整安装与操作 README](../README_TELEOP.md)。**
包含 PC Service / Pico 准备、输入检查、仿真启动和遥操作步骤。

入口：`astribot_sdk_collect.py`。仿真和实机共用采集循环，切换 `--backend simulation|real`。

```
两路相对 EEF 轨迹 / XRoboToolkit XrClient
        ↓  固定坐标标定、A 定零使能 / B 停止复位
SDK current 反馈 → MuJoCo FK → Mink 差分 IK
        ↓  双臂关节位置/速度，可选躯干 4 关节及底盘累计位置/速度
Astribot.set_joints_position(..., velocity=..., control_way="direct",
                            use_wbc=False, add_default_torso=False)
        ↓
官方 simulation / real 驱动 → 下一周期 SDK current 反馈
        ↘ HDF5 + 官方 XRoboToolkit DataLogger 分块 PKL
```

这里不调用 SDK 的笛卡尔控制、IK 或 WBC。电机层仍由官方 SDK / 驱动执行。
原来的 `astribot_collect.py` 保留：它直接积分 Mink 并渲染，是离线运动学采集。
本入口的 `state` 来自 SDK 实际反馈，`action` 是下发目标，二者不会混为一谈。

## 环境

在 `astribot_simulation` 仓库根目录中执行。

```bash
bash scripts/install_sdk_collect.sh /path/to/astribot-sdk-wheels
```

使用 `.tmp/mink-teleop-venv/bin/python`，安装本机提供的 SDK 3.4.8、link 3.1.7、
deps 1.4.0、msgpack 1.1.2、XRoboToolkit Python SDK 1.1.0；Mink 和旧采集环境沿用。
**版本限制：** 官方 SDK wheel 的元数据固定 NumPy 1.22.4，而当前仿真/Mink 环境使用
1.26.4。安装脚本通过 `--no-deps` 保留 1.26.4；这里只验证使用到的关节控制、反馈与 FK
接口，不代表该组合满足厂商全部依赖要求。

3.1.3 构造函数会自动申请控制权，因此本入口在创建对象前检查签名并拒绝旧版本。
3.4.8 使用 `auto_acquire_control=False`；只有给出 `--execute` 才申请指定部位控制权。
不自动回 home、不激活驱动、不上电。

XR 真正运行还需要官方 **XRoboToolkit PC Service** 和连接的 PICO 设备。
Python binding 安装成功不等于头显已连接。启动默认等待 15 秒，要求有效双手柄位姿、
至少两个不同的输入时间戳且 A/B/X/Y 均松开，再申请控制权。`--xr-startup-timeout` 可调整
启动等待；运行中仍按 `--input-timeout` 检查，超时会结束采集。

不启动机器人即可检查 XR 输入：

```bash
bash scripts/check_xr_input.sh --wait 30 --duration 60
```

## 官方仿真

终端 1，启动隔离的官方仿真：

```bash
bash scripts/run_sdk_simulation.sh
```

仍使用官方 `AstribotEnvsFactory`、MuJoCo 动力学和 SDK ROS 接口。
启动姿态默认读取已安装 SDK 的 T1 `poses.home`，同时设置仿真 qpos 和初始 PD 目标，
解决原全零姿态与 SDK Home 不一致的问题；不会调用真机 `move_to_home()`。
可用 `--print-profile` 查看关节角及来源，用 `--initial-pose model-zero` 恢复全零启动。
来源与校验和会写入采集会话的 `simulator_launch_profile`。
独立启动参数将动态底盘位置增益设为 3、位置差分前馈设为 0，抑制小幅 IK 修正造成的振荡；
不改 `config/` 下的原文件。可用 `--factory-chassis` 恢复官方默认参数。
本机完整采集测试使用独立参数；默认动态底盘参数曾触发跟踪滞后检查，不把它标为已通过。

终端 2，双手相对轨迹控制与采集：

```bash
bash scripts/run_sdk_collect.sh simulation \
  --source relative \
  --left teleop/trajectories/relative/sdk_demo_left.npy \
  --right teleop/trajectories/relative/sdk_demo_right.npy \
  --with-base --execute
```

示例轨迹为 6 秒向前 10 cm、半径 5 mm 的一圈小螺线；再记录 1 秒收敛过程。
`--settle-time` 控制末尾保持时间。自有文件仍支持 Nx3 / Nx7 `.npy` 或带时间戳 JSON，
语义见 `COLLECTION.md`。本入口要求第一帧相对位移和转角为零，直接锚定当前实测 EEF。

手动遥操作：

```bash
bash scripts/run_sdk_collect.sh simulation --source xr --with-base --with-torso \
  --limit-policy urdf --motion-profile arms-first --scale 0.5 --hz 30 --execute --viewer
```

- 启动时不跟随。A 确认零点；随后按住哪侧内侧 grip，就只更新那侧 EEF 目标。
- grip ≥ 0.5 视为按住；松开侧的末端目标锁定在世界系，关节可以补偿底盘和躯干运动。
- 再次按住该侧 grip 时用当前手柄与实测 EEF 接续，避免跳变。两侧都松开后，已激活过运动的
  平衡 `arms-first` 仿真可进入 `SETTLE`，固定双手世界目标并柔性回正机身。B 取消回正并制动保持。
- B 停止跟随并清除零点。`coordinated` 仿真先受限刹停底盘，再让双臂和躯干回 SDK Home；
  其他模式保持当前位置。回位后按 A 才能恢复跟随。B 不退出进程。
- Y 开始录制，再按 Y 完成保存；X 废弃当前录制，不影响之前保存的片段。
- 操控与录制独立，B 不结束录制。grip 为逐手使能，trigger 只记录。
- 按下沿触发，长按不重复；A+B 同时按以 B 优先，X+Y 以 X 优先。
- Ctrl-C / 本地反馈视窗 Q 或关闭退出会话；未按 Y 保存的片段进入 interrupted/。
- 默认映射 XR 的右/上/后轴到机器人初始底盘的前/左/上轴。
  `--xr-rotation` 可给 9 个数标定旋转；`--scale` 调整位移比例。
- `--with-torso` 将躯干 4 个关节加入求解和下发；头和夹爪不参与。trigger 尚未连接夹爪开合。
- `--viewer` 在独立进程中显示 SDK 反馈重建的机器人姿态；官方仿真本身还有自己的物理视窗。
  该隔离避免本机 SDK 原生库与 MuJoCo GLAD 的同进程冲突。视窗启动成功后才申请控制权；
  运行中视窗异常退出会使采集循环停止并进入保持/释放流程。

仿真固定使用 loopback DDS、`ROS_LOCALHOST_ONLY=1`，默认 domain 87。
用 `ASTRIBOT_COLLECT_SIM_DOMAIN` 改 domain，两端保持一致。不会沿用实机 domain 25。

## 实机

先准备机器人官方驱动及可读的 ROS2 `/<part>/joint_space_states`，完成模型/工具标定。
本入口除了 SDK 连接，还要求能订阅官方状态 topic，以验证反馈来源与新鲜度。
只建立 SDK 的远程连接、看不到 ROS topic 的部署暂不支持。

先运行无命令预览：

```bash
bash scripts/run_sdk_collect.sh real --source xr --with-base --viewer
```

现场完成模型、急停、控制权与运动范围核验后，运行同一命令加 `--execute`。
可传 `--ip` 给官方 SDK；ROS 状态网络仍需独立正确配置。
实机默认 domain 25，可用 `ASTRIBOT_COLLECT_REAL_DOMAIN` 修改。
**本次开发没有向实机发送动作；实机接口不等于已经通过实机验收。**

默认 `--sdk-chassis-transform 0 0 0.0562 0 0 0 1` 来自本机 SDK 3.4.8
T1 v3 profile 的 `astribot_torso.yaml: weld_to_base_pose`，并用三组不同关节姿态比对了
官方 FK 与 MuJoCo FK。它只用于把 MuJoCo chassis 坐标表达转换到 SDK chassis 做一致性检查，
不会向双手轨迹添加 5.62 cm 的运动。实机硬件修订版或工具不同，需要提供实际标定值。
实机启动时，任一手位置差 > 2 cm 或姿态差 > 0.1 rad 会在申请控制权之前失败。
不提供跳过这项检查的开关。

## 求解、底盘与停止行为

同一工作区的 SDK 仿真只能启动一个实例，重复启动会拒绝，避免 SDK 时间戳和物理快照互相覆盖。

- Mink 每周期从实际反馈重建状态；平衡仿真采用物理线程的原子 qpos/qvel 快照，
  SDK 原始反馈另行记录。其他模式使用 SDK current 反馈，不沿用上一帧预测姿态。
- 仿真默认开启独立的硬平衡约束与真实物理反馈检查，详见 [BALANCE.md](BALANCE.md)。
  重心/地面支撑力/制动余量优先于 EEF 跟踪和运动偏好；`urdf`、`legacy` 均不会关闭平衡检查。
- 优化双臂 14 DOF，可加 `--with-torso` 的 4 个躯干关节和 `--with-base` 的底盘 x/y/yaw。头和夹爪冻结。
- 同时启用躯干和底盘时，动作向量按左臂 7、右臂 7、躯干 4、底盘 3 排列，共 21 维。
- 未按 grip 的 EEF 仍保留固定世界系目标参与软任务求解，实际静止精度受求解与物理跟踪误差影响。
- 仿真默认 `--motion-profile arms-first`：用手臂几何预估解判断姿态变化需求，连续调整腰部
  运动 cost，最终仍用同一个全身 QP 求解双手目标。小动作优先手臂，较大动作沿目标变化方向
  使用腰部升降/屈伸/旋转；底盘用单独的当前 frame 任务抑制运动。
  同时启用平衡/腰部/底盘时叠加 `elastic_*` 软任务：大范围动作牵引底盘，结束后回正腰部，
  不恢复底盘初始世界位置，不强制恢复腰部高度，不使用头部目标。详见 [BALANCE.md](BALANCE.md)。
  `eef_spring_*` 追加双手相对上身的三维弹簧，帮助下腰后的回升；`elbow_spring_*` 使
  过度伸直/折叠的肘部趋向舒适姿态。它们保持 EEF 世界目标及原生限位不变。
  手臂预估解不下发，不用于绕开最终解的 URDF 速度约束。
- 没有 head view、HMD 或 look-at 目标；参考 HoMMI 的 nominal/current posture 和 base-frame
  任务组织方式，但不引入它的头部任务、COM 额外边界或 RBY1 专属躯干等式。
  配置为 `teleop/config/arms_first.json`；成本越大越抑制运动。详细说明见 `HOMMI_ADAPTATION.md`。
- 仿真默认 `--limit-policy urdf`：从安装的官方 SDK T1 v3 整机 URDF 读取手臂/躯干的
  `lower`、`upper`、`velocity`，不叠加手写的速度上限或限位余量；平面底盘没有额外速度上限。
  `--max-*-velocity` 和 `--max-target-distance` 在该策略下不生效。
- 不因实测关节超出范围 0.001 rad 而退出。记录和渲染保留真实反馈；仅求解起点及所有下发
  关节目标按 URDF 范围投影，包括松开 grip、B 和退出时的保持目标。
  物理反馈仍可能越界，位置/速度指令不等同于实际执行状态。
- 会话 metadata 保存 `limit_policy`、`native_limits`、`feedback_limit_handling`，
  `provenance/limits.urdf` 保存限位源文件，供采集结果追溯。
- `motion_allocation` 保存软偏好配置、哈希和参考源码版本；`provenance/motion_config.json`
  是配置副本。`ik/motion_allocation` 的列依次为：腰部辅助程度、手臂舒适尺度比、仅手臂
  预估解的等效米残差、x/y/z 方向占比。字段顺序也写入 `motion_allocation_columns`。
  手臂舒适参考取 collector 启动时的实测姿态（配套仿真默认 SDK Home）；A 只重设遥操作零点。
  `ik/eef_spring` 是左右手各五列：相对上身参考点 dx/dy/dz、肘角、边界激活程度；
  metadata 的 `eef_spring_rows` / `eef_spring_columns` 给出行列含义。
- `auto` 在 simulation 选择 `urdf`，real 选择 `guarded`。`urdf` 仅允许用于 simulation。
  `guarded` 仍采用原先的手臂 0.5 rad/s、躯干 0.25 rad/s、底盘 0.15 m/s / 0.25 rad/s
  以及逐帧命令检查。两种策略均有末端任务、姿态正则和冻结自由度约束；没有碰撞避障任务。
- SDK 的底盘 `[x,y,yaw]` 是车体系速度的累计量，不是世界坐标。
  仿真直接使用真实底盘世界位姿及 roll/pitch，SDK 里程计另外记录。发送底盘目标为
  `本周期实测累计量 + IK 车体系速度 / 已核验 Kp`，匹配官方仿真底盘 P 控制器；
  FF/D/deadband 必须为零，避免积攒远端目标。其他模式保留官方示例 202/203 的命令积分。
  没有真机 SLAM、外部定位或同等 roll/pitch/接触反馈接入。
- 数值反馈通过官方 SDK 获取；独立 ROS 订阅只核对 frame_id、源时间戳与接收时间。
  仿真必须为 `frame_id=simulation`，实机不得是 simulation。
  不用“关节位置不变”判断断线；相同数值的新时间戳仍是有效静止反馈。
- 默认状态超时 0.3 秒、XR 超时 0.25 秒；通信失效、无效数值和求解失败仍会停止。
  仿真 `urdf` 策略不再因 EEF 距离/转角、单步命令变化、底盘状态增量或跟踪 lag 退出。
  `guarded` 保留这些检查；旧 `--disable-base-lag-check` 参数只在 simulation 下可用。
  不会重复发送失败的求解结果。
- XR 公开 binding 暴露的是整包时间戳，当前不能检查每个实体手柄的独立追踪置信度。
  头显端应持续打开 Controller / Send；启动检查不等于逐手柄追踪质量验收。
- 平衡仿真退出时尝试有限时间的受约束制动；每条命令必须通过同样的非线性复核，
  不可行或状态断线时不绕过检查发送保持命令，保留最后验证目标并释放控制权，错误写入 metadata。
  其他模式保留新鲜反馈下的一次零速度保持。该失效处理不保证失稳之后必能恢复。
  这是 Python 应用层停止逻辑，不是独立于进程的硬件急停或看门狗。

## 数据

相对轨迹仍自动保存到 `datasets/xrobotoolkit/sdk_simulation/episode_*` 或 `sdk_real/episode_*`。
XR 改为 `sdk_simulation/session_*` 或 `sdk_real/session_*` 会话，只有按 Y 才开始记录状态/动作。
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
| `action/sdk_position, sdk_velocity` | Mink 生成的 SDK 关节命令 |
| `action/submitted` | 已调用下发 API；不代表硬件确认到达 |
| `target/eef_pose` | 本次双手目标 |
| `input/*` | 原始位姿、时间戳、grip/trigger、`buttons_abxy`、`events`、`calibration_id`、`calibrated`、逐手 `hand_enabled`、整体使能状态 |
| `time/*` | SDK 读取前后本机时钟、匹配到的各部位 ROS 源时钟、接收时间、下发时间 |
| `tracking/position_error_m` | 测得 EEF 与目标的误差 |
| `ik/*` | 本次预测解的误差与求解耗时 |

`state[t]` 在 `action[t]` 之前读取，下一次反馈是 `state[t+1]`；不能把同帧 state 当成
action 的执行结果。SDK 各 getter 顺序调用，不能宣称多个部位/速度/力矩是硬件原子快照。
源时间戳属于位置消息；位置匹配经过短暂等待处理 SDK 和观察订阅的 DDS 到达次序差。
末尾退出保持动作属于清理阶段，不是训练样本；最后一帧不保证有对应 next_state。

记录 HDF5、官方 XRoboToolkit PKL 分块、配置/版本/源码副本、完整解析后的 MJB 模型快照。
若通过配套脚本启动仿真，也记录该存活进程的启动配置。
模型通过已有缓存硬链接共享，不重复消耗约 265 MB。

```bash
PYTHONNOUSERSITE=1 .tmp/mink-teleop-venv/bin/python \
  -m teleop.inspect_sdk_episode datasets/xrobotoolkit/sdk_simulation/session_实际目录名/episodes/episode_实际目录名
```

该检查器核对帧数、时间次序、维度、提交标志、PKL 文件校验和及模型校验和。
它不会反序列化外部 PKL。

当前 SDK 入口采集状态和动作，**不包含相机数据**。官方仿真当前不发布相机；实机相机也尚未
接入本入口。原有离线采集器的三路 MuJoCo 渲染图像仍可使用，但不能将其标成实机/SDK 传感器图像。

## 对照的官方接口

本机 `../astribot_sdk/examples/105-set_joint_position_direct.py`、`202-chassis_joy_control_local.py`、
`203-chassis_joy_control_global.py`，以及已安装 3.4.8 的公开签名/docstring。
XR 输入来自固定版本 `../XRoboToolkit-Teleop-Sample-Python/xrobotoolkit_teleop/common/xr_client.py`。
不复用该示例的 Placo 求解器。

## 本机验证结果

- 独立 grip、躯干 IK、SDK 契约、A/B/Y/X 与录制共 40 项回归通过；覆盖 B 互锁、逐手固定目标、重握无跳变、21 维动作、慢写盘和失败不发布。
- 脚本输入驱动官方动态仿真的 180 帧联调通过；未按侧目标逐帧不变，躯干实测关节发生运动，Y 保存后数据校验通过。
- 正式启动脚本、官方动态仿真、SDK 下发、Mink、独立反馈视窗与数据校验已跑通。
  7 秒样例记录 207 帧、底盘前进约 10.16 cm，结束双手误差约 0.86 / 0.82 mm。
- 开附加反馈视窗时中位频率约 30 Hz；只保留官方仿真窗口的另一轮为约 50 Hz。
  Python/ROS/渲染不保证硬实时，HDF5 记录实际时间，不伪造固定频率。
- 无 XR 数据时测试得到 `failed`、0 帧、`control_acquired=false`，未申请控制权。
- 已收到实际 PICO 双手位姿和两侧 grip/trigger 数据；新按键链路通过官方动态仿真中的脚本集成测试。没有向真实机器人发送命令。
