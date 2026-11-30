# 腰部＋双臂 FlashSAC 部署

以下命令在仿真仓库根目录运行，从已安装 ROS 2 Humble 的环境开始。
共用 SDK 与 Python 3.10 `.venv` 安装方式见 [DEPLOYMENT.md](DEPLOYMENT.md)。

## 模型与配置

默认 [`config/teleop.json`](config/teleop.json) 指向
`checkpoints/waist_flashsac_u527010/`；也可显式使用 `config/waist_flashsac.json`。
该目录包含原始 `qualified.pt`、训练配置 `experiment.json`、验收报告和 `release.json`，
以及 `runtime/waist_tracker.ts`。原始 CKPT 的 SHA-256 是
`0c04c9ed5ca1288ff97718489fd1a7fe8435da76366390430ed13ab7777d9699`。

这是 stage 2、527010 次更新的 FlashSAC 模型。导出的推理模块包含原始 actor 与微调后的父策略，
加载时检查 53 份父策略张量、30 份 actor 张量与原始 CKPT 完全相同。
控制器接收世界系双腕目标，内部安排腰部参与。底盘参考和躯干第 3、4 关节固定。
SDK 工具坐标到训练腕部/TCP 坐标的标定、参考累积、关节界限和实测平衡保护沿用现有接口。

```bash
source /opt/ros/humble/setup.bash
source scripts/sdk_collect_env.sh simulation
bash scripts/install_policyik_teleop.sh --check
.venv/bin/python teleop/controllers/PolicyIK/examples/release_bundle.py verify \
  teleop/controllers/PolicyIK/checkpoints/waist_flashsac_u527010
```

旧 stage 3 权重仍在 `checkpoints/` 根目录；SDK 入口可用
`--controller-config teleop/controllers/PolicyIK/config/legacy_mobile.json` 选回旧模型。

## 隔离持稳与轨迹回放

这两条命令分别自动启动新仿真、测试并退出。每次从 SDK Home 开始。

```bash
ASTRIBOT_POLICYIK_DOMAIN=118 bash scripts/run_policyik.sh --demo home --settle-s 1
ASTRIBOT_POLICYIK_DOMAIN=118 bash scripts/run_policyik.sh --demo dual-arm --settle-s 1
```

输出中 `checkpoint_step` 应为 `527010`，`input_delay_s` 应为 `0.16666666666666666`。
`peak_position_mm` 等跟踪指标对齐缓冲后的当前目标；`raw_live_target_peak_*` 同时保留相对最新输入的误差，
后者包含主动引入的输入延迟。`trace.npz` 同时记录 `target` 和 `tracking_target`。

## SDK teleop

终端 1：

```bash
export ASTRIBOT_COLLECT_SIM_DOMAIN=119
bash scripts/run_sdk_simulation.sh --headless --state-dir .tmp/policyik-waist-live/state
```

终端 2：先按 [Pico 接入指南](../../../README_TELEOP.md)准备输入，再运行：

```bash
export ASTRIBOT_COLLECT_SIM_DOMAIN=119
bash scripts/run_sdk_collect.sh simulation --ik-backend policyik --source xr \
  --controller-config teleop/controllers/PolicyIK/config/waist_flashsac.json \
  --with-base --with-torso --hz 30 --scale 0.5 --xr-startup-timeout 3600 \
  --sim-state-dir .tmp/policyik-waist-live/state \
  --output .tmp/policyik-waist-live/session --execute
```

需要图形窗口时，终端 1 去掉 `--headless`，或在可用桌面上给终端 2 加 `--viewer`。
等待 XR 输入期间不申请 SDK 控制权。A 定零，左右 grip 跟随，双侧松开制动，B 制动并清除零点；Y 录制/保存，X 丢弃。

无头显验证可以把终端 2 的命令换成：

```bash
export ASTRIBOT_COLLECT_SIM_DOMAIN=119
bash scripts/run_sdk_collect.sh simulation --ik-backend policyik --source relative \
  --controller-config teleop/controllers/PolicyIK/config/waist_flashsac.json \
  --left teleop/trajectories/relative/sdk_demo_left.npy \
  --right teleop/trajectories/relative/sdk_demo_right.npy \
  --sim-state-dir .tmp/policyik-waist-live/state \
  --output .tmp/policyik-waist-live/relative-episode --settle-time 1 --execute
```

每次独立验证应重新启动仿真并选用新的输出目录。日志和会话元数据会保留所加载模型及权重哈希。

## 时间与记录

策略频率 30 Hz，每次更新产生一个双臂＋腰部动作，预瞄 5 个策略周期，即 166.7 ms。
实时流先延迟这一时长，再利用已经收到的最新双腕位姿作为预瞄。
预瞄对象是双腕轨迹，在训练 TCP 坐标应用每腕 5.5 cm / 12° 的共同插值上限。
不需要未来全身关节值，也不等待机器人执行完五个动作再计算下一步。

Pico 90 Hz 的同等缓冲时长约为 15 个输入间隔。当前采集循环按 30 Hz 读取输入；
这并不表示已存储所有 90 Hz 源帧。插值和缓存均使用时间戳，未把五个 Pico 帧当成五个策略周期。

HDF5 诊断新增 `ik/policyik_input_delay_s`、`ik/policyik_reference_time_s` 和
`ik/policyik_target_tool_xyzw`。跟踪误差对齐延迟目标；原始输入仍由原有采集字段记录。
松手制动会清空缓冲，重新启用时从新的输入流开始。

## PolicyIK 的 Pico 方向修正

当前两个腰部配置启用 `"teleop_frame": "flip_xy"`。修正只在 PolicyIK 的
`SDKPolicyIK.solve()` 入口执行，共用 Pico 映射、SDK、MINK、机器人实测状态和 CKPT 均保持原样。

每只手以该次握下 grip 时的实测工具位姿为锚点，把 X/Y 平移增量取反，Z 增量保持；
世界系旋转增量用 `D @ delta_R @ D.T` 转换，其中 `D = diag(-1,-1,1)`。
因此绕 X/Y 的方向取反，绕 Z 保持，起始绝对位姿不翻转。
松开单侧时保留共用 mapper 锁存的实测世界位姿；重新握下该侧时使用新锚点。
A 定零、B 或双侧制动会清空本地锚点和跟随缓冲。

该选项作用于所选配置的 SDK teleop 输入（XR 或相对轨迹）。需要按原始世界坐标输入的 SDK
脚本可把自己使用的 PolicyIK 配置设为 `"teleop_frame": "world"`；独立
`PolicyIKController.step()` / NPZ 世界轨迹回放本身不经过这项 Pico 方向修正。

录制中 `ik/policyik_input_tool_xyzw` 是修正前输入，
`ik/policyik_mapped_tool_xyzw` 是修正后的实时输入，
`ik/policyik_target_tool_xyzw` 是再经过时间缓冲后的策略当前目标。
