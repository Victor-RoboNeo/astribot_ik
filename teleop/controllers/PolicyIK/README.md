# Astribot T1 · PolicyIK

与 `../MINK/` 并列。默认配置选择
[`checkpoints/waist_flashsac_u527010/`](checkpoints/waist_flashsac_u527010/) 中第 **527010** 次更新的
stage 2 FlashSAC 腰部＋双臂模型。`qualified.pt` 包含 actor 和微调后的父策略；
`runtime/waist_tracker.ts` 是二者的部署导出，加载时逐张量核对原始 CKPT，并校验两份文件的 SHA-256。
外部仍只输入双腕位姿，内部调配腰部；底盘和躯干第 3、4 关节保持固定参考。

控制频率为 30 Hz，每周期生成一个动作。当前实时输入缓冲 5 个策略周期（166.7 ms），用已收到的最新双腕目标
为延迟后的当前目标提供有界预瞄，限制为每腕 5.5 cm / 12°。Pico 90 Hz 对应约 15 个输入间隔的时长；
现有 teleop 循环以 30 Hz 取样，不代表已逐帧采集全部 90 Hz 输入。详见[本版本部署说明](TIMED_FLASH_SAC.md)。

旧 stage 3 整机和底盘窗口权重保留在 `checkpoints/` 根目录，可用 `config/legacy_mobile.json` 或
`ASTRIBOT_POLICYIK_CHECKPOINT_DIR` 切换。
- [安装、完整模型导入、数据收集与训练](TRAINING.md)：依赖安装、可执行的导入和采样代码、三阶段命令、独立验收。
- [CKPT 导入和 SDK teleop](DEPLOYMENT.md)：安装两份权重、校验、相对轨迹、XR 和录制接口。
- [论文原理与 T1 分层设计](DESIGN.md)：参考累积和重力、双腕到全身分配、坐标变换和底盘时间窗。

## 安装

完成 [共用 SDK 遥操作环境](../../../README_zh.md#t1-全身遥操作依赖)后，在仓库根目录运行 `bash scripts/install_policyik_teleop.sh`。已安装时加 `--check` 核对 Python 环境和所选版本的两份权重。

## SDK teleop 入口

使用 [共用 SDK 入口](../../../README_zh.md#t1-全身遥操作)，两端均在仿真仓库根目录。终端 1 启动官方 T1 MuJoCo 仿真，保留默认 SDK Home 和底盘配置：

```bash
ASTRIBOT_COLLECT_SIM_DOMAIN=87 ASTRIBOT_MUJOCO_PASSIVE=1 bash scripts/run_sdk_simulation.sh
```

按 [Pico 接入指南](../../../README_TELEOP.md) 准备输入后，到终端 2 运行：

```bash
ASTRIBOT_COLLECT_SIM_DOMAIN=87 bash scripts/run_sdk_collect.sh simulation \
  --ik-backend policyik --source xr --with-base --with-torso \
  --hz 30 --scale 0.5 --xr-startup-timeout 3600 --execute --viewer
```

A 定零，左右 grip 独立跟踪。单侧松开时锁存该侧实测末端位姿，双侧都松开时制动保持。B 也会制动保持，同时清除零点，恢复前需重新按 A。Y 录制或保存，X 丢弃。省略 `--execute` 可预览。

PolicyIK 固定 30 Hz，SDK 分组接口包含底盘和躯干；当前 stage 2 仅学习双臂与腰部，底盘保持初始参考，躯干第 3、4 关节固定。切换时省略 `--motion-profile`；若仿真已移离 SDK Home，先重启仿真。此后端只支持官方 T1 仿真。

默认加载 `teleop/controllers/PolicyIK/config/teleop.json`。可用 `--controller-config <JSON>` 覆盖权重目录和重规划间隔。`checkpoint_dir` 的相对路径以该 JSON 所在目录为起点；已有的 `ASTRIBOT_POLICYIK_CHECKPOINT_DIR` 环境变量仍可覆盖目录。

无需头显也可用同一入口跑相对双腕轨迹：

```bash
bash scripts/run_sdk_collect.sh simulation --ik-backend policyik --source relative \
  --left teleop/trajectories/relative/sdk_demo_left.npy \
  --right teleop/trajectories/relative/sdk_demo_right.npy --execute
```

如果现有仿真占用默认域，可用 `ASTRIBOT_COLLECT_SIM_DOMAIN` 选择空闲域，两端保持一致。
模拟器用 `--state-dir .tmp/policyik-live`，teleop 端用 `--sim-state-dir .tmp/policyik-live`，
即可隔离物理快照与启动配置。[SDK 数采指南](../../SDK_COLLECTION.md#官方仿真)给出了完整的两终端示例。加 `--headless` 可关掉仿真窗口。

## 接口和结果

`SDKPolicyIK`（[`sdk_ik.py`](sdk_ik.py)）实现 SDK teleop 的 `update()` / `solve()`：
每周期用官方仿真物理快照更新状态，把 teleop 的世界系 `arm_left_tool`、`arm_right_tool` 位姿（XYZ + XYZW）
标定为训练所用的双腕坐标；返回 SDK 分组位置、速度及诊断，由 teleop 采集循环下发。
当前腰部支撑目标由 PolicyIK 从双腕位姿内部生成；stage 2 不生成底盘移动目标。检查车轮支撑、倾角、质心及力矩；底盘速度分别限于 0.085 m/s 和 0.18 rad/s。

会话沿用 teleop 的 `metadata.json`、HDF5 和录制目录，另记录策略更新号、权重哈希、分配层级、
底盘窗口是否参与和命令保护比例。`ik/policyik_tier` 为 `0`（双臂）、`1`（腰和双臂）、
`2`（底盘、腰和双臂）或 `-1`（保持或未分配）。

旧 stage 3 可通过 `ASTRIBOT_POLICYIK_CHECKPOINT_DIR="$PWD/teleop/controllers/PolicyIK/checkpoints" bash scripts/run_policyik.sh --demo mobile` 隔离复跑 MINK 的 `04_mixed_handoff`。
该诊断也接受 `--input file.npz`：`time_s` 从零开始递增；`target_wrist_wxyz` 形状 `(N, 2, 7)`，
左右腕依次为 `[x, y, z, qw, qx, qy, qz]`，位置单位米，腕部坐标为两个 `astribot_arm_*_link_7`。
MINK 存档也可直接使用 `target_tool_xyzw`。
