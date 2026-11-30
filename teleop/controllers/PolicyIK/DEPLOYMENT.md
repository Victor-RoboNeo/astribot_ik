# T1 PolicyIK：CKPT 导入、SDK teleop 与回放

PolicyIK 的运行目录是 `teleop/controllers/PolicyIK/`，与 [`MINK`](../MINK/) 同级。以下命令在包含这两个控制器的仿真仓库根目录运行。


当前默认版本是第 **527010** 次更新的 **stage 2 FlashSAC 腰部＋双臂**，配置为
[`config/teleop.json`](config/teleop.json)，CKPT 独立位于
[`checkpoints/waist_flashsac_u527010/`](checkpoints/waist_flashsac_u527010/)。
本版本的可执行启动命令、166.7 ms 缓冲和校验方式见 [TIMED_FLASH_SAC.md](TIMED_FLASH_SAC.md)。
下文第 2 节的整机＋底盘窗口打包流程和 `mobile` 结果属于保留的旧 stage 3；需要运行旧版本时显式设置
`ASTRIBOT_POLICYIK_CHECKPOINT_DIR="$PWD/teleop/controllers/PolicyIK/checkpoints"`。

## 1. 配置已有的 ROS 环境

从已安装 ROS 2 Humble 开始。进入仿真仓库根目录，在 Bash 中加载 ROS 并配置 PolicyIK 的路径：

```bash
source /opt/ros/humble/setup.bash
export PIK_CTL="$PWD/teleop/controllers/PolicyIK"
export PIK_CKPTS="$PIK_CTL/checkpoints"
export PIK_SIM_PY="$PWD/.venv/bin/python"
```

首次安装按 [T1 全身遥操作依赖](../../../README_zh.md#t1-全身遥操作依赖)准备共用环境，包括 MuJoCo、ROS 消息和 Astribot SDK 3.1.3 的 Linux x86-64 `cp310` wheel，然后执行 PolicyIK 安装。环境已准备好时只需运行 `--check`，它不安装依赖。

```bash
bash scripts/install_policyik_teleop.sh
bash scripts/install_policyik_teleop.sh --check
```

SDK 推理使用 CPU，Warp 和 CUDA 用于[训练](TRAINING.md)。可用同一解释器核对 ROS 消息和仿真模块：

```bash
source scripts/sdk_collect_env.sh simulation
"$PIK_SIM_PY" - <<'CHECK'
import mujoco, numpy, torch, rclpy, astribot_sdk
from astribot_msgs import msg
from astribot_envs.astribot_envs_factory import AstribotEnvsFactory
from teleop.controllers.PolicyIK.sdk_ik import SDKPolicyIK
print(mujoco.__version__, numpy.__version__, torch.__version__, SDKPolicyIK.__name__)
CHECK
```

## 2. 导入和验证 CKPT

旧 stage 3 发布包在 `teleop/controllers/PolicyIK/checkpoints/` 根目录。该目录包含两份权重和它们对应的两份 JSON；控制器代码留在 `PolicyIK/`。随附发布包的整机权重为第 **816** 次更新；`release.json` 同时锁定整机与底盘窗口哈希。

| 运行时文件 | 来源与用途 |
| --- | --- |
| `policy_checkpoint.pt` | 正式第 3 阶段的 `base_waist_arms_pass.pt` 改为运行时文件名；包含双臂、腰、底盘及协调模块 |
| `chassis_chunk.pt` | [`train_chassis_chunk.py`](examples/train_chassis_chunk.py) 的窗口决策权重，与整机权重分别训练 |
| `experiment.json` | 训练的原始 `configs/experiment.json`；关节顺序、Home、双腕标定和保护参数 |
| `release.json` | 第 3 阶段更新号、候选/合格条数、独立双腕验收标志和两个 SHA-256 |

已部署版本直接验证并走第 3 节：

```bash
"$PIK_SIM_PY" "$PIK_CTL/examples/release_bundle.py" verify "$PIK_CKPTS"
# 应输出 step=816 verified_weights=2 directory=.../PolicyIK/checkpoints
```

SDK teleop 和独立回放都通过 [`CheckpointBundle`](checkpoint_bundle.py) 校验发布的权重，[`PolicyIKModel`](controller.py) 加载两份 CKPT。默认读取 [`config/teleop.json`](config/teleop.json)；SDK 启动时可用 `--controller-config <JSON>` 更换配置文件。`checkpoint_dir` 的相对路径以该 JSON 文件所在目录为起点。Python 调用传入的 `checkpoint_dir` 优先，其次是 `ASTRIBOT_POLICYIK_CHECKPOINT_DIR`，最后使用配置指定的目录。需要核对默认配置实际选择的包时，从仓库根目录运行：

```bash
bash scripts/install_policyik_teleop.sh --check
```

导入**新训练并通过验收**的权重时，先在训练环境中打包。它要求两份独立门槛文件引用相同 CKPT，并验证训练配置的 SHA-256。训练命令及变量来自 [TRAINING.md](TRAINING.md)。

```bash
"$PIK_PY" "$PIK_EXAMPLES/release_bundle.py" assemble \
  --stage3 "$PIK_RUN/base" --wrist-eval "$PIK_RUN/wrist-eval" \
  --chunk "$PIK_RUN/chunk/chassis_chunk.pt" --config "$PIK_ROOT/configs/experiment.json" \
  --out "$PIK_RUN/bundle"
"$PIK_PY" "$PIK_EXAMPLES/release_bundle.py" verify "$PIK_RUN/bundle"
printf '复制此路径：%s\n' "$PIK_RUN/bundle"
```

把刚生成的发布目录放到部署环境可访问的位置，保留其中的四个文件。默认中转目录为仓库下的 `.tmp/policyik-incoming/`；若已有可访问的发布目录，设置 `PIK_INCOMING` 指向它，例如 `export PIK_INCOMING="$PIK_RUN/bundle"`。

在仿真仓库根目录校验并试跑中转包：

```bash
export PIK_INCOMING="${PIK_INCOMING:-$PWD/.tmp/policyik-incoming}"
"$PIK_SIM_PY" "$PIK_CTL/examples/release_bundle.py" verify "$PIK_INCOMING"
ASTRIBOT_POLICYIK_CHECKPOINT_DIR="$PIK_INCOMING" ASTRIBOT_POLICYIK_DOMAIN=114 \
  bash scripts/run_policyik.sh --demo home --settle-s 1
```

隔离回放通过后，停止该后端正在采集的会话，再将四个文件作为一套替换。`last.pt`、`best_dev.pt`、早期 50k CKPT 和旧四分区权重需保留在实验目录。

```bash
set -eo pipefail
mkdir -p .tmp
PIK_STAGING=$(mktemp -d "$PIK_CTL/.checkpoints-next.XXXXXX")
cp -p "$PIK_INCOMING/"{policy_checkpoint.pt,chassis_chunk.pt,experiment.json,release.json} "$PIK_STAGING/"
"$PIK_SIM_PY" "$PIK_CTL/examples/release_bundle.py" verify "$PIK_STAGING"
PIK_BACKUP=$(mktemp -d "$PWD/.tmp/policyik-backup.XXXXXX")
if [ -d "$PIK_CKPTS" ]; then mv "$PIK_CKPTS" "$PIK_BACKUP/checkpoints"; fi
if ! mv "$PIK_STAGING" "$PIK_CKPTS"; then
  if [ -d "$PIK_BACKUP/checkpoints" ]; then mv "$PIK_BACKUP/checkpoints" "$PIK_CKPTS"; fi
  exit 1
fi
"$PIK_SIM_PY" "$PIK_CTL/examples/release_bundle.py" verify "$PIK_CKPTS"
printf '旧版本备份：%s\n' "$PIK_BACKUP/checkpoints"
```

安装后用第 3 节的标准相对轨迹复测。初始化或轨迹检查不通过时，停止采集并在同一终端恢复打印的备份：

```bash
test -d "$PIK_BACKUP/checkpoints"
PIK_REJECTED=$(mktemp -d "$PWD/.tmp/policyik-rejected.XXXXXX")
mv "$PIK_CKPTS" "$PIK_REJECTED/checkpoints"
mv "$PIK_BACKUP/checkpoints" "$PIK_CKPTS"
"$PIK_SIM_PY" "$PIK_CTL/examples/release_bundle.py" verify "$PIK_CKPTS"
```

## 3. 启动与验证

### 隔离诊断：无需头显，自动启动独立仿真

在仓库根目录执行；若此域已占用，改成一个未使用的域。

```bash
ASTRIBOT_POLICYIK_DOMAIN=114 bash scripts/run_policyik.sh --demo home --settle-s 1
ASTRIBOT_POLICYIK_DOMAIN=114 bash scripts/run_policyik.sh --demo mobile --settle-s 1
```

输出包含临时运行目录、权重哈希、末秒与峰值误差、底盘平移/偏航、最少支撑轮数和保护计数。`home` 只验证加载、标定和持稳；`mobile` 复跑存档中的 MINK `04_mixed_handoff` 目标，适合确认底盘接力。

### 标准 teleop：相对轨迹

两个终端都在同一个仿真仓库根目录执行。先在**终端 1** 启动官方 SDK Home 仿真；状态目录和 ROS 域在两端保持一致。复跑时换新状态目录，避免混用旧物理快照。

```bash
export ASTRIBOT_COLLECT_SIM_DOMAIN=115
bash scripts/run_sdk_simulation.sh --headless --state-dir .tmp/policyik-doc-demo/state
```

在**终端 2** 运行。`--execute` 申请仿真控制权并发送 SDK 指令；去掉它可以预览。带图形桌面时可加 `--viewer`。

```bash
export ASTRIBOT_COLLECT_SIM_DOMAIN=115
bash scripts/run_sdk_collect.sh simulation --ik-backend policyik --source relative \
  --left teleop/trajectories/relative/sdk_demo_left.npy \
  --right teleop/trajectories/relative/sdk_demo_right.npy \
  --sim-state-dir .tmp/policyik-doc-demo/state --output .tmp/policyik-doc-demo/episode \
  --settle-time 1 --execute
```

PolicyIK 以 30 Hz 运行，SDK 接口包含腰和底盘；当前 stage 2 的底盘参考固定，腰部目标由双腕内部调配。运行后检查 `.tmp/policyik-doc-demo/episode/` 下的 `metadata.json` 和 `episode.h5`，以及 `provenance/PolicyIK/` 下的 `experiment.json` 和 `release.json`。此前用第 816 次更新的发布权重执行本例，录制了 210 帧。仿真底盘状态文件由 `--state-dir` 指定；`--output` 是采集目录。离开时停止终端 1 的仿真。

### 标准 teleop：XR

通过 [Pico 接入指南](../../../README_TELEOP.md) 确认输入后，沿用终端 1 的仿真域和目录。若刚运行过相对轨迹，先重启终端 1 的仿真，让机器人回到 SDK Home。终端 2 使用：

```bash
export ASTRIBOT_COLLECT_SIM_DOMAIN=115
bash scripts/run_sdk_collect.sh simulation --ik-backend policyik --source xr \
  --with-base --with-torso --hz 30 --scale 0.5 --xr-startup-timeout 3600 \
  --sim-state-dir .tmp/policyik-doc-demo/state --output .tmp/policyik-doc-xr/session \
  --execute --viewer
```

A 定零；左右 grip 各自跟踪，单侧松开时锁存该侧实测末端的世界位姿。双侧松开时制动保持，B 还会清除零点，恢复前需重新按 A。Y 录制或保存，X 丢弃。当前后端仅通过官方仿真及脚本输入验证。

## 坐标和录制

[SDK 采集循环](../../sdk_collect.py#L220-L239)按后端选择 `SDKPolicyIK` 或 [MINK 的 `FeedbackIK`](../MINK/MINK.md#2-一帧数据对应哪些代码)。PolicyIK 的 [`update()`](sdk_ik.py)接收官方物理快照和 SDK 反馈，[`solve()`](sdk_ik.py)接收世界系工具点，经[腕部标定](official.py#L107-L113)后调度策略，返回左右臂、躯干和底盘的 SDK 分组位置、速度及误差。控制权、按键和录制仍由采集循环管理。

| 输入/输出 | 坐标和格式 |
| --- | --- |
| SDK teleop `arm_left_tool`、`arm_right_tool` | 世界系，每手 `[x, y, z, qx, qy, qz, qw]`（米、XYZW） |
| 独立回放 `target_wrist_wxyz` | `(N, 2, 7)`，左、右 `astribot_arm_*_link_7` 世界位姿；`[x, y, z, qw, qx, qy, qz]` |
| 独立 MINK 存档 `target_tool_xyzw` | 可替代 `target_wrist_wxyz`，同为 `(N, 2, 7)`，世界系工具点及 XYZW |
| 独立回放 `time_s` | `(N,)`，从 0 开始严格递增，位置线性插值、姿态用球面插值 |
| HDF5 `ik/policyik_tier` | `0` 双臂，`1` 腰和双臂，`2` 底盘、腰和双臂，`-1` 保持或未分配 |
| HDF5 其他诊断 | `ik/policyik_guard_fraction`、`ik/policyik_chunk_preferred`、`ik/policyik_chunk_velocity`；权重哈希和更新号见 `metadata.json` |

用已保存的 NPZ 直接做官方仿真回放的命令：

```bash
ASTRIBOT_POLICYIK_DOMAIN=114 bash scripts/run_policyik.sh \
  --input teleop/controllers/PolicyIK/examples/mobile.npz --settle-s 1
```

优先看日志中的运动中峰值和末秒误差两个指标。已有标准 teleop 底盘接力复测 `astribot_simulation/.tmp/policyik-teleop-relative.S0PwA4/episode/`：1,872 帧，底盘实测 10.5 cm / 1.59°，四轮全程支撑；末秒双腕最大 0.342 mm / 0.045°，运动中左腕曾偏差 105.5 mm。该记录说明此轨迹可以接力和停稳，不能当作任意运动路径的跟踪指标。
