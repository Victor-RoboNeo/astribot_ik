# MINK 控制器

`coordinated` 是当前的全身 MINK 控制策略。在仿真中同时开启 `--with-base --with-torso` 就会启用它；底盘或腰部未启用时，MINK 在已开放的自由度内直接跟踪双手目标。整套全身分配目前只支持仿真。

- [MINK.md](MINK.md)：控制逻辑、每帧代码流程与 IK 接口（含源码行号）。
- [COORDINATED.md](COORDINATED.md)：动作分配与[配置参数](config/coordinated.json)。
- [BALANCE.md](BALANCE.md)：官方仿真的模型支撑包络、轮地诊断与故障处理。
- [COLLECTION.md](COLLECTION.md)：离线相对轨迹和数采格式。

## 官方仿真与 Pico

先按 [共用安装流程](../../../README_zh.md#t1-全身遥操作依赖)准备环境，按 [全身遥操作](../../../README_zh.md#t1-全身遥操作)启动仿真和 Pico 采集，选择 `--ik-backend mink`。已启动仿真、Pico 已连接时，也可在仓库根目录使用 MINK 便捷入口：

```bash
bash scripts/run_coordinated_teleop.sh
```

该脚本启动 MINK XR 遥操作和反馈窗口。A 定零，握对应侧 grip 跟随；B 停止跟随、制动后让双臂和腰回 SDK Home，回位结束后重新按 A。Y 开始或保存录制，X 丢弃当前片段。全身默认配置是 [`config/coordinated.json`](config/coordinated.json)；`--controller-config` 或兼容的 `--motion-config` 可指定其它 JSON。相对轨迹和数据字段见 [SDK 数采指南](../../SDK_COLLECTION.md)。

## 真机双臂匹配仿真速度

在项目根目录执行：

```bash
bash scripts/run_mink_arms.sh real --arm-velocity-profile model --arm-dynamics-profile soft --execute
```

`model` 按左右臂各关节的 URDF 速度边界运行：每侧 `[3, 3, 3, 5, 10, 5, 5] rad/s`，覆盖臂/腕标量限速；平移缩放仍默认 `0.5`。控制组仍为双臂。

`--arm-dynamics-profile soft` 取消 MINK 额外的 `4 rad/s²` 加速度、`80 rad/s³` jerk 硬限制及其提前刹车包络，主 QP 和通用逆解选择都以上一帧接受的关节速度作为软平滑参考；通用逆解在保持 EEF 跟踪的零空间内，用“稀疏关节行程＋上一帧速度差”的严格凸目标，兼顾较少关节运动和连续速度，避免最小行程解来回切换；单腕可完成时仍优先只动该腕关节。保留关节速度、位置、反馈 lead、SDK 检查和 `15 cm` EEF 误差停止检查。不传该参数时默认 `bounded`，沿用原有加速度和 jerk 限制。B 回 Home 的规划独立于此参数。

SDK 3.1.3 未公开硬件加速度和 jerk 的绝对最大值，因此 `soft` 表示取消额外软件限制；SDK `direct` 模式也不能据此视为提供硬件加速度和 jerk 兜底。

## 独立运动学回放

在仿真仓库根目录执行。若 `.venv` 已就绪，可直接运行回放；首次配置可使用已有的 Python 3.10 仿真环境：

```bash
conda activate astribot_simulation
PIP_CONSTRAINT="$PWD/teleop/controllers/MINK/constraints-tested.txt" bash scripts/install_mink_teleop.sh
```

以下命令只用 MuJoCo 模型做运动学回放，无需 ROS 或 SDK 控制会话。窗口中空格暂停，R 重播。

```bash
# 用新版全身 IK 回放 1 m 前移轨迹
bash scripts/run_mink_teleop.sh --robot t1 --with-base --with-torso \
  --trajectory teleop/trajectories/t1_forward_1m.json

# 回放螺旋线，保存末端误差等指标
bash scripts/run_mink_teleop.sh --robot t1 --with-base --with-torso \
  --trajectory teleop/trajectories/t1_helix_1m_r02_3turns.json \
  --headless --stats .tmp/mink_helix_stats.json

# 生成可编辑的轨迹示例（包括初始关节姿态）
bash scripts/run_mink_teleop.sh --robot t1 --demo forward --write-demo /tmp/mink_trajectory.json
```

轨迹以秒为时标，关键帧提供左右手的 `[x, y, z, qx, qy, qz, qw]`。`world` 是世界系，`chassis` 固定在起始底盘系。位置线性插值、四元数走最短弧，详见 [trajectory.py](../../trajectory.py)。若需检查实际轮地接触和执行误差，请用官方仿真。

从仓库根目录运行 `.venv/bin/python -m unittest discover -s teleop -t . -q` 可同时验证 MINK 和公共遥操作、数采代码。
