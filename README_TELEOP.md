# Astribot T1 · MINK 全身 IK

这份集成以官方 `Astribot-Dev/astribot_simulation` `aos` 分支的 `c04acaf58b0b` 为基线，保留 T1 的 MuJoCo 动力学与 ROS/SDK 接口。新版控制器用 `--motion-profile coordinated` 选择，入口是 [`scripts/run_coordinated_teleop.sh`](scripts/run_coordinated_teleop.sh)。

控制器根据双手在世界坐标中的运动选择手臂、腰部和底盘的分工。小范围转肘或原地转腕只用手臂；持续较快的平移和接近臂展的动作可以由腰部与底盘接力。共同绕底盘的运动才触发底盘偏航，腰部偏航始终锁定。双手同向升降时由腰部折叠，尽量保持胸部竖直。主求解确定双手末端与身体运动后，剩余可行自由度优先向 SDK Home 靠近。详见[动作分配规则](teleop/COORDINATED.md)。

## 获取模型和 ROS 消息

```bash
git clone git@github.com:Victor-RoboNeo/astribot_ik.git
cd astribot_ik
```

模型、网格和 ROS 消息都在本仓库内。版本见[上游来源](VENDORED_SOURCES.md)。以下命令从仓库根目录运行。

## 跑官方仿真和 Pico 遥操作

已验证环境：Ubuntu 22.04 x86_64、ROS 2 Humble、Python 3.10、MuJoCo 3.17.0、MINK 1.3.0、Astribot SDK 3.4.8。先安装 ROS 2。Astribot 官方 SDK wheel、XRoboToolkit PC Service 和 Pico 客户端需另行准备。

```bash
source /opt/ros/humble/setup.bash
ASTRIBOT_SIMU_PY_VERSION=3.10 bash scripts/install.sh
conda activate astribot_simulation
export PIP_CONSTRAINT="$PWD/teleop/constraints-tested.txt"
bash scripts/install_mink_teleop.sh
bash scripts/install_xrobotoolkit_collect.sh
bash scripts/install_sdk_collect.sh /path/to/astribot-sdk-wheels
```

官方安装脚本会编译 ROS 消息。若要重编，在已激活 Python 3.10 环境并加载 ROS 的终端运行 `bash scripts/build.sh`。SDK wheel 目录须包含安装脚本列出的三个 x86_64 wheel。官方安装详见[仿真环境文档](README_zh.md#安装)，SDK 与采集格式详见[SDK 文档](teleop/SDK_COLLECTION.md)。

终端一，在图形桌面启动仿真。它从 SDK Home 启动：

```bash
ASTRIBOT_COLLECT_SIM_DOMAIN=87 ASTRIBOT_MUJOCO_PASSIVE=1 bash scripts/run_sdk_simulation.sh
```

启动 XRoboToolkit PC Service，连接 Pico 并打开 Controller 与 Send。走 USB 时可用 `bash scripts/connect_pico_usb.sh` 建立 ADB 反向转发，将 Pico 客户端的网络目标设为 `127.0.0.1`。`bash scripts/check_xr_input.sh --wait 30 --duration 10` 可先检查双手跟踪。

终端二，用同一个仿真域启动 MINK 遥操作：

```bash
ASTRIBOT_COLLECT_SIM_DOMAIN=87 bash scripts/run_coordinated_teleop.sh
```

**A** 校准；按住任一侧 **Grip** 跟踪该侧末端，松开后保持世界坐标目标。**B** 停止跟踪、制动并回 SDK Home，之后重新按 A。**Y** 开始／保存录制，**X** 丢弃当前录制。

## 离线快速检查

只做运动学播放时，可用内置模型，并通过 Python 3.10 或 3.11 安装 MINK 环境。没有 SDK 时使用 `guarded` 限位；姿态偏好以初始臂姿和配置里的腰部默认角为参考。装有官方 SDK 时用 `--limit-policy urdf` 读取原生限位。

```bash
bash scripts/install_mink_teleop.sh
bash scripts/run_mink_teleop.sh --robot t1 --with-base --with-torso \
  --limit-policy guarded --motion-profile coordinated --demo circle \
  --headless --duration 5 --stats .tmp/mink-demo.json
```

`teleop/trajectories/` 提供合成轨迹，[轨迹格式与运行参数](teleop/README.md)有更多示例。运动学播放适合看姿态和可达性；底盘漂移、跟踪误差及轮地接触以官方仿真的物理反馈为准。

## 源码与验证

- [`teleop/mink_player.py`](teleop/mink_player.py) 构建 MINK IK；[`teleop/coordinated_motion.py`](teleop/coordinated_motion.py) 分配身体运动并选择接近默认姿态的解。
- [`teleop/balance.py`](teleop/balance.py) 验证支撑和接触合力；[`teleop/chassis_rate.py`](teleop/chassis_rate.py) 约束底盘加速度与 jerk。
- [`teleop/sdk_collect.py`](teleop/sdk_collect.py) 连接输入、SDK 与记录；[`teleop/config/`](teleop/config/) 保存控制参数。
- [`teleop/tests/`](teleop/tests/) 存放测试。当前源码快照通过 150 项远端回归测试。仓库根目录运行 `shasum -a 256 -c teleop/SOURCE_SHA256SUMS` 可核对与验证源码一致。矩阵、求解和反馈均未因打包而改动。
