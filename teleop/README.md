**Mink 双手轨迹可视化**

> [PICO 4 Ultra 企业版 SDK 遥操作完整入门](../README_TELEOP.md)

独立入口 `astribot_teleop.py` 直接加载 Astribot 的 MuJoCo 场景。双手位姿 → Mink 速度 IK → 关节姿态 → `mj_forward` → MuJoCo viewer。此入口不创建 ROS 节点，不导入 Astribot SDK，不使用原仿真控制器。

当前是运动学可视化，支持 S1、T1。默认只移动双臂；`--with-base` 开放底盘 X、Y、yaw，与双臂共同参与 Mink 求解。底盘高度、roll/pitch、腰、头、夹爪、车轮保持固定。没有物理动力学、轮地接触驱动或碰撞避免。后续 VR 输入可复用 `Pose` 对象和 `MinkRobot.step(targets, dt)`，替换文件轨迹采样部分。

**双手向前 1 米，带底盘运动**

```bash
cd astribot_simulation
bash scripts/run_mink_teleop.sh --robot t1 --with-base \
  --trajectory teleop/trajectories/t1_forward_1m.json
```

双手从身前初始位置沿初始底盘 **+X** 前进 1 米，12 秒完成，保持高度、双手间距和姿态。+X 与模型胸前和 `lidar_front` 的安装方向一致。轨迹以 50 Hz 采样五次平滑进度 `10u³−15u⁴+6u⁵`，起点和终点速度、加速度为零，播放时关键帧之间仍使用线性插值。默认另有 1 秒进入第一帧的过渡。

这里仅指定双手目标，没有给底盘写入预设位移。Mink 同时优化 14 个手臂自由度与底盘 3 个自由度；在底盘模式下，手臂姿态正则权重为 0.05，偏向保持初始手型。这条两手同步平移轨迹的解由底盘承担约 1 米移动，手臂保持原姿态。输入不同的双手目标时，手臂仍可参与运动。

底盘平移限速默认是底盘坐标系每轴 0.25 m/s，yaw 限速 0.4 rad/s；可用 `--max-base-velocity` 和 `--max-base-yaw-velocity` 调整。每轴限制不是合速度上限。黄色地面框标记底盘起点，黄色线是求解得到的底盘轨迹；相机固定，便于观察整体位移。

播放完成后窗口保持终点，按 **R** 回到初始姿态重播。直线轨迹推荐单次播放；`--loop` 会先尝试返回起点，长距离返回可能触发限速并产生跟踪误差。

```bash
# 直接生成并播放；可以改距离、时长。
bash scripts/run_mink_teleop.sh --robot t1 --with-base --demo forward \
  --forward-distance 1 --forward-duration 12

# 导出双手轨迹 JSON（包括初始关节姿态）。
bash scripts/run_mink_teleop.sh --robot t1 --demo forward \
  --write-demo teleop/trajectories/t1_forward_1m.json

# 完整求解并保存最终渲染图片及底盘运动统计。
MUJOCO_GL=egl bash scripts/run_mink_teleop.sh --robot t1 --with-base \
  --trajectory teleop/trajectories/t1_forward_1m.json --headless \
  --snapshot .tmp/mink_forward.png --stats .tmp/mink_forward_stats.json
```

**小半径螺旋线**

在前进 1 米的基础上，双手同步在垂直于前进方向的 YZ 平面绕圆，半径 2 厘米、3 圈、12 秒。双手姿态与间距不变，底盘仍参与 IK。底盘保持水平，竖直方向运动由手臂完成。

```bash
bash scripts/run_mink_teleop.sh --robot t1 --with-base \
  --trajectory teleop/trajectories/t1_helix_1m_r02_3turns.json

# 参数化生成并播放；距离、时长沿用 --forward-distance/--forward-duration。
bash scripts/run_mink_teleop.sh --robot t1 --with-base --demo helix \
  --helix-radius 0.02 --helix-turns 3 --forward-distance 1 --forward-duration 12
```

局部位移为 `[L*s, r*sin(2π*N*s), r*(1-cos(2π*N*s))]`，其中 `s=10u³−15u⁴+6u⁵`、`u=t/T`。这是等螺距螺旋线，起停速度为零。圆心相对原直线抬高 `r`，因此起点仍与原轨迹一致；整数圈数时终点也一致。默认横向范围为 ±2 厘米，高度比起点增加 0～4 厘米。这里的绕圆改变末端位置，末端自身姿态保持固定。

**启动**

在服务器的图形桌面终端运行：

```bash
cd astribot_simulation
bash scripts/run_mink_teleop.sh --robot t1 --loop
```

窗口中青色是左手轨迹/目标，橙色是右手轨迹/目标，绿色点是实际末端；目标处 RGB 线表示姿态坐标轴。鼠标操作沿用 MuJoCo viewer；空格暂停/继续，R 从初始姿态重播，关闭窗口退出。一次播放结束后窗口保持最后目标，`--loop` 则循环播放。

安装脚本使用仓库内的 `.tmp/mink-teleop-venv`。可先激活仿真 Conda 环境，以复用 MuJoCo 和 NumPy，再执行：

```bash
conda activate astribot_simulation
bash scripts/install_mink_teleop.sh
```

安装脚本在独立 venv 中固定 Mink 1.3.0 和 DAQP 0.11.0，兼容现有 Python 3.10。可通过 `PYTHON` 指定基础 Python，通过 `MINK_TELEOP_ENV` 指定 venv 目录。不需要 source ROS 或 `env.sh`。

**使用自己的轨迹**

先导出含完整初始关节姿态和双手位姿的可播放示例，再替换关键帧：

```bash
bash scripts/run_mink_teleop.sh --robot t1 --write-demo /tmp/my_hands.json
bash scripts/run_mink_teleop.sh --robot t1 --trajectory /tmp/my_hands.json
```

仓库内也提供 `teleop/trajectories/t1_dual_hand_demo.json` 和 S1 对应文件。

JSON 结构如下，示意坐标只说明格式，实际应从导出的对应机型示例开始：

```json
{
  "schema_version": 1,
  "robot": "t1",
  "frame": "world",
  "initial_joints": {
    "astribot_arm_left_joint_4": 1.1,
    "astribot_arm_right_joint_4": 1.1
  },
  "keyframes": [
    {"t": 0.0, "left": [-0.3, 0.3, 0.8, 0, 0, 0, 1], "right": [-0.3, -0.3, 0.8, 0, 0, 0, 1]},
    {"t": 2.0, "left": [-0.3, 0.32, 0.82, 0, 0, 0, 1], "right": [-0.3, -0.32, 0.82, 0, 0, 0, 1]}
  ]
}
```

- `t`：秒，从 0 开始且严格递增。至少两个关键帧，每帧都提供双手目标。
- 位姿：`[x,y,z,qx,qy,qz,qw]`，位置单位米；非零四元数自动归一化。
- `frame`：`world` 是 MuJoCo 世界系；`chassis` 是本次初始配置中 `chassis_base` body 的坐标系，底盘移动后轨迹坐标系仍锚定在起点。它不是未经校准的 VR 空间，也不自动等同 SDK 的底盘坐标原点。
- 关键帧之间位置线性插值，姿态使用最短弧 SLERP。
- `initial_joints` 可省略；未填写的关节采用模型默认值和预设的弯肘初始姿态。填写时用 MJCF 完整关节名，转动关节为 rad，滑动关节为 m。
- 目标 frame 是模型的 `arm_left_tool` / `arm_right_tool`。更换工具 TCP 时需要更换 site 或显式添加固定变换。

**播放和检查选项**

```bash
# 半速播放，2 秒平滑进入第一帧，关节限速 0.5 rad/s。
bash scripts/run_mink_teleop.sh --robot t1 --trajectory /tmp/my_hands.json \
  --speed 0.5 --lead-in 2 --max-velocity 0.5

# 完整离线求解，不创建窗口；统计文件包含双臂误差、求解时间、冻结自由度漂移。
bash scripts/run_mink_teleop.sh --robot t1 --headless --stats /tmp/mink_stats.json

# NVIDIA 服务器离屏图片；不需要 DISPLAY。
MUJOCO_GL=egl bash scripts/run_mink_teleop.sh --robot t1 --headless \
  --duration 6 --snapshot /tmp/mink_preview.png

# 轨迹解析和插值测试。
.tmp/mink-teleop-venv/bin/python -m unittest discover -s teleop/tests -v
```

默认 IK 50 Hz，速度限制 0.7 rad/s，进入第一目标的过渡时间 1 秒。`--duration` 限制播放的模拟秒数；`--headless --loop` 必须同时指定它。GUI 模式按墙钟节拍播放，机器过载时播放会变慢，不会跨帧跳过求解。终端每秒输出实际跟踪误差；不可达目标可能持续有误差，程序不会宣称轨迹已到达。QP 无解或非有限结果会停止程序。

主要代码：`trajectory.py` 管理输入和插值；`mink_player.py` 管理模型、IK、绘制与播放；`tests/test_trajectory.py` 验证格式、时序和四元数边界行为。

相对双手轨迹自动采集：见 [COLLECTION.md](COLLECTION.md)。


官方 SDK 的 simulation / real 遥操作采集见 [SDK_COLLECTION.md](SDK_COLLECTION.md)。
