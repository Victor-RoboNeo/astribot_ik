# Astribot T1 + PICO 4 Ultra 企业版：遥操作与数采

MINK 和 PolicyIK 共用同一套 Pico 接入、官方仿真与数据采集流程。启动时用 `--ik-backend mink` 或 `--ik-backend policyik` 选择全身控制器。安装和切换概览见 [T1 全身遥操作](README_zh.md#t1-全身遥操作)。以下项目命令均在仿真仓库根目录运行。

日常操作以 **USB 有线连接**为例，使用 USB 时可关闭 Pico Wi-Fi。顺序是：**启动 PC Service → 建立 USB 转发 → 在头显开启 Controller / Send → 检查输入 → 启动仿真和采集 → 按 A 定零 → 按住对应侧 grip 跟随 → 按 Y 录制或保存**。首次使用按第 2–3 节安装，之后从第 4 节开始。

## 1. 控制链路：最终发给机器人什么？

```text
Pico 两个手柄 → XRoboToolkit PC Service → XrClient
    → 以机器人实测双手末端位姿为锚点，生成左右末端目标
    → MINK 或 PolicyIK 计算关节位置和速度
    → Astribot SDK 关节直发 → 官方仿真 / 驱动 → SDK 实测反馈
    ↘ 采集循环记录输入、目标、命令和反馈
```

两种控制器都通过 `teleop/sdk_backend.py` 调用同一个 SDK 3.1.3 接口：

```python
bot.set_joints_position(
    names, position,
    control_way="direct", use_wbc=False,
    add_default_torso=False, dt=dt,
)
```

全身模式的动作向量按左臂 7、右臂 7、躯干 4、底盘 3 排列，共 21 维；不控制头部或夹爪。底盘发送车体系累计位置目标，由官方驱动映射到车轮。它与 MuJoCo 世界坐标下的底盘位姿是不同的量。求解速度用于本地检查和录制。

- **MINK**：在仿真中同时启用 `--with-base --with-torso` 使用全身分配策略。水平末端运动由手臂和底盘完成；腰部仅升降，确认的共同转身保留完整角度。掌握动作分配与源码接口可看 [MINK.md](teleop/controllers/MINK/MINK.md)，模型支撑包络与受约束制动见 [BALANCE.md](teleop/controllers/MINK/BALANCE.md)。
- **PolicyIK**：在官方 T1 MuJoCo 仿真中运行双腕策略，自动启用腰与底盘，固定 30 Hz。它读取仿真物理反馈并检查候选命令，原理见 [PolicyIK 设计](teleop/controllers/PolicyIK/DESIGN.md)。

## 2. 安装 PC 端环境

机器人仿真、采集和 PC Service 应在同一台 Ubuntu 22.04 x86-64 主机运行。请先按 [T1 全身遥操作依赖](README_zh.md#t1-全身遥操作依赖)准备 ROS 2 Humble、Python 3.10 和共用的 `.venv`。SDK wheel 默认放在 `../astribot_sdk-v3.1.3-cp310-linux_x86_64/`，也可将实际目录传给 `install_sdk_collect.sh`。启动脚本自动使用仓库根目录的 `.venv`，无需手动激活。

使用 PolicyIK 时，在共用环境上运行 `bash scripts/install_policyik_teleop.sh`；已有安装可加 `--check` 核对环境和两份权重。

| 组件 | 本项目验证的版本 / 用途 |
|---|---|
| Astribot SDK / Link / Deps | 3.1.3 / 2.21.1 / 1.4.0，关节命令和反馈 |
| MINK / DAQP | 1.3.0 / 0.11.0，差分 IK |
| PolicyIK 推理 | PyTorch 2.6.0，运行已发布的双腕整机权重 |
| XRoboToolkit Python binding | `xrobotoolkit-sdk==1.1.0`，读取 PC Service |
| XRoboToolkit Python 示例 | 固定提交 `79e5cb8a56e3455515ce1b476e993c764ec58739`，复用 XrClient、DataLogger |
| PC Service | v1.0.0，Ubuntu 22.04 amd64 包 |
| Pico APK | `XRoboToolkit-PICO-1.1.1.apk` |

SDK wheel 的 NumPy 版本声明及本项目验证范围见 [SDK 环境说明](teleop/SDK_COLLECTION.md#环境)。

### 安装 XRoboToolkit PC Service

Python binding 不能代替 PC Service。PC Service 要安装在**运行 collect 的同一台 PC**。
以下固定下载官方 Ubuntu 22.04 amd64 包并校验 SHA-256：

```bash
sudo apt update
sudo apt install -y curl adb
mkdir -p "$HOME/Downloads/xrobotoolkit"
cd "$HOME/Downloads/xrobotoolkit"
curl -fL --retry 3 -o XRoboToolkit_PC_Service_1.0.0_ubuntu_22.04_amd64.deb \
  https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases/download/v1.0.0/XRoboToolkit_PC_Service_1.0.0_ubuntu_22.04_amd64.deb
echo '61961067eb4b41f81ed7cae35f4690dbb0ddfefb329a12b24e0b90ebc46ada91  XRoboToolkit_PC_Service_1.0.0_ubuntu_22.04_amd64.deb' | sha256sum -c -
sudo apt install ./XRoboToolkit_PC_Service_1.0.0_ubuntu_22.04_amd64.deb
```

若更换到 Ubuntu 24.04 或 ARM 机器，在官方 Release 选择对应包，不能沿用上述文件。
每台 PC 只启动一个服务进程。首次启动和日常启动均使用：

```bash
bash /opt/apps/roboticsservice/runService.sh
pgrep -af '[R]oboticsServiceProcess'
ss -ltnp | grep -E ':(60061|63901)\b'
```

官方 `runService.sh` 会在后台启动进程，脚本返回不等于服务失败。
在服务器桌面终端启动最方便；Qt 显示环境报错时先使用有桌面的终端。
该指南不要求运行官方机器人 teleop 示例，它的机器人控制流程不会被本项目调用。

## 3. 安装、配置 PICO 4 Ultra 企业版

### 3.1 开启开发者模式和 USB 调试

1. 给头显和两个手柄充电，在系统中完成手柄配对及空间追踪设置。
2. 按 PICO 官方步骤进入 **设置 → 通用 → 关于**，连续点击 **软件版本**，直到左侧出现
   **开发者 / Developer**；进入后打开 **USB Debug / USB 调试**。
   企业固件的中文菜单可能不同；若企业管理策略禁用了调试或应用安装，由设备管理员开放。
3. 用支持数据传输的 USB 线将头显接到安装 APK 的电脑；在头显中允许该电脑的 USB 调试。
4. 在**实际插着 USB 的电脑**运行 `adb devices -l`。状态应为 `device`；
   `unauthorized` 表示需要在头显中确认授权。SSH 不会把本地 USB 自动转发给服务器。

ADB 用于安装、诊断，也可通过第 3.3 节的反向端口转发传输实时手柄数据。
若 USB 插在 Mac，可用 Android 官方 Platform Tools 的 `adb` 安装相同 APK，
PC Service 和 collect 仍运行在 Linux 服务器。

### 3.2 安装官方 APK

以下命令在插着头显 USB 的 Linux PC 执行；若用 Mac，下载同一文件并用
`shasum -a 256 XRoboToolkit-PICO-1.1.1.apk` 对照下面的 SHA-256。

```bash
mkdir -p "$HOME/Downloads/xrobotoolkit"
cd "$HOME/Downloads/xrobotoolkit"
curl -fL --retry 3 -o XRoboToolkit-PICO-1.1.1.apk \
  https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/releases/download/v1.1.1/XRoboToolkit-PICO-1.1.1.apk
echo '6b2bb282405673d24abcb1980e3478b8f1052e90f7207b1f24cc56a59f8d8261  XRoboToolkit-PICO-1.1.1.apk' | sha256sum -c -
adb devices -l
adb install -r -g XRoboToolkit-PICO-1.1.1.apk
```

显示 `Success` 后，在头显应用库中打开 **XRoboToolkit**。
连接多台 Android 设备时，用 `adb -s <设备序列号> install ...` 指定头显。
若报签名冲突，先核对已安装版本及其数据；不要直接卸载覆盖企业设备上的其他应用。

这里固定使用 PICO 1.1.1 包。官方 Release 页另有面向 Swan 的包，不应仅按发布时间选它。
本任务读取实体手柄位姿和按键，不需要 PICO VST 相机访问授权；未来读取头显相机时，
需要另行处理官方企业相机权限。当前也没有把仿真画面串流回头显，画面在 PC 上看。

### 3.3 USB 有线连接（当前部署，不需要头显 Wi-Fi）

头显直接用 USB 数据线接到运行 PC Service 和 collect 的服务器。
这条线既提供 ADB，也通过 `adb reverse` 转发手柄 TCP 数据，不要求出现 USB 以太网网卡。
如果线插在 Mac 上，转发目标会是 Mac；本部署应直接插到 Linux 服务器。

先启动 PC Service，再执行：

```bash
bash scripts/connect_pico_usb.sh
```

等价命令为 `adb reverse tcp:63901 tcp:63901`。用 `adb reverse --list` 查看，
应包含 `UsbFfs tcp:63901 tcp:63901`；多个 ADB 设备时给脚本传头显序列号。
插拔 USB 或重启设备后需要重新运行脚本。

头显内的操作：

1. 打开 XRoboToolkit，选择 **Network → Enter**，输入 **`127.0.0.1`** 并连接。
   USB 下的自动局域网发现可能为空，手动输入即可；不输入服务器 Wi-Fi 地址。
2. 连接成功后确认 **WORKING**。
3. 打开 **Controller** 和 **Data & Control → Send**。
4. 关闭 **Switch w/ A Button**；松开 A/B/X/Y，再运行第 4 节的输入检查。

USB 数据路径：头显 `127.0.0.1:63901` → ADB USB → PC `127.0.0.1:63901`（Service），
Python binding 再连接本机 `127.0.0.1:60061`。USB 映射建立与 TCP 连通不代表已收到
手柄位姿，仍需通过 `check_xr_input.sh` 验证。取消本项目映射可执行
`adb reverse --remove tcp:63901`；不要删除其他项目的所有映射。

### 3.4 局域网连接（可选，和 USB 方式二选一）

1. PICO 和服务器使用可互通的局域网。建议 PC 有线接路由器，PICO 接同一局域网 Wi-Fi；
   避免访客 Wi-Fi 的客户端隔离。服务器用 `ip -br -4 addr` 查看网卡地址。
2. **先启动 PC Service，再打开头显上的 XRoboToolkit。** 自动发现窗口中选择服务器 IP；
   没发现时通过 **Network → Enter** 手动输入运行服务的 PC 地址。
   填写 PICO 能直接访问的 PC Service 网卡地址。局域网方式不使用 `127.0.0.1`；第 3.3 节的 USB 转发方式则填写 `127.0.0.1`。
3. 连接成功后，主面板状态应为 **WORKING**。
4. 在 Tracking 中打开 **Controller**，打开 **Data & Control → Send**。
   本项目使用两个实体手柄；Hand 裸手追踪、Body 和 Motion Tracker 可关闭，Head 可选。
5. 关闭 **Switch w/ A Button**，避免按 A 后暂停发送。暂停跟随机器人使用 B，
   不要用 Send 开关暂停；Send 关闭会触发本采集器的输入超时退出。

头显的 **Data Collection → Record** 保存头显本地数据，不控制本项目的 episode。
本项目数据由后面的 `run_sdk_collect.sh` 采集。

这条链路有两段：PICO → PC Service（v1.1.1 客户端使用 TCP 63901），
Python binding → 本机 PC Service（127.0.0.1:60061）。头显界面填写的是 PC IP，
不填写 Python 的本机端口。若有防火墙，按局域网策略允许头显访问服务；
自动发现受限时优先手工输入 IP，无须关闭整个防火墙。

## 4. 先检查 XR 输入，再启动机器人控制

此命令只连接 XRoboToolkit，不创建 Astribot 对象、不申请控制权，也不需要启动仿真。
松开 A/B/X/Y 后执行：

```bash
bash scripts/check_xr_input.sh --wait 30 --duration 60
```

看到 `XR READY` 后，分别移动左右手柄，观察 `xyz` / `mapped_delta`；按两侧 grip 和
trigger 时，各自数值应从接近 0 变化到接近 1。`stamp` 应持续更新。
显示的 `updates~...Hz` 是本检查器观察到的新包频率，不是网络延迟或头显硬件采样率。
Ctrl-C 结束检查；B 只重置映射，不退出检查器。结束检查器后再开 collect。

### 坐标方向与首次校准

默认采用上游示例的轴映射：XR `-Z → 机器人 +X 前`，XR `-X → +Y 左`，
XR `+Y → +Z 上`。操作员在启动 XR 应用时面向希望对应机器人前方的方向。
在检查器中每次只沿一个方向小幅移动：向前时 `mapped_delta[0]` 增加、
向左时 `[1]` 增加、向上时 `[2]` 增加。应用重置空间原点或更换朝向后重新检查。

自定义旋转可同时传给检查器和 collect，9 个数为按行排列的旋转矩阵：

```bash
bash scripts/check_xr_input.sh --xr-rotation 0 0 -1 -1 0 0 0 1 0
```

手柄的绝对位置不必对准机器人双手。按 A 时确认双手相对零点；每侧内侧 grip 到达 0.5 后独立跟随。全身模式下，松开某侧时锁存该帧的实测末端位姿，经手臂补偿后保持在世界坐标中。双臂 MINK 则让松开的一侧沿用上次关节指令。重新按住 grip 会从当前手柄位置和实测末端接续。

`--scale 0.5` 将手柄平移 10 cm 映射为末端目标平移 5 cm，只缩放平移。前侧 trigger 只记录数值。

## 5. 打开 simulation

在服务器桌面打开终端 1：

```bash
ASTRIBOT_COLLECT_SIM_DOMAIN=87 ASTRIBOT_MUJOCO_PASSIVE=1 bash scripts/run_sdk_simulation.sh
```

应看到官方 MuJoCo 物理仿真窗口。这里使用官方 `AstribotEnvsFactory` 和 SDK ROS 接口，
为本采集流程单独设置底盘参数，不修改原始仿真配置文件。
仿真和下面的 collector 默认都运行在 **ROS_DOMAIN_ID=87**，只在本机通信。
同一 domain 只运行一个 Astribot 仿真和一个发送命令的 collector。

启动默认使用**官方 SDK T1 Home**，从已安装 SDK 的
`robot_config/astribot_t1_v3/profile/robot_profile.yaml` 读取，而不是全零关节姿态。
当前 SDK 3.1.3 的 Home（关节角单位 rad，按 joint_1 起排列）：

| 部位 | Home 关节角 |
|---|---|
| 躯干 | `[0.26, -0.52, 0.26, 0]` |
| 左臂 | `[0.133, -0.566, -1.523, 1.822, -0.556, -0.084, 0.113]` |
| 右臂 | `[-0.133, -0.566, 1.523, 1.822, 0.556, -0.084, -0.113]` |
| 头部 / 夹爪 | 全零 |

该设置同时初始化仿真关节位置和 PD 保持目标，不向真机发送回 Home 命令。
姿态来源、SDK 版本、文件校验和与关节角写入 `.tmp/sdk_simulation_profile.json`，
采集会话会保留这个启动配置。查看解析后的姿态而不启动仿真：

```bash
bash scripts/run_sdk_simulation.sh --print-profile
```

PolicyIK 要求默认的 SDK Home 启动配置和配套底盘参数。如果仿真已移动到其它姿态，切换到 PolicyIK 前先重新启动到 SDK Home。`--initial-pose model-zero` 仅用于需要观察全零姿态的场合。

两个终端默认使用仿真 ROS 域 `87`。需要并行运行时，同时选一个空闲 ROS 域并匹配 `--state-dir` / `--sim-state-dir`，见 [SDK 数采指南](teleop/SDK_COLLECTION.md#官方仿真)。

**要观察这个脚本打开的窗口。** `run_mink_teleop.sh` / `astribot_teleop.py` 打开的是
独立运动学播放器，不会接收 SDK collect 的动作。两个窗口的 MuJoCo 标题可能相同，
不要靠标题判断；启动本脚本时确认哪个窗口是新出现的。

有图形界面时，建议在图形会话的终端中启动仿真。若从 SSH 启动 GUI，使用运行桌面会话的账号，以及该会话实际的 `DISPLAY` 和 `XAUTHORITY` 值。只需要物理仿真时，可用 `bash scripts/run_sdk_simulation.sh --headless`。

## 6. 开始遥操作并自动采集

确认输入检查通过、仿真已启动后，在终端 2 运行。切换时先退出当前采集，再改 `IK_BACKEND` 重跑同一条命令。

```bash
IK_BACKEND=mink  # 或 policyik
ASTRIBOT_COLLECT_SIM_DOMAIN=87 bash scripts/run_sdk_collect.sh simulation \
  --ik-backend "$IK_BACKEND" --source xr --with-base --with-torso \
  --hz 30 --scale 0.5 --xr-startup-timeout 3600 --execute --viewer
```

这里使用默认 ROS 域；如仿真用了其它域和状态目录，采集端也要匹配。各后端默认配置及 `--controller-config` 写法见 [控制器配置](README_zh.md#控制器配置)。

首次可省略 `--execute` 预览：仍可求 IK、录制候选动作，机器人不会收到控制命令。`--viewer` 打开独立的 SDK 实测反馈窗口；若已有官方物理仿真窗口，可以省略它以减少渲染开销。想先在仿真只试双臂时，改用 `bash scripts/run_mink_arms.sh simulation`；仿真中需要动作时再加 `--execute`。

采集器等到双手位姿有效、输入时间戳在更新且 A/B/X/Y 都已松开，才会在执行模式申请控制权。默认启动等待 15 秒，上面的命令改为 3600 秒；运行中 XR 超时默认仍为 0.25 秒。准备完成后先按 A，再握对应侧 grip。

| 操作 | 行为 |
|---|---|
| 右手 A | 确认零点，允许握 grip 跟随 |
| 左右内侧 grip | 各自按住跟随；松开时，双臂 MINK 保持该侧关节指令，全身模式保持该侧世界系末端目标 |
| 双侧都松开 | 双臂 MINK 保持最后一次关节指令；全身 MINK 可继续剩余身体补偿；PolicyIK 制动保持 |
| 右手 B | 停止跟随，清除零点。全身 MINK 制动后让双臂和腰部回 SDK Home；双臂 MINK 仅让双臂回 Home，回位结束后停发关节指令并锁定遥操作；PolicyIK 制动保持。恢复跟随前按 A 重新标定，有回位时须等回位结束 |
| 左手 Y | 第一次按开始录制，再按结束并保存当前片段 |
| 左手 X | 废弃当前录制片段，已保存片段保留 |
| 前侧 trigger / 摇杆 | trigger 只记录，摇杆未接入独立底盘控制 |
| Ctrl+C、反馈窗口 Q 或关闭 | 结束当前会话，执行模式会尝试制动或保持并释放控制权 |

先用几厘米的缓慢运动检查前、左、上和旋转方向。可以在 [MINK 动作分配规则](teleop/controllers/MINK/COORDINATED.md) 和 [PolicyIK 原理](teleop/controllers/PolicyIK/DESIGN.md) 查看各自何时使用底盘、腰部以及对应保护。

按键在按下时触发，长按不重复；同时按 A+B 时 B 优先，同时按 X+Y 时 X 优先。B 不会保存或废弃录制，Y/X 不改变操控状态。若 B 后 A 一直按住，需松开后再按。保持头显 **Switch w/ A Button** 关闭，以免 A 暂停输入数据。

结束时先按 B，正在录制时按 Y 保存或按 X 废弃，再 Ctrl+C 或关闭反馈窗口退出会话。没有按 Y 保存的片段进入 `interrupted/`，标记为 `aborted`。

## 7. 数据在哪里，如何检查

```text
datasets/xrobotoolkit/sdk_simulation/session_*/
  metadata.json       会话参数、控制权、状态和片段索引
  events.jsonl        A/B/X/Y 事件与定零编号
  model.mjb           会话模型快照
  provenance/         会话代码副本
  episodes/episode_*/ # 只有按 Y 完成保存的片段进入这里
    metadata.json
    episode.h5        输入、目标、动作、实测反馈与时间戳
    xrobotoolkit/*.pkl
    model.mjb         共享硬链接
    provenance/
  discarded/          按 X 废弃的片段，排除在已保存数据集外
  interrupted/        退出时尚未按 Y 保存的片段
  .recording/         尚未完成保存的临时目录
```

未按 Y 时不写动作/状态 episode，仅保留会话配置与按钮事件。再次按 Y 后由后台完成落盘，
终端输出 `RECORDING complete: ...` 才表示保存完成；`recording=OFF` 表示已请求停止录制。
X 废弃片段移入 `discarded/` 保留恢复可能，不进入 `episodes/`。
每段的时间从第一次 Y 开始计为 0，另存会话时间与帧号。
终端会打印实际保存目录，将其替换到以下命令：

```bash
PYTHONNOUSERSITE=1 .venv/bin/python \
  -m teleop.inspect_sdk_episode datasets/xrobotoolkit/sdk_simulation/session_实际目录名/episodes/episode_实际目录名
```

`action/sdk_position` 是所选控制器给出的 SDK 目标；`state/sdk_position` 是 SDK 实测状态。`metadata.json` 保存所选后端及配置来源。
`action/submitted=true` 表示已调用下发接口，不代表驱动确认到达。
`state[t]` 在 `action[t]` 之前读取，通常用下一帧反馈看执行结果。
当前 SDK 采集入口**不包含相机图像**，PICO 的本地 Record 也不会自动进入这个数据集。
完整字段与相对轨迹文件格式分别见 [SDK_COLLECTION](teleop/SDK_COLLECTION.md)
和 [COLLECTION](teleop/controllers/MINK/COLLECTION.md)。

## 8. 切换实机

用同一个 MINK 双臂入口切换环境。它使用 Pico 输入、直接末端跟踪，控制范围固定为左右臂。全身 MINK 和 PolicyIK 仿真仍用上面的原入口。

```bash
bash scripts/run_mink_arms.sh simulation --execute  # 先启动配套的官方仿真
bash scripts/run_mink_arms.sh real                   # 获得现场同意后做真机预览；仅接收反馈
```

省略 `--execute` 不申请控制权、不下发关节命令。默认平移倍率 `--scale 0.5`，可加 `--viewer`。按 A 定零，各手 grip 独立跟随。松开时该臂保持上次关节指令；握住时，末端目标在 **1 mm、0.5°** 范围内也保持（见 [双臂保持](teleop/controllers/MINK/MINK.md#1-当前-mink-逻辑)）。B 停止跟随后只让左右臂平滑回 SDK Home，回位中或已到位时再按 B 不会重新起步；再次跟随要重按 A。Y 开始或保存录制，X 丢弃当前录制。

实机必须有官方驱动、正确机型/工具模型、SDK 连接及可订阅的
`/<part>/joint_space_states` ROS 2 状态。默认实机 domain 25，仿真 domain 87。
`--ip` 只配置 SDK 连接，不会自动解决 ROS 发现；目前不支持只有远程 SDK、没有 ROS
状态 topic 的实机部署。启动器不自动上电、激活驱动或回零。

现场批准试动，并确认模型/TCP、急停和可用活动范围后，给双臂入口加 `--execute`，才申请左右臂控制权并下发关节位置。两种环境都使用 `guarded`，默认肩肘速度上限 `--max-arm-velocity 0.5`，腕部 j5/j6/j7 为 `--max-wrist-velocity 1.5`（rad/s）。每帧以上一条接受的关节解为起点，并共同约束关节变化、速度、加速度和 jerk；实际速度仍受反馈领先界与制动约束。
实机启动会在申请控制权前比对 SDK 和 MuJoCo FK，不一致时停止。
本项目的 Python 超时/保持不是独立硬件急停；目前没有逐手柄追踪置信度接口，
XR 超时检查使用公开 binding 的整包时间戳，不能证明每个手柄仍在独立有效追踪。

**官方 SDK 仿真链路已验证，实机未执行动作。** 此前已在 USB 模式收到实体 Pico 的双手位姿和 grip/trigger 输入。脚本轨迹、录制与双后端的验证结果见 [SDK 数采指南](teleop/SDK_COLLECTION.md#本机验证结果)。

## 9. 常见问题

| 现象 | 检查方法 |
|---|---|
| `adb devices` 没设备 / unauthorized | 在插 USB 的电脑检查数据线，戴上头显允许 USB 调试；多设备时加 `-s` |
| APK 装好了找不到 | 在头显应用库检查已安装/未知来源应用；企业设备检查应用安装策略 |
| `No entitlement info` | 按官方客户端 FAQ，让头显连接可访问公网的网络后重启应用；仍失败保留日志排查 |
| PICO 没发现 PC | 服务先启动；确认 LAN IP、同网互通，Network → Enter 手工输入 IP |
| USB 有线、Wi-Fi 关闭时没发现 PC | 运行 `connect_pico_usb.sh`，头显手工连接 `127.0.0.1`；不依赖局域网发现 |
| 拔插 USB 后停止收到数据 | 重新建立 reverse，再在头显连接；采集器输入超时后需要重开会话 |
| WORKING 但没有 `XR READY` | 开启 Controller 和 Send，唤醒两个实体手柄、松开 A/B/X/Y；仅 Head 数据不够 |
| Python 提示连接 127.0.0.1:60061 失败 | 服务必须在 collect 同机运行，检查 `pgrep` 和 `ss`；不是把头显 IP 改成 localhost |
| 输入超时 | 先运行独立检查器；保持 Send 开，关闭 Switch w/ A Button；USB 模式检查 reverse、数据线与头显休眠 |
| 仿真不动 | 命令有无 `--execute`、是否按 A 定零并按住对应 grip 进入 FOLLOW、是否观察了旧离线播放器、ROS domain 是否一致 |
| MINK 双臂动得少，底盘在走 | 确认启动打印 `Motion profile=coordinated`；核对共同运动、速度及臂展触发条件 |
| PolicyIK 启动失败，提示 profile 或 Home 不符 | 用 `run_sdk_simulation.sh` 的默认 SDK Home 和底盘参数重新启动，检查仿真域与 `--sim-state-dir` |
| 方向不对 | 停止 collector，独立检查器核验三轴、重设 XR 朝向或提供一致的 `--xr-rotation` |
| `EEF target too far` | 仅旧 `guarded` 策略存在；当前仿真 `urdf` 策略已移除此退出阈值 |
| `feedback outside MuJoCo model limits` | 仅 `guarded` 策略按 0.001 rad 阈值退出；当前仿真 `urdf` 策略保留实测越界反馈，并从 URDF 范围内继续求解 |
| SDK 反馈缺失 | 确认启动的是配套 `run_sdk_simulation.sh`；两端 domain 相同，不能靠延长 XR 等待解决 ROS 问题 |
| GLFW / GLAD 错误 | 用本项目 `--viewer` 的独立进程；检查服务器 DISPLAY，避免自行把 SDK 与 viewer 合到同一进程 |
| 想看头显内机器人画面 | 当前只接入手柄输入与 PC 渲染；VR 视频回传和相机采集是尚未接入的链路 |

## 10. 官方参考和实现入口

官方资料于 2026-11-05 核对。安装指南固定版本，升级时重新验证 PC Service、APK 与 binding 组合。

- [XRoboToolkit 官方快速开始](https://github.com/XR-Robotics/.github/blob/main/profile/README.md)
- [PICO 官方开发者模式 / USB Debug 步骤](https://developer.picoxr.com/ja/document/unreal/test-and-build/)
- [Android 官方 ADB / Platform Tools](https://developer.android.com/tools/adb)
- [ADB reverse 官方命令说明](https://android.googlesource.com/platform/packages/modules/adb/+/HEAD/docs/user/adb.1.md)
- [PC Service v1.0.0 安装包](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases/tag/v1.0.0)
- [PICO 客户端 v1.1.1 安装包](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/releases/tag/v1.1.1)
- [v1.1.1 客户端界面、连接和相机权限说明](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/blob/v1.1.1/README.md)
- [v1.1.1 TCP 连接端口源码](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/blob/v1.1.1/Assets/Scripts/Network/TcpHandler.cs)
- [官方 Python binding](https://github.com/XR-Robotics/XRoboToolkit-PC-Service-Pybind)

项目入口：`scripts/connect_pico_usb.sh` 建立 USB 通道，`scripts/check_xr_input.sh` 检查输入，`scripts/run_sdk_simulation.sh` 启动仿真，
`scripts/run_sdk_collect.sh` 运行采集。共享实现和两个控制器的源码入口见 [teleop/README.md](teleop/README.md)。
