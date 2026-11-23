# 两条相对 EEF 轨迹自动采集

左右手相对轨迹 → 初始 EEF/底盘坐标标定 → Mink 双臂和底盘 IK → MuJoCo 图像与状态 → XRoboToolkit DataLogger + HDF5 episode。

服务器已经配置完成。只需要给左右手各一份相对轨迹，不需要绝对 EEF 坐标、初始关节角或底盘轨迹。

## 最短运行方式

```bash
cd astribot_simulation
bash scripts/run_xrobotoolkit_collect.sh \
  --left teleop/trajectories/relative/helix_left.npy \
  --right teleop/trajectories/relative/helix_right.npy
```

默认运行 T1，开放底盘 X/Y/yaw，状态和 IK 为 50 Hz，三路 RGB 为 10 Hz、640×480，自动生成独立 episode 目录。运行结束后打印输出路径。默认离屏、尽快完成；`--realtime` 可按墙钟节拍运行。

Python 接口也只需要两个数组：

```python
import numpy as np
from teleop.collector import collect

# 12 秒向前 1 米：只有位移，无需任何绝对坐标。
u = np.linspace(0, 1, 601)
s = 10*u**3 - 15*u**4 + 6*u**5
left = np.column_stack([s, np.zeros_like(s), np.zeros_like(s)])
right = left.copy()
episode = collect(left, right)
print(episode)
```

在服务器使用 `.tmp/mink-teleop-venv/bin/python`；无桌面时在启动 Python 前设置 `MUJOCO_GL=egl`、`PYTHONNOUSERSITE=1`。脚本入口会自动设置。

## 相对轨迹的准确含义

- 默认输入 `N×3`：每行 `[dx, dy, dz]`，单位米。自身朝向保持初始值。
- 可选输入 `N×7`：每行 `[dx,dy,dz,qx,qy,qz,qw]`，四元数表示相对旋转；无旋转为 `[0,0,0,1]`，不是全零。
- 每一行是**相对初始位姿的累计偏移**，不是速度，也不是相对上一帧的增量。
- 平移和旋转轴都使用**初始底盘坐标系**。+X 向前，+Y 向左，+Z 向上。左右手各自以自己的初始 EEF 为原点。
- 锚点只读取一次。底盘移动后不会重新锚定，因此不会把输入反复累加到当前末端。
- 输入未给时间时默认 50 Hz，两边应有相同采样数；`--sample-hz` 可修改。
- 建议首帧为零位移、单位旋转。非零首帧会先通过限速 IK 接近初始目标，随后开始记录；锚点仍然是进入这段准备运动之前的 EEF。

具体映射为 `p = p_eef0 + R_base0 * delta_p`，`R = R_base0 * delta_R * R_base0.T * R_eef0`。相对旋转是绕初始底盘轴定义的，不是各自工具局部轴。

支持 NumPy `.npy` 和 JSON。JSON 可以是纯二维数组，也可以带时间：

```json
{"time_s": [0.0, 1.0, 2.0], "offsets": [[0,0,0], [0.1,0,0.01], [0.2,0,0]]}
```

左右手可分别给时间，但起点都必须为 0、时间严格增加、终点时刻一致。采集端会同步采样，位置线性插值、姿态最短弧 SLERP。末尾不足一个控制周期的部分也会记录。

## 实际复用的 XRoboToolkit 组件

官方仓库位于工作区旁的 `XRoboToolkit-Teleop-Sample-Python/`，固定版本 `79e5cb8a56e3455515ce1b476e993c764ec58739`。

- 实际调用 `xrobotoolkit_teleop.common.data_logger.DataLogger.add_entry/save/reset` 生成官方 PKL 日志。
- 实际调用 `xrobotoolkit_teleop.utils.image_utils.compress_image_to_jpg` 编码图像；MuJoCo RGB 会先转换为 OpenCV BGR，避免颜色互换。
- 采集适配层增加数组快照、每 250 帧分段写盘、写后校验和文件原子发布，限制缓存增长并检测上游写盘异常。
- HDF5、相对输入源、Mink 后端和质量检查是本项目新增的采集功能。

当前数据源是相对轨迹文件/数组。没有连接 XR 设备，也没有实例化官方硬件控制器。XRoboToolkit PC Service 与头显输入尚未接入这条采集入口。

## 每个 episode 的内容

```text
episode_.../
  metadata.json              # complete/failed/aborted、版本、参数、坐标约定、锚点、误差
  relative_input.json        # 原始相对输入和时间
  resolved_targets.json      # 自动换算的世界坐标目标，可供现有轨迹播放器重放
  model.mjb                  # 本次 MuJoCo 模型快照
  episode.h5                 # 同步状态、动作、图像、相机标定
  xrobotoolkit/*.pkl          # 官方 DataLogger 生成的分段日志
  videos/overview.mp4         # 外部观察相机
  videos/left_wrist_rgbd.mp4  # 左腕相机 RGB
  videos/right_wrist_rgbd.mp4 # 右腕相机 RGB
  preview_first.jpg
  preview_last.jpg
```

完整模型状态、14 个手臂关节、底盘位姿、双手实际/目标位姿、相对输入、速度、误差和时间戳均被记录。相机名中的 `rgbd` 来自原模型；当前仅采集 RGB，没有深度。

每次从与前进演示一致的预设初始姿态启动独立仿真，再读取两手位姿作为锚点。采集程序和相关模块也保存在 `provenance/`，元数据记录其哈希。较大的模型快照按内容哈希缓存在 `datasets/xrobotoolkit/model_cache/`，同一文件系统内通过硬链接复用；跨文件系统输出时复制。`model.mjb` 应保持只读使用。

`time_s` 是输入轨迹时间；`timestamp_unix_ns` 是实际采集的墙钟时间。离线采集可快于或慢于实时，两者不会混用。相机数据通过 `frame_index` 对应同一时刻的状态，并保存内参与相机在世界中的位姿：`T_world_camera_opengl` 将相机坐标转换到世界坐标，OpenGL 相机 +X 向右、+Y 向上、−Z 向前。

每一行的 `state/*` 和图像表示该时刻目标经过 IK 后的状态；`pre_state/qpos` 是积分前的状态。`action/eef_target_xyz_xyzw` 是输入目标，`action/joint_velocity` 是 Mink 输出，`action/qpos_target` 是积分得到的配置。当前运动学模式下，`qpos_target` 与记录的 `state/qpos` 相同。

EEF 使用 `xyz + xyzw`；底盘 `state/base_xyz_wxyz` 使用 MuJoCo 的 `xyz + wxyz`。元数据也记录了这些约定。

```python
import h5py
with h5py.File("episode.h5", "r") as f:
    time_s = f["time_s"][:]
    arm_joints = f["state/arm_qpos"][:]
    base = f["state/base_xyz_wxyz"][:]
    actual_eef = f["state/eef_xyz_xyzw"][:]          # [帧, 左/右, xyz+xyzw]
    target_eef = f["action/eef_target_xyz_xyzw"][:]
    camera = f["cameras/overview"]
    image_state_indices = camera["frame_index"][:]
    first_jpeg = camera["rgb_jpeg"][0].tobytes()
```

## 检查与参数

```bash
# 验证状态、时间、全部 JPEG、官方日志分段校验和及模型校验和。
PYTHONNOUSERSITE=1 .tmp/mink-teleop-venv/bin/python -m teleop.inspect_episode \
  datasets/xrobotoolkit/t1/episode_... --all-images

# 只收状态，关闭图像；仍会生成官方 PKL 和 HDF5。
bash scripts/run_xrobotoolkit_collect.sh --left left.npy --right right.npy --no-images

# 只用观察相机；自定义输出目录必须尚不存在。
bash scripts/run_xrobotoolkit_collect.sh --left left.npy --right right.npy \
  --cameras overview --output /tmp/my_new_episode
```

也支持 `--fixed-base`、`--no-video`、`--hz`、`--camera-hz`、`--robot s1`。状态频率必须是图像频率的整数倍。视频用于预览，精确采样时刻以 HDF5 中的时间戳为准。

默认跟踪误差超过 1 厘米或 0.05 rad 时停止并标记失败；`--max-position-error` 可调整位置门限。不可达首帧、求解失败、图像/写盘失败也不会被标成成功。中断标为 `aborted`，异常标为 `failed`，保留 `episode.partial.h5` 和已写日志；已存在的输出目录不会被覆盖。只把 `metadata.json` 中 `status=complete` 的 episode 当作完成的数据。

当前仍是 Mink + `mj_forward` 的运动学采集：底盘水平移动、车轮关节固定，没有轮地动力学、碰撞避免、力矩控制。质量检查表示运动学跟踪和记录完整性，不表示实机可执行。

## 重新安装与测试

```bash
bash scripts/install_mink_teleop.sh
bash scripts/install_xrobotoolkit_collect.sh
MUJOCO_GL=egl PYTHONNOUSERSITE=1 .tmp/mink-teleop-venv/bin/python \
  -m unittest discover -s teleop/tests -v
```

安装使用独立 `.tmp/mink-teleop-venv`。不会安装上游所有硬件控制依赖，也不会修改已有 XRoboToolkit 仓库的分支；可通过 `XROBOTTOOLKIT_ROOT` 指向单独的固定版本仓库。


官方 SDK 的 simulation / real 遥操作采集见 [SDK_COLLECTION.md](SDK_COLLECTION.md)。
