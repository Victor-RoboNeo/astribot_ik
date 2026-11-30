# Astribot 遥操作与数采

每个控制器放在 `controllers/` 下的独立目录。当前有 [MINK](controllers/MINK/MINK.md) 和 [PolicyIK](controllers/PolicyIK/README.md)，各自管理求解、SDK 反馈适配与配置。

| 公共部分 | 用途 |
| --- | --- |
| [`sdk_inputs.py`](sdk_inputs.py) 和 [`trajectories/`](trajectories/) | 将 XR 输入或测试轨迹转成左右手目标，管理定零和逐手 grip。 |
| [`sdk_backend.py`](sdk_backend.py) | 读取 SDK 反馈，发送按部件分组的目标位置，并检查求解速度。 |
| [`sdk_collect.py`](sdk_collect.py) 和 [`sdk_recording.py`](sdk_recording.py) | 选择 SDK 控制器、执行反馈循环，按 Y / X 管理录制。 |
| [`collector.py`](collector.py) | 独立轨迹回放和离线渲染数采，当前使用 MINK。 |
| [`sdk_simulation.py`](sdk_simulation.py) 和 [`simulation_state.py`](simulation_state.py) | 启动官方 T1 MuJoCo 仿真，提供物理状态快照。 |
| [`xr_probe.py`](xr_probe.py) | 在启动遥操作前独立检查 Pico 输入。 |

SDK 仿真、遥操作和数采脚本共用仓库根目录的 `.venv`，脚本会自动选择它。需要手动调用 Python 时，运行 `source .venv/bin/activate`。

SDK 遥操作使用 `scripts/run_sdk_collect.sh`。`--ik-backend mink` 选择 MINK，`--ik-backend policyik` 选择 T1 仿真的 PolicyIK 整机控制器，两者共用输入、SDK 下发、反馈和录制，默认读取各自的 JSON；用 `--controller-config` 可指定其它配置。`MODULE:FACTORY` 只替换 MINK 流程中产生候选速度的求解器；更换整个 SDK 控制器的选择点在 `teleop/sdk_collect.py:219`，两种实现都提供 `update()` / `solve()`。

安装和切换见 [T1 全身遥操作](../README_zh.md#t1-全身遥操作)，Pico 接入见 [README_TELEOP.md](../README_TELEOP.md)，SDK 采集见 [SDK_COLLECTION.md](SDK_COLLECTION.md)。从仓库根目录执行 `.venv/bin/python -m unittest discover -s teleop -t . -v`，会同时运行公共测试和控制器测试。
