# T1 PolicyIK：安装、数据与训练

本页复现 **双臂 → 腰和双臂 → 底盘、腰和双臂 → 仅双腕独立验收**。训练使用 Linux 上的 NVIDIA GPU 和 MuJoCo Warp；运行模型用 [SDK teleop](DEPLOYMENT.md)，两套环境分开安装。发布版使用完整的 T1 自由底盘模型，从 SDK Home 初始化，物理 210 Hz、策略 30 Hz，每个策略周期推进 7 个物理子步。

完整训练依赖单独提供的训练归档及模型 wheel。训练记录在归档的 `experiments/dual_arm_waist_fresh_20261122/`，下文读取各次正式运行的 `code/` 快照，新输出另存。只使用随仓库提供的发布权重做仿真遥操作时，按 [PolicyIK 安装](README.md#安装)配置即可。

## 1. 配置训练环境

准备与发布版对应的训练源码归档、T1 模型 wheel 和 Warp CUDA 12 wheel。下方默认将归档放在 `$HOME/policyik-training-archive`，将两个 wheel 放在 `$HOME/policyik-assets`；已有文件可通过环境变量指定其目录。训练工作目录与归档可以分开。

在仿真仓库根目录打开 Bash，配置路径和 GPU。若示例已复制到其他位置，可先设置 `PIK_EXAMPLES`，并保留示例父目录下的 `chassis_chunk.py` 和 `checkpoint_bundle.py`。

```bash
set -euo pipefail
export PIK_ROOT="${PIK_ROOT:-$HOME/policyik-t1}"
export PIK_ARCHIVE_ROOT="${PIK_ARCHIVE_ROOT:-$HOME/policyik-training-archive}"
export PIK_ASSETS="${PIK_ASSETS:-$HOME/policyik-assets}"
export PIK_EXAMPLES="${PIK_EXAMPLES:-$PWD/teleop/controllers/PolicyIK/examples}"
export PIK_PY="${PIK_PY:-$PIK_ROOT/.venv-policyik/bin/python}"
export PIK_DEVICE="${PIK_DEVICE:-cuda:0}"
mkdir -p "$PIK_ROOT"
nvidia-smi --query-gpu=index,name,memory.free --format=csv
test -r "$PIK_EXAMPLES/training_data.py"
test -r "$(dirname "$PIK_EXAMPLES")/checkpoint_bundle.py"
```

使用支持 CUDA 12.x 的 NVIDIA 驱动。验证过的训练依赖为 Python 3.12.14、Torch `2.14.1+cu126`、NumPy `2.5.4`、MuJoCo / MuJoCo Warp `3.16.0`、Warp `1.18.0+cu12`、SciPy `1.18.1`。已有对应解释器时，设置 `PIK_PY` 指向它并跳过下方安装。首次安装以 Ubuntu 24.04 x86-64 为例：

```bash
sudo apt-get update
sudo apt-get install -y python3.12 python3.12-venv libgl1 libegl1 libglfw3
export PIK_WARP_WHEEL="${PIK_WARP_WHEEL:-$PIK_ASSETS/warp_lang-1.18.0+cu12-py3-none-manylinux_2_28_x86_64.whl}"
test -r "$PIK_WARP_WHEEL"
python3.12 -m venv "$PIK_ROOT/.venv-policyik"
export PIK_PY="$PIK_ROOT/.venv-policyik/bin/python"
"$PIK_PY" -m pip install --index-url https://download.pytorch.org/whl/cu126 'torch==2.14.1+cu126'
"$PIK_PY" -m pip install 'numpy==2.5.4' 'mujoco==3.16.0' 'mujoco-warp==3.16.0' \
  'scipy==1.18.1' "$PIK_WARP_WHEEL"
"$PIK_PY" -m pip check
```

已有完整训练目录时，将 `PIK_ROOT` 指向它并跳过下面的复制。要在新目录复现训练，则从归档复制训练辅助模块和五组 `code/` 快照。将原始模型配置存为 `source-experiment.json`，供第 2 节的模型导入使用：

```bash
test -r "$PIK_ARCHIVE_ROOT/configs/experiment.json"
(
  cd "$PIK_ARCHIVE_ROOT"
  tar -cf - policyik_parts \
    experiments/composition_z_probe_20261116_001/full_training_002/synchronous_flashsac_001/graph_native.py \
    experiments/dual_arm_waist_fresh_20261122/{dual_arm_001,waist_arms_001,waist_arms_002_braking,base_waist_arms_002,wrist_only_confirmation_001}/code
) | tar -xf - -C "$PIK_ROOT"
cp -p "$PIK_ARCHIVE_ROOT/configs/experiment.json" "$PIK_ROOT/source-experiment.json"
```

从零训练不需要旧权重。若要用随附的发布权重复现第 3 节的闭环采样，可设置：

```bash
export PIK_SAMPLE_CKPT="${PIK_SAMPLE_CKPT:-$(dirname "$PIK_EXAMPLES")/checkpoints/policy_checkpoint.pt}"
test -r "$PIK_SAMPLE_CKPT"
```

第 4 节仅复跑第 3 阶段或使用 `--smoke` 时，需要保留归档中的完整腰部父运行；顺序完成双臂和腰部训练后可使用本次结果。

训练的 `mujoco` 与 `mujoco-warp` 必须匹配：用 SDK 运行环境的 MuJoCo 3.17 搭配 Warp 3.16 会在加载模型时出现数组尺寸错误。

两种安装方式接下来都执行：

```bash
export PIK_SNAP="$PIK_ROOT/experiments/dual_arm_waist_fresh_20261122"
export PIK_GRAPH="$PIK_ROOT/experiments/composition_z_probe_20261116_001"
export PYTHONPATH="$PIK_GRAPH/full_training_002/synchronous_flashsac_001:$PIK_GRAPH/runtime_deps:$PIK_ROOT/.runtime/deps:$PIK_ROOT${PYTHONPATH:+:$PYTHONPATH}"
if [ -n "${PIK_RUNTIME:-}" ] && [ -d "$PIK_RUNTIME/system-libs/usr/lib/x86_64-linux-gnu" ]; then
  export LD_LIBRARY_PATH="$PIK_RUNTIME/system-libs/usr/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
export PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2 MKL_NUM_THREADS=2
mkdir -p "$PIK_ROOT/reproductions"
export PIK_RUN="$(mktemp -d "$PIK_ROOT/reproductions/policyik.XXXXXX")"
printf '本次运行目录：%s\n' "$PIK_RUN"
"$PIK_PY" - <<'PY'
import os
from importlib.metadata import version
import torch, mujoco, mujoco_warp, warp
from policyik_parts.warp_audit import WarpAuditor
from graph_native import enable_graph
name = os.environ['PIK_DEVICE']
assert torch.cuda.is_available()
assert version("mujoco") == version("mujoco-warp") == "3.16.0"
print('GPU:', torch.cuda.get_device_name(torch.device(name)))
print('MuJoCo:', mujoco.__version__, 'Torch:', torch.__version__)
PY
```

## 2. 导入完整模型

若训练目录中已有 `assets/full/scene.xml`、`assets/full/meshes/`、`assets/full/joint_limits.urdf` 和 `configs/experiment.json`，可直接进入第 3 节。重建或迁移时，运行 [模型导入示例](examples/training_data.py)：从原 wheel 提取完整模型和网格，校验 XML、SDK Home、自由底盘和双臂关节，再复制原配置。

```bash
export PIK_WHEEL="${PIK_WHEEL:-$PIK_ASSETS/astribot_mujoco_standalone-0.1.0-py3-none-any.whl}"
test -r "$PIK_WHEEL"
"$PIK_PY" "$PIK_EXAMPLES/training_data.py" model --wheel "$PIK_WHEEL" \
  --config "$PIK_ROOT/source-experiment.json" --out "$PIK_ROOT"
```

如需在已有训练目录中验证导入，改用现有配置并输出到独立目录：

```bash
export PIK_WHEEL="${PIK_WHEEL:-$PIK_ASSETS/astribot_mujoco_standalone-0.1.0-py3-none-any.whl}"
"$PIK_PY" "$PIK_EXAMPLES/training_data.py" model --wheel "$PIK_WHEEL" \
  --config "$PIK_ROOT/configs/experiment.json" --out "$PIK_RUN/model-import"
```

已有 `assets/full` 或配置时导入会停止；到新路径重试。期望输出 `free_chassis: true`、`gravity: [0.0, 0.0, -9.81]`。XML SHA-256：`0b5753a9a6fc9cdacf838408cd83c3fda60ecdbc528a4ef8fb88fe2485bef7c8`。`configs/experiment.json` 同时定义 Home、关节顺序、腕部参考和支撑阈值，不能用另一个版本的 XML 替换。旧的 `scripts/prepare_assets.py` 还会导出固定关节的四个分区 XML；本训练使用 `assets/full/scene.xml`。

## 3. 采样、物理回放和筛选

先收一小批可检查的合成任务。以下用发布前保存的整机权重做 7 秒闭环回放；只生成静态预检样本时，省略 `--checkpoint`，可用 `--stage 1` 或 `--stage 2`，每次改用新的 `--out`。

```bash
"$PIK_PY" "$PIK_EXAMPLES/training_data.py" sample --root "$PIK_ROOT" \
  --device "$PIK_DEVICE" --worlds 16 --stage 3 --seed 2026112317 --ticks 210 \
  --checkpoint "${PIK_SAMPLE_CKPT:-$PIK_SNAP/base_waist_arms_002/base_waist_arms_pass.pt}" \
  --out "$PIK_RUN/sample-stage3"
cat "$PIK_RUN/sample-stage3/report.json"
```

使用同一随机种子和第 816 次更新的权重完成 GPU 回放：每条回放 7 秒，**16/16 全程安全、15/16 末秒全部合格、12/16 达到严格阈值**。`accepted_tasks.npz` 选出 15 条，与 `trace.npz` 的标签一致。这是小样本复现检查，正式发布的独立结果见第 5 节。

采样代码调用生产快照 `base_waist_arms_002/code/world.py` 的 `Targets.tasks()`：

1. 先采样起点和目标关节。第 1 层只改变 14 个臂关节，第 2 层加入腰部关节 1/2，第 3 层加入底盘 `x/y/yaw`。躯干 3/4 在各层都保持初始参考。手臂覆盖四档幅度（0.15、0.30、0.48、0.68 rad）；腰部覆盖不同深度的反向屈伸；底盘覆盖前后、横移、偏航、平移加偏航。底盘平移采样 7.5–26 cm，偏航采样 0.13–0.465 rad，各类型只采其启用的轴。
2. 检查起点、中点和终点的关节余量、自碰撞、非轮着地和静态质心投影，拒绝后重采该档。将目标构型用原生 MuJoCo 正运动学转为双手目标。静态预检只是几何筛选。
3. 在自由底盘上执行控制，逐物理子步检查支撑、倾角、质心与动态接触、摩擦、碰撞、关节状态。失败路径停用并保留首个失败原因。示例的 `accepted_tasks.npz` 只保存整段安全且最后连续 1 秒达到该阶段全部阈值的任务，`source_index` 指向原任务编号。用于验收的 `report.json` 仍以全部 16 条为分母。

| 文件与字段 | 形状或含义 |
| --- | --- |
| `tasks.npz/start`、`goal` | `(N, 21)`，顺序是底盘世界系 `x, y, yaw`、躯干 1–4、左臂 1–7、右臂 1–7；m / rad |
| `tasks.npz/gp`、`gr` | 世界系训练 TCP，左、右顺序；位置 `(N, 2, 3)`、WXYZ 四元数 `(N, 2, 4)` |
| `tasks.npz/band`、`mode`、`seed`、`rejected` | 幅度档、底盘运动类别（仅第 3 阶段）、随机种子、静态预检拒绝次数 |
| `trace.npz` | 末秒逐帧误差、全程底盘轨迹与 `safe`、`accepted` 标签；无权重时不生成 |
| 正式第 3 阶段 `training_paths/*.npz` | 每轮 256 条采样任务及 `safe`、`qualified`；`qualified` 还要求末秒到位 |

正式训练在线生成任务，不把未通过的路径写进可用动作集；发生失败的转移仍进入 PPO 的失败及终止统计。开发集、独立确认集与训练分种子，验收失败记在原分母。`start/goal` 是合成和物理验收用的关节配置；外部推理只给双腕。[数据接口](DEPLOYMENT.md#坐标和录制)解释训练 TCP、腕部和 SDK 工具位姿的区别。

## 4. 逐阶段训练

以下使用前面配置的同一个 `PIK_RUN`。`set -euo pipefail` 使管道失败时退出；检查 `status.json` 和门槛文件后再进入下一层。可在 `tmux` 里运行长实验；重连后使用原日志及设置的 `PIK_RUN`，不要重新执行 `mktemp`。

### 阶段 1：从随机初始化训练双臂

```bash
mkdir "$PIK_RUN/arms"
"$PIK_PY" -u "$PIK_SNAP/dual_arm_001/code/train.py" \
  --root "$PIK_ROOT" --out "$PIK_RUN/arms" --arms-only --device "$PIK_DEVICE" \
  --seed 2026112201 --physics-hz 210 --worlds 256 --rollout-ticks 120 --eval-ticks 210 \
  | tee "$PIK_RUN/arms/run.log"
test -s "$PIK_RUN/arms/arms_pass.pt"
test -s "$PIK_RUN/arms/arms_gate.json"
```

代码用 32,768 个新关节姿态的原生 Jacobian 标签做 1,500 次监督热启动，再做闭环 PPO。胸、腰参考保持不变；自由底盘在物理场地以轮速伺服保持初始 `x/y/yaw`。参考值锁定允许传感器测得少量动态形变或漂移。通过后保留 `arms_pass.pt`、`arms_gate.json`、独立任务文件和 `arm_rehearsal.pt`。

### 阶段 2：初始化腰部，再加入制动余量联合微调

正式运行从腰部第 5 次更新的状态接上制动版本。下列两条命令复现这个衔接，父模型始终是刚通过验收的双臂。

```bash
mkdir "$PIK_RUN/waist-init" "$PIK_RUN/waist"
"$PIK_PY" -u "$PIK_SNAP/waist_arms_001/code/train.py" \
  --root "$PIK_ROOT" --out "$PIK_RUN/waist-init" --parent-run "$PIK_RUN/arms" \
  --device "$PIK_DEVICE" --seed 2026112201 --physics-hz 210 --worlds 256 \
  --rollout-ticks 120 --eval-ticks 210 --max-updates 5 \
  | tee "$PIK_RUN/waist-init/run.log"
test -s "$PIK_RUN/waist-init/last.pt"
"$PIK_PY" -u "$PIK_SNAP/waist_arms_002_braking/code/train.py" \
  --root "$PIK_ROOT" --out "$PIK_RUN/waist" --parent-run "$PIK_RUN/arms" \
  --continue-waist "$PIK_RUN/waist-init" --device "$PIK_DEVICE" --seed 2026112201 \
  --physics-hz 210 --worlds 256 --rollout-ticks 120 --eval-ticks 210 \
  | tee "$PIK_RUN/waist/run.log"
test -s "$PIK_RUN/waist/waist_arms_pass.pt"
test -s "$PIK_RUN/waist/waist_gate.json"
```

腰部关节 1/2、双臂和上层子目标分配器共同优化。用较小的双臂学习率和第 1 阶段训练观测回放保住精度，靠近臂关节限位时预留 `0.035 rad` 制动余量。腰部验收需要末秒两关节同时在目标 `0.02 rad` 内，并在第 1 阶段的独立确认集上回归。

### 阶段 3：加入底盘并继续微调

历史 `train_mobile.py` 固定了通过验收的腰部目录和哈希。`bind-stage3` 在新目录复制这份快照，绑定本次腰部权重和验收清单的 SHA-256。原脚本对腰部/双臂门槛、训练配置和回归数据的校验继续生效。

```bash
"$PIK_PY" "$PIK_EXAMPLES/training_data.py" bind-stage3 --root "$PIK_ROOT" \
  --parent "$PIK_RUN/waist" --out "$PIK_RUN/stage3-code"
mkdir "$PIK_RUN/base"
"$PIK_PY" -u "$PIK_RUN/stage3-code/train_mobile.py" \
  --root "$PIK_ROOT" --out "$PIK_RUN/base" --parent-run "$PIK_RUN/waist" \
  --device "$PIK_DEVICE" --worlds 256 --seed 2026112203 --eval-ticks 210 \
  --rollout-ticks 180 --min-targets 200000 --max-updates 840 --eval-every 24 \
  | tee "$PIK_RUN/base/run.log"
test -s "$PIK_RUN/base/base_waist_arms_pass.pt"
test -s "$PIK_RUN/base/base_gate.json"
```

仅复跑发布版的第 3 阶段时，使用原始 `$PIK_SNAP/base_waist_arms_002/code/train_mobile.py`，父目录改为 `$PIK_SNAP/waist_arms_002_braking`，其余参数相同、输出另建。用这个原始父模型可先跑小规模物理及读写权重检查：

```bash
mkdir "$PIK_RUN/base-smoke"
"$PIK_PY" -u "$PIK_SNAP/base_waist_arms_002/code/train_mobile.py" \
  --root "$PIK_ROOT" --out "$PIK_RUN/base-smoke" --parent-run "$PIK_SNAP/waist_arms_002_braking" \
  --device "$PIK_DEVICE" --worlds 16 --eval-ticks 210 --rollout-ticks 180 \
  --smoke --max-updates 1 | tee "$PIK_RUN/base-smoke/run.log"
```

`last.pt` 保存过程权重和状态，`best_dev.pt` 用于开发分析。正式第 3 阶段中断时，用相同的源码、父模型、输出目录和训练参数，追加 `--resume`；`base_waist_arms_pass.pt` 只在候选数、独立验收与两级回归都通过后生成。正式运行用了 256 个物理世界；`--min-targets` 按累计候选任务计数，与并行环境数是两个参数。

### 仅双腕独立验收

下列脚本把合成任务中的关节终值转换成双腕目标，运行路由层和整机策略。它不向控制器提供期望腰角或底盘目标。评估使用新的独立种子。

```bash
mkdir "$PIK_RUN/wrist-eval"
"$PIK_PY" -u "$PIK_SNAP/wrist_only_confirmation_001/code/eval_wrist_only.py" \
  --root "$PIK_ROOT" --out "$PIK_RUN/wrist-eval" --source-run "$PIK_RUN/base" \
  --device "$PIK_DEVICE" --worlds 256 --seed 202611228941 --ticks 210 \
  --require-qualified | tee "$PIK_RUN/wrist-eval/run.log"
test -s "$PIK_RUN/wrist-eval/wrist_only_gate.json"
```

### 单独训练底盘时间窗决策模型

[训练代码](examples/train_chassis_chunk.py)使用 PyTorch CPU，从双腕合成窗口学习平移、转向速度及对应置信度。默认训练集 200,000 窗，选模和独立集各 12,000 窗，选模与独立集分种子。它可以与上面的 PPO 分开运行。

```bash
PYTHONPATH="$(dirname "$PIK_EXAMPLES"):$PYTHONPATH" \
  "$PIK_PY" -u "$PIK_EXAMPLES/train_chassis_chunk.py" --out "$PIK_RUN/chunk" \
  --windows 200000 --holdout 12000 --epochs 12 --threads 4 --seed 2026112206
cat "$PIK_RUN/chunk/training.json"
```

输出 `chassis_chunk.pt` 和 `training.json`。PyTorch 版本与运行平台可以改变训练结果；用实际权重哈希和独立报告追踪本次结果。合成窗口数量不计入整机物理路径。部署时另按 [CKPT 导入与 teleop 复测](DEPLOYMENT.md) 验证窗口模型和整机策略的组合。

## 5. 验收口径和发布版数据

共同门槛：锁定关节参考无变化；全程安全率 ≥99%；末尾连续 30 帧内双手同时达到 **1 cm / 2°** 且相应腰、底盘目标到位的案例比例 ≥90%。第 1、2 阶段各幅度档的双腕到位至少 80%；第 3 阶段各幅度档、底盘类别的整机到位至少 80%。毫米级另按 **1 mm / 0.2°** 报告；腰阶段该列统计双腕，整机阶段还要求腰和底盘达到各自容差。第 3 阶段底盘末秒容差为 **15 mm / 2°**。低层回归沿用原确认集，粗精度降幅不超过 2 个百分点，严格精度降幅不超过 5 个百分点。仅双腕验收按目标来源分组检查 ≥80%，每种实际启用的层级要有成功案例；不对隐藏的参考底盘和腰目标做跟踪要求。

| 运行与独立确认 | 全程安全 | 末秒合格 | 毫米级 |
| --- | ---: | ---: | ---: |
| `dual_arm_001`，更新 1 | 256/256 | 254/256 | 242/256 |
| `waist_arms_002_braking`，更新 6 | 256/256 | 254/256 | 235/256 |
| `base_waist_arms_002`，更新 816 | 255/256 | 250/256 | 229/256 |
| `wrist_only_confirmation_001`，整机更新 816 | 255/256 | 240/256 | 205/256 |

发布版双臂从 32,768 个用于 Jacobian 监督的姿态热启动，在 256 条正式 PPO 候选后通过；腰部累计进行 6 次阶段更新（1,536 条候选）。只有第 3 阶段使用了发布级 20 万候选路径规模：**208,896 条候选、201,231 条末秒及安全均通过**；共记录 37,247,823 次训练交互。四分区旧动作库与 50k 复跑没有参与本次三阶段发布验收。底盘窗口的 20 万条另计。

用下面的命令查看新运行进度及是否生成发布输入：

```bash
python3 -m json.tool "$PIK_RUN/base/status.json" | head -60 || true
python3 -m json.tool "$PIK_RUN/wrist-eval/wrist_only_gate.json"
ls -lh "$PIK_RUN/base/base_waist_arms_pass.pt" "$PIK_RUN/chunk/chassis_chunk.pt"
```
