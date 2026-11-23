# HoMMI IK 对比测试（Astribot 仿真，无 head view）

此可选对比模式使用与 `astribot_simulation` 同级的 `../HoMMI` 源码目录。
HoMMI 主仓库 commit：`2c002aaf211637d1f6fe98331ce3a444e7f57a8b`。
实际 IK 子模块 `deps/rby1-wbc` commit：`aa9e6aef05af067fe0ca016cda166f8eea668239`。
需初始化 IK 所用的 `deps/rby1-wbc`；训练与双目视觉不参与此模式。

## 它的 IK 是什么

核心代码为 `../HoMMI/deps/rby1-wbc/rby1/whole_body_ik.py`，配置为
`../HoMMI/deps/rby1-wbc/config/wbik.yaml`。它仍然使用 MINK + DAQP，
把双手位姿、参考关节姿态、当前姿态、底盘地面姿态、上身相对底盘位置放到一个 QP。
默认 `use_ik_adjustment: true` 还加入 RBY1 专用的腰部关节等式和上身 XY 范围约束。
`com_over_base` 这个上游任务名称实际指上身坐标系相对底盘的位置，并不是全机器人质量加权重心。

本适配器 `teleop/hommi_motion.py` **直接加载克隆仓库的类并执行原始
`RBY1WholeBodyIK._build_reusable_tasks()`**。任务目标设置、Astribot 关节映射和最终
平衡约束求解由本项目负责。不是直接运行 RBY1 的完整 `solve()` 或 WBC 控制器。
上游源码与 YAML 的 SHA-256 固定并写入采集 provenance；源码变化会明确报错，不会静默切换版本。

先把上游权重统一除以 10000，使 EEF 权重为 1。当前默认配置在此基础上增加 Astribot 仿真适配：
参考姿态权重由 0.005 调到 0.05，并加入底盘/腰部指令变化的软代价。它不是上游未经调整的权重配置。

| 任务 | 上游权重 | 本模式权重 |
| --- | ---: | ---: |
| 双手位置、旋转 | 10000 | 1 |
| 手臂/腰部参考姿态 | 50 | 0.05（Astribot 适配） |
| 当前姿态正则 | 50 | 0.005 |
| 上身相对底盘 XY | 100000 | 10 |
| 底盘 XY/yaw 当前姿态 | 50 | 0.005 |

因此双手共同向前时底盘更容易跟随；本模式不会维持 `arms-first` 的手臂优先策略。
其参考姿态任务提供回正倾向，不叠加此前的 EEF/肘部弹簧。

`teleop/config/hommi.json` 的软加速度代价：底盘 6、腰部 1；速度参考衰减率为
3.160815 s⁻¹（30 Hz 下每帧保留上一条已验证指令速度的 90%）。它在 QP 中减少身体运动突变，
不滤波手柄输入，也不裁剪 EEF、速度或加速度。持续目标仍能驱动底盘和腰部；A/B 会清空历史速度。
只有通过平衡验证的最终速度才能进入历史。硬平衡约束优先，不能把软代价理解为稳定性保证。

## Astribot 适配差异

- 使用 Astribot 当前官方 SDK 模型，以及启动时测得的姿态作为参考。不会使用 RBY1 的关节角。
- 完全删除 head task，不读取头显位姿作为 IK 目标，头部关节保持冻结。
- RBY1 六关节腰部的耦合改为 Astribot `torso_joint_1 + 2 + 3` 的俯仰和保持启动参考；
  第四个腰部 yaw 关节可动。校正发生在 QP 内，不在求解后修改关节。
- 底盘 z/roll/pitch 仍由现有仿真适配器冻结，地面高度使用当前模型状态。
- 使用 Astribot URDF 原生关节位置/速度边界，不引入 RBY1 额外速度上限或 8 cm 上身限制框。
- 保留本项目真实质量重心、支撑面、预测接触合力/ZMP、摩擦约束及非线性验证。
  若正常姿态求解失败，经过验证的制动可以放弃腰部姿态耦合；不会放弃原生边界、冻结 DOF 或平衡约束。
- 上游碰撞体分组针对 RBY1，未移植为 Astribot 自碰撞约束。目前两种模式都没有 IK 自碰撞回避。
- 只开放仿真测试，`--backend real --motion-profile hommi` 会拒绝启动。
- 仍使用官方 SDK 的 `set_joints_position(..., control_way="direct", use_wbc=False)`；
  输出手臂与腰部关节命令及底盘命令，不经过厂商笛卡尔 IK。

## 启动与切换

先退出现有采集器：在反馈窗口按 Q，或在采集终端按 Ctrl-C，等待正常退出。
一个仿真器只运行一个采集器。升级本轮修复后需重启旧仿真器：新增了同一物理帧的底盘累积坐标和
官方控制器前馈时间；旧遥测会明确提示重启。后续正常使用时无需重复重启。

```bash
cd astribot_simulation
bash scripts/run_sdk_simulation.sh
```

另一个终端保持 PICO PC Service 正常运行，USB 插拔或重启后恢复转发：

```bash
cd astribot_simulation
bash scripts/connect_pico_usb.sh
bash scripts/run_hommi_teleop.sh
```

该脚本默认使用 `simulation --source xr --with-base --with-torso --limit-policy urdf
--motion-profile hommi --scale 0.5 --hz 30 --execute --viewer`。
PICO 网络目标仍为 `127.0.0.1`，Wi-Fi 保持关闭；Controller 和 Send 打开。

操作保持一致：A 确认零点；按住某侧内侧握键只改变该侧 EEF 目标，另一侧目标保持世界坐标不变。
运动后松开双侧握键，维持双手目标并继续参考姿态收敛；B 取消收敛并制动保持，必须再按 A 才能继续。
Y 开始录制/保存，X 丢弃本段，Q 退出。启动后先处于 HOLD，不会自动跟随。

退出 HoMMI 采集器后，切回原有弹簧模式：

```bash
bash scripts/run_sdk_collect.sh simulation --source xr \
  --with-base --with-torso --limit-policy urdf --motion-profile arms-first \
  --scale 0.5 --hz 30 --execute --viewer --xr-startup-timeout 3600
```

也支持双手相对轨迹输入，使用相同的 `--motion-profile hommi`：

```bash
bash scripts/run_sdk_collect.sh simulation \
  --left teleop/trajectories/relative/sdk_demo_left.npy \
  --right teleop/trajectories/relative/sdk_demo_right.npy \
  --with-base --with-torso --limit-policy urdf --motion-profile hommi \
  --hz 30 --execute --viewer
```

采集目录继续使用 `datasets/xrobotoolkit/sdk_simulation/`。
`metadata.json` 记录 `motion_profile=hommi`；`provenance` 保存上游源码、配置及本项目适配器。
HDF5 `ik/hommi` 四列依次为上身 XY 偏移、腰部俯仰和误差、手臂参考姿态误差。
`balance/kinematic_constraints_active` 区分正常耦合求解和退让到制动的帧。

## 验证

本轮 83 项测试通过，包括原有模式回归、HoMMI 行为、底盘指令映射、故障诊断缓存，
以及腰部耦合的降速重试、B 清除历史速度测试。原有前移和下腰测试的行为阈值没有放宽。
HoMMI 行为检查包括：
实际加载上游任务工厂、无 head/旧弹簧任务、单手目标隔离、带底盘的水平移动、
40 cm 下移再抬回、停止时优先采用平衡制动。测试日志及物理仿真结果位于 `.tmp/hommi_validation/`。

```bash
MUJOCO_GL=egl PYTHONNOUSERSITE=1 .tmp/mink-teleop-venv/bin/python -m unittest \
  teleop.tests.test_control_diagnostics teleop.tests.test_hommi_motion \
  teleop.tests.test_eef_spring teleop.tests.test_balance \
  teleop.tests.test_sdk_collect teleop.tests.test_sdk_recording teleop.tests.test_mink_robot \
  teleop.tests.test_model_limits teleop.tests.test_motion_priority -v
```

保留的部署前备份：`.tmp/hommi_backup_20261107T074647Z/`。

初版上游比例配置的物理仿真验证：官方 SDK 实际执行双手下移 40 cm 再抬回，920 帧完整采集且正常制动退出。
腰部实际最低下降 20.6 cm，回升后高度偏差 3.8 mm；最终双手误差 0.49 / 1.00 mm，
肘角范围约 74–105°。最小测量重心裕量 12.9 cm、最小预测 ZMP 裕量 2.29 mm、
最大底盘倾角 0.075°。这是该次轨迹验证结果，不代表任意操作下的误差保证。


## 本轮接触故障修复与验证

已保存的故障是 `BalanceFault: fewer than three wheels within 0.2 mm floor-contact tolerance`。
该故障帧四轮最小离地间隙约 1.37–1.74 mm，触发的是实际接触保护，并非关节 limit。
故障会话没有按 Y，缺少完整示教帧；本轮采用合成单手往复轨迹复现同类失稳，不声称精确回放了原操作。

本轮改动：

- 官方仿真先对关节位置加 `velocity * control_dt`，再把底盘虚拟位置误差乘 Kp。
  适配器现在反解两个阶段：`p_cmd = p_measured + v_body * (1/Kp - control_dt)`，
  并使用同一物理帧的底盘累积坐标。原先在 Kp=3、control_dt=0.02 时有额外 6% 的底盘速度增益。
- 保留 HoMMI 任务工厂，采用上述软身体加速度/衰减代价和参考姿态权重。
  曾试验“当前身体姿态代价=5”，但它压住了下腰和底盘运动，未作为最终配置。
- 降速重试保留非零腰部耦合修正，避免微小跟随误差让所有降速候选被误拒。
- 轮子接触容差仍为 **0.2 mm**，URDF 边界、重心、接触合力及制动验证继续生效。
- 即使没有按 Y，内存保留最近 10 秒机器人状态、目标、指令和物理控制量；异常时写出
  `fault_trace.npz`、`fault_state.json`。它们是诊断数据，不是示教 episode，不保存图像或原始手柄位姿。
  Y/X 的录制和废弃含义不变。HDF5 新增 `balance/wheel_min_gap_m`（按轮子名称字母排序）及支撑轮数。

正式 SDK + MuJoCo 组合轨迹运行约 67 秒、记录 2007 帧，正常退出并提交经过验证的制动：

| 检查 | 本次结果 |
| --- | --- |
| 双手前移 30 cm | 底盘实际前移 29.88 cm，末端误差约 0.39 / 0.36 mm |
| 双手下移 40 cm 再抬回 | 腰部实际下降 20.59 cm，回正高度偏差约 0.69 mm |
| 下腰回正后的双手误差 | 0.20 / 0.15 mm |
| 组合轨迹结束后的双手误差 | 0.23 / 0.40 mm |
| 每帧几何支撑轮数 | 全程 4 |
| 四轮最大离地间隙 | 0.098 mm |
| 最大底盘倾角 | 0.066° |
| 最小测量重心裕量 | 12.73 cm |
| 求解耗时 P95 | 6.30 ms |

快速单手压力段为 0.7 Hz、X 幅值 12 cm、Y/Z 幅值 6 cm、yaw 幅值 0.35 rad。
该段没有触发停机，但左/右实际位置最大误差为 **4.15 / 16.99 cm**，平均误差 2.13 / 8.13 cm；
其中左手目标一直固定。说明快速输入时仍有明显的跟踪和耦合误差，不能据此宣称快速操作已精确跟随。
静止收敛后误差回到毫米以下。遇到真实失去支撑时，保护仍会停止控制。

完整结果：`.tmp/contact_debug/sdk_combined_v1/validation_summary.json`、`episode.h5`；
回归日志：`.tmp/contact_debug/tests_final.log`。
离线模型/电机回路也完成了 30 秒单手往复，未触发接触故障；这与实际头显操作验证是两件事。
本轮部署前备份：`.tmp/contact_fix_backup_20261107T090749Z/`。
