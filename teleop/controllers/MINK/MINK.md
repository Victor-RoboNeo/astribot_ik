# Astribot T1 · MINK IK

以下 `相对路径:行号` 均从 `astribot_simulation/` 项目根目录起算。当前全身版本为 `body-priority-native-speed-v5`，上一可用版保存在 `.tmp/mink-versions/body-priority-v3-20261129T135309Z/`；初始备份也保留。

## 1. 当前 MINK 逻辑

**启动与按键**：双臂用 `bash scripts/run_mink_arms.sh simulation|real`，两种后端共用 `direct` 逻辑。全身在官方仿真用 `bash scripts/run_coordinated_teleop.sh`，或在公共 SDK 入口选 `--ik-backend mink --with-base --with-torso`。A 标定、对应 Grip 跟随；B 先停止制动，再平滑回 SDK Home：双臂模式只回双臂，全身模式回双臂和腰 pitch、底盘在当前附近停下，之后重新按 A。Y 开始/保存录制，X 丢弃。回位以上一条接受的指令平滑推进，并等待实测接近 Home 且停稳，见 `teleop/sdk_home.py:50`。

**连续求解与转腕**：双臂 14 个关节、全身 14 个臂关节和 3 个腰 pitch 关节，均以上一条接受的指令为 IK 初值；底盘、轮地状态及用于 FK 的腰偏航仍取实测，见 `teleop/sdk_collect.py:375` 和 `teleop/controllers/MINK/mink_player.py:312`。默认配置单步最长 40 ms；双臂 direct / 真机及 guarded 模式保留 4 rad/s²、80 rad/s³ 硬连续性约束，全身 URDF 模式使用下述软速度正则。见 `teleop/controllers/MINK/arm_continuity.py:144`。原地转腕优先可行单腕关节解；其余可行解尽量少动肩肘，同等代价优先 SDK Home。全身释放一侧 Grip 后保留该手世界系 EEF 目标，身体稳定且末端接近目标时才锁住关节，见 `teleop/controllers/MINK/arm_motion.py:51` 和 `teleop/controllers/MINK/coordinated_motion.py:910`。

**全身原生速度**：`--limit-policy urdf` 下，连续全身 IK 的关节速度直接使用 SDK 3.1.3 URDF，取消肩肘 0.5、腕部 1.5、腰部 0.25 rad/s 的额外覆盖，以及 0.12 rad 的指令相对反馈领先距离约束。仍以上一成功解为初值，硬边界采用模型关节位置和速度；取消额外的关节加速度/jerk 硬界，双臂以上一成功速度作 task cost 0.05 的软正则来减少跳动。底盘 ramp、轮速和模型支撑包络校验仍保留。轮地间隙、接触点和轮数仅记录为诊断，不再按单帧 0.2 mm 或少于三轮停止；全身平衡任务使用模型轮组占地轮廓。底盘按当前 MJCF 的轮速伺服命令范围 ±6.2831 rad/s 与官方 omni 几何约束：纯轴 x/y 约 0.6931 m/s、yaw 约 1.6118 rad/s；混合运动共享轮速包络，不能各轴同时满幅，也不保证实测立即达到这些速度。双臂或 `guarded` 模式保留各自原有约束。见 `teleop/controllers/MINK/mink_player.py:190`、`teleop/controllers/MINK/mink_player.py:211`、`teleop/controllers/MINK/coordinated_motion.py:1069` 和 `teleop/controllers/MINK/chassis_speed.py:19`。

**全身分配**：双手共同运动更优先分给身体。双手相对本次 Grip 起点的净姿态变化都小于 1.4° 时，共同水平净行程达到 2.5 cm 可提前交接；伴随明显腕/肘姿态变化则保留 4 cm 门槛，避免小肘弧带动底盘。确认后同向取较慢手的共同速度，按 1.0 倍参考规划底盘平移；共同快移给底盘的速度参考为 85%，共同升降给腰部的位移参考为 90%。这是参考分配，实际运动受响应、臂展和物理约束影响。差异动作仍由手臂完成；单手保留原有 4 cm 门槛、快移 55% 和升降 70% 的参考。小幅局部转腕不触发这些共同平移规则。分向时看共同分量的累计位移与 jerk，接近约 90% 臂展时仍可由底盘接力。见 `teleop/controllers/MINK/coordinated_motion.py:765`、`teleop/controllers/MINK/coordinated_motion.py:563` 和 `teleop/controllers/MINK/coordinated_motion.py:1031`。

**大转身**：全身输入适配器将经过双手位置轨迹确认的共同转身按 **1 倍转角**映射为绕机器人底盘的 EEF 位置轨迹，剩余普通平移保留默认 **0.5 倍**；姿态保持原有相对旋转映射。底盘转身仍需默认 8° 和 4 cm 绕行门槛，通过后跟随完整累计角度，支持跨 ±180°；新版提高旋转任务优先系数至 12，真实绕行响应保留 0.42 s、作业区转向响应为 0.4 s；8° 不永久扣除，保持双 Grip、输入停下后可完成已确认的角度。单手、小幅局部转腕或仅绕双手中点旋转不单独触发这条轨迹规则。见 `teleop/controllers/MINK/coordinated_input.py:37`、`teleop/controllers/MINK/coordinated_input.py:216` 和 `teleop/controllers/MINK/coordinated_tracking.py:283`。

**前方作业区与转身趋势**：双手位置持续共同向同一侧后方发展时，由底盘接力；机器人正前方左右各 60° 为舒适区、75° 为外层分配参考。新触发需要双手各至少 4 cm 同向净位置行程；双手各相对上次位置锚点同向净进展至少 2 mm 才刷新活动时间，且最近刷新距当前不超过 0.3 s，避免旧行程误触发。工具前向采用模型 wrist→TCP 的局部 −Y；共同朝向净变至少 15°、越出同侧工作区时，仅在与位置趋势一致的前提下辅助选定转向，确认时间 0.12 s。纯原地转腕无论单手/双手、60°/110°都不单独带动底盘。真实绕底盘轨迹优先；必要时同时请求有限底盘平移，世界系 EEF 目标保持原值。角度用于动作分配，不截断目标；正常 IK 保留平滑 yaw/XY 计划，物理保护可优先制动。转向结束后仅追赶已确认的缓存位置目标；小于 1 mm / 0.5° 的输入噪声不改变该目标，超过阈值的新动作取消这次收尾。松开任一 Grip、A/B 或断帧会取消，腰部仍只升降。见 `teleop/controllers/MINK/coordinated_facing.py:108` 和 `teleop/controllers/MINK/coordinated_motion.py:718`。

**腰部仅升降**：前三个 pitch 关节只折叠/起立；升降时约束胸部相对底盘的水平位置和 pitch，避免向前探或后倾来完成 EEF 运动。水平 EEF 变化由手臂和底盘承担。模式上转向优先于升降，升降时停止底盘；水平运动时冻结腰部，退出升降时停止并保留高度，不自动回 Home；双手在最近 0.16 s 窗口确认共同升降方向后，不再请求与该方向相反的高度速度，避免上抬时仍追旧下蹲；原有高度锚点保留，输入静止后仍可追赶最终高度，实测反向仍取决于物理跟踪。见 `teleop/controllers/MINK/coordinated_motion.py:569`。腰偏航指令保持启动角度，FK 保留实测偏航，避免逐帧回写反馈微漂，见 `teleop/controllers/MINK/sdk_ik.py:117`。B 回 Home 仍保留。guarded 的三段腰 pitch 在原加速度/jerk 可行范围内协同停止，尽量保持总 pitch 速度为零；native 可直接请求可行零速，见 `teleop/controllers/MINK/arm_continuity.py:196`。安全制动优先，必要时暂时让出胸部几何约束。见 `teleop/controllers/MINK/coordinated_height.py:63`、`teleop/controllers/MINK/coordinated_motion.py:888` 和 `teleop/controllers/MINK/balance.py:295`。完整规则见 `teleop/controllers/MINK/COORDINATED.md:1`。

## 2. 当前代码分别做什么

| 文件（项目相对路径） | 作用 |
| --- | --- |
| `teleop/sdk_inputs.py:205` | 读取 Pico、处理 A/B、相对位姿和逐手 Grip。 |
| `teleop/controllers/MINK/coordinated_input.py:37` | 全身输入适配：共同转身 1 倍角度，剩余平移保留 scaling。 |
| `teleop/controllers/MINK/coordinated_motion.py:656` | 分配手臂、底盘和高度任务；判定快移、臂展及共同转身。 |
| `teleop/controllers/MINK/coordinated_facing.py:108` | 用共同位置历史、作业区和朝向佐证判定底盘转向。 |
| `teleop/controllers/MINK/coordinated_height.py:63` | 只用前三个腰 pitch 关节升降，并保持胸部几何。 |
| `teleop/sdk_collect.py:127` | 遥操作/数采主循环：读反馈、选历史参考、调用 IK、检查并下发。 |
| `teleop/controllers/MINK/sdk_ik.py:23` | 同步实测；仿真全身同步同一官方模型的物理快照。 |
| `teleop/controllers/MINK/mink_player.py:352` | 组装 MINK 任务、约束和后处理，积分速度得到位置。 |
| `teleop/controllers/MINK/chassis_speed.py:19` | 从当前轮速伺服范围推导底盘速度包络，并与 ramp、制动轴共同求可行速度。 |
| `teleop/controllers/MINK/balance.py:69` | 按模型支撑包络、重心和地面力复核全身候选；实测轮地接触仅作诊断。 |
| `teleop/sdk_backend.py:219` | 经 SDK `set_joints_position()` 提交位置指令。 |

数采的双臂参考在 `action/arm_reference`，全身参考在 `action/joint_reference`。对照 `action/sdk_position`、`action/submitted`、`time/control_dt_s` 和实测可判断输入、IK、下发与跟踪误差；`submitted` 仅表示 SDK 调用返回。会话目录 `motion_diagnostics/fault_trace.npz` 保留近期诊断，无需先按 Y。

## 3. IK 调用主接口

全身初值由数采端统一选取：左右臂各 7 个关节之后是前三个腰关节。`teleop/sdk_collect.py:375`：

```python
def whole_body_reference(measured, accepted):
    count = len(robot.reference_qids)
    if accepted is not None:
        return accepted[:count].copy()
    initial = np.split(measured[robot.reference_qids], [7, 14])
    return np.concatenate(backend.bound_position(initial))
```

`FeedbackIK.solve()` 把双手世界系 `Pose`（位置和 `xyzw` 四元数）交给 `MinkRobot.step()`。`dt` 单位为秒；双臂传 `arm_reference`，全身传 `joint_reference`。调用与输出分组见 `teleop/controllers/MINK/sdk_ik.py:107`：

```python
reference_options = {} if joint_reference is None else {'joint_reference': joint_reference}
diagnostic = r.step(targets, dt, hand_enabled, brake=brake, hold_q=hold_q, sample_dt=sample_dt,
                    arm_reference=arm_reference, **reference_options)
q, dq = r.configuration.q, r.data.qvel
position = [q[r.qids[:7]].copy(), q[r.qids[7:]].copy()]
velocity = [dq[r.dids[:7]].copy(), dq[r.dids[7:]].copy()]
```

采集端检查完整位置，通过 SDK 下发后才记为下一帧参考；预览模式则保存通过检查的预览解。`teleop/sdk_collect.py:582`：

```python
submitted_at = 0
if output_active and args.execute:
    if (time.monotonic_ns() - feedback.read_start_ns) / 1e9 > args.state_timeout:
        raise TimeoutError("IK command was computed from feedback that is now stale")
    backend.send(pos, vel, control_dt)
    submitted_at = time.monotonic_ns()
if output_active:
    last_command, last_command_time = flat_pos.copy(), cycle
```

默认求解在 `teleop/controllers/MINK/mink_player.py:294`，使用 MINK + DAQP。更换候选求解器可传 `--ik-backend MODULE:FACTORY`，实现 `IKBackend.solve(request)`，接口见 `teleop/controllers/MINK/ik_backend.py:44`；`IKRequest` 携带模型、状态、时步和 QP 矩阵，决策变量为 `速度 × dt`，返回 `model.nv` 维速度或 `None`。公共入口的 `--ik-backend policyik` 则运行 PolicyIK 自身的全身控制逻辑。
