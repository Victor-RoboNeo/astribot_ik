# Coordinated 全身分配模式

本版 `body-priority-native-speed-v5` 使用 Mink + DAQP，在官方 T1 仿真中控制双臂、腰部升降和底盘。SDK 3.1.3 下发关节位置，`use_wbc=False`；头显不参与身体动作分配。实测轮地间隙和接触轮数仅作诊断，不再触发单帧 0.2 mm 停止；平衡任务使用模型轮组占地轮廓。上一可用版保存在 `.tmp/mink-versions/body-priority-v3-20261129T135309Z/`，初始备份也保留。

本文源码引用统一从 `astribot_simulation/` 项目根目录起算，格式为 `相对路径:行号`。

## 启动与选择

已有官方仿真和 Pico 输入时，在项目根目录执行：

```bash
bash scripts/run_coordinated_teleop.sh
```

脚本使用 `--ik-backend mink --with-base --with-torso --scale 0.5 --hz 30 --execute --viewer`，读取 `teleop/controllers/MINK/config/coordinated.json`，并等待 XR 首包。它启动遥操作和反馈窗口；物理仿真由独立进程提供。可追加 `--output .tmp/session` 或 `--controller-config path/to/config.json`。入口见 `teleop/controllers/MINK/scripts/run_coordinated_teleop.sh:4`。

A 标定，握对应 Grip 跟随；B 停止、制动，再平滑返回 SDK Home，回完后需重新按 A。全身 Home 回双臂和前三个腰关节，底盘在当前附近停下，腰偏航仍冻结。Y 开始/保存录制，X 丢弃录制。单侧松开 Grip 时，保留该侧实测 EEF 的世界系目标，由关节运动补偿身体运动。B 回位逻辑见 `teleop/sdk_home.py:50`。

## 动作分配规则

1. **小动作先用手臂。** 普通手部平移保留 `--scale 0.5`。双手都有真实位置运动，且各自相对本次 Grip 起点的净姿态变化都小于 1.4° 时，共同平移可按机器人侧 2.5 cm 门槛提前交接；伴随明显腕/肘姿态变化时仍用 4 cm 门槛，避免小肘弧误触。这只是提前交接资格，不用于推断真实绕底盘转身。单手仍保留 4 cm 门槛，并结合速度或臂展条件接力。小幅转肘、局部转腕或来回晃动不直接带动底盘。所有规则由同一个 MINK 求解并服从模型位置、速度和模型支撑包络约束；native 全身以软速度正则处理时间连续性。分配入口见 `teleop/controllers/MINK/coordinated_motion.py:656`。
2. **大转身保持完整转角。** 全身输入适配器从双手位置轨迹识别共同绕行：双手都要移动，中点必须围绕非零半径的共同转心移动。确认后，将整个人转身产生的位置绕行按 **1 倍角度**映射为绕机器人底盘的 EEF 轨迹，剔除绕行后的手部平移仍按 **0.5 倍**映射；普通手腕姿态沿用原来的相对旋转映射。切换用 0.35 s 平滑混合。这样持续 180° 转身的位置轨迹不会被平移 scaling 压成一半。输入接口见 `teleop/controllers/MINK/coordinated_input.py:37`，轨迹分解见 `teleop/controllers/MINK/coordinated_input.py:216`。
3. **底盘旋转优先。** 检查约 0.26 s、0.85 s 的双手轨迹，并累计同一次转身的连续角度。达到默认 8° 和 4 cm 中点绕行门槛后，底盘跟随从本次转身起点累计的完整角度；8° 是接入门槛，不永久扣除这部分角度。角度可跨越 ±180° 连续累计。保持双 Grip 且输入停止时，底盘继续完成已经确认的角度，受原有限速和加速度/jerk 约束；明显反向或松开任一 Grip 后退出，A/B 清历史。本版将旋转任务优先系数提高至 12，真实绕行响应时间保留 0.42 s、前方作业区转向响应设为 0.4 s；实际仍服从原有速度和连续性约束。单手、小幅局部拧腕、仅绕双手中点转动均不单独触发这条绕行规则。见 `teleop/controllers/MINK/coordinated_tracking.py:130`、`teleop/controllers/MINK/coordinated_tracking.py:193` 和 `teleop/controllers/MINK/coordinated_tracking.py:283`。
4. **共同平移和快移交给底盘。** 双手同向时取较慢手的共同速度；方向分离时提取同号、幅度较小的共同分量，再用累计位移和 jerk 判断。持续快移默认要求水平速度至少 18 cm/s、保持 0.10 s，且最近 0.28 s 的净行程达到 35 mm、方向足够一致。双手共同快移或共同预测辅助时，底盘速度参考提高为 85%；单手仍为 55%。普通共同平移以 1.0 倍共同速度为参考，经过 ramp 后作为明确的底盘平移计划，减少被手臂软任务挤走；不是把整段 EEF 位移全部强制交给底盘。URDF 模式的参考速度上限改由当前模型轮速包络导出，差异运动及未完成部分由手臂补足。水平辅助不分配腰部 XY。共同转身优先，存在足够明确的剩余共同平移时才同时请求底盘 XY。见 `teleop/controllers/MINK/coordinated_motion.py:765`、`teleop/controllers/MINK/coordinated_motion.py:803` 和 `teleop/controllers/MINK/coordinated_motion.py:1031`。
5. **接近臂展直接由底盘接力。** 请求达到局部方向可达范围约 90%、实测达到约 88% 并保持 0.10 s，或实际 EEF 持续卡滞时，保存交接点并让底盘承担水平剩余行程。另一手继续保持自己的世界系目标。两侧都进入接力但方向分离时，降低互不兼容的臂姿软偏好，让手臂继续完成差异运动，尽量减少 EEF 误差。回撤或释放 Grip 后退出；纯转腕不触发位置接力。见 `teleop/controllers/MINK/coordinated_motion.py:482` 和 `teleop/controllers/MINK/coordinated_motion.py:935`。
6. **腰部只改变高度。** 持续同向升降，或单手持续下伸达到速度/臂展条件时，前三个腰 pitch 关节折叠或起立。双手共同高度变化默认以较慢手累计位移的 90% 为腰部参考，响应时间为 0.25 s；单手保持 70% 和 0.35 s。这些是参考份额，实际升降仍受物理反馈和关节边界约束。以标定时胸部相对底盘的几何为参考，约束腰运动平面的水平胸位移和胸部 pitch，让胸部随升降保持水平位置和姿态；底盘转向时该参考跟随底盘。达到腰部原生边界时饱和，不以前后倾换取额外高度。腰偏航指令保持启动角度，FK 仍使用实测偏航，避免反馈微漂被逐帧回写，见 `teleop/controllers/MINK/sdk_ik.py:117`。转向优先于升降，升降时停止底盘；水平运动时腰部冻结。退出升降时停止，保持当前高度，不自动向 Home 回正。双手在最近 0.16 s 窗口确认共同升降方向后，不再请求与该方向相反的高度速度，避免上抬时仍追旧下蹲；原有高度锚点保留，输入静止后仍可追赶最终高度，实测反向仍取决于物理跟踪。见 `teleop/controllers/MINK/coordinated_motion.py:569`。实现见 `teleop/controllers/MINK/coordinated_motion.py:504`、`teleop/controllers/MINK/coordinated_height.py:63` 和 `teleop/controllers/MINK/coordinated_motion.py:888`。
7. **稳定和少动关节。** 以上一条已接受的双臂、腰 pitch 指令为本帧初值，底盘和轮地状态仍取实测。原地转腕优先可行的单腕关节解，其余情况在保持末端任务的余量中减少肩肘运动，同等代价偏好 SDK Home。默认姿态偏好只调整手臂，不把正常遥操作中的腰部拉回 Home；B 仍保留完整 Home 回位。见 `teleop/sdk_collect.py:375`、`teleop/controllers/MINK/arm_motion.py:51` 和 `teleop/controllers/MINK/coordinated_motion.py:1074`。

**前方作业区补充判定。** `front-workspace-turn-v2` 将双手持续共同向侧后方发展作为转身证据。以底盘正前方为 0°，左右各 60° 为舒适区，75° 为外层分配参考，55° 为退出余量；不是逐帧硬裁剪。新触发要求双手各至少 4 cm 的同向水平净行程；双手各相对上次位置锚点同向净进展至少 2 mm 才刷新活动时间，且最近刷新距当前不超过 0.3 s，不能用旧位移替后来的原地转腕背书。工具前向采用 site 的 **−Y**：共同朝向净变至少 15°、同侧超过 60°（至少一手达 75°，或另有双手真实位置行程）时，可在当前作业区或共同位移方向也指向同一侧后方的条件下辅助选定朝向。朝向与当前作业区、共同位移方向这两种位置证据都不一致时，退回位置判定，不能由腕角反转底盘。持续确认 0.12 s 后接力。固定 EEF 位置的纯腕旋转，无论单手/双手及角度多大，都不凭此启动底盘；沿工具前轴拧门把手也不触发。真实共同绕行仍优先，新检测到的绕行可以接管。

URDF 模式的辅助旋转和平移共同使用当前模型轮速包络，再经过底盘 ramp 和模型支撑包络检查；`guarded` 模式保留 0.55 rad/s 与 0.14 m/s 的软件参考预算。如果朝向与手的位置要求冲突，计算最小底盘 XY 调整，使世界系双手目标落在新朝向前方，避免只旋转后把手的位置挤到身后；EEF 目标本身不改写。正常求解保留 ramp 计划的 yaw 和 XY，避免末端软任务逐帧挤偏计划；平衡 fallback 仍可让出这些等式并制动。目标角保存在世界系，输入停止后只完成已确认部分，不逐帧累加误差。转向和作业锥调整结束后，若 EEF 仍有超过 5 mm 的水平误差，底盘继续平滑追赶该次已确认的缓存目标；不会持续追随后来的新输入。小于 1 mm / 0.5° 的输入噪声不移动缓存，超过任一阈值的新动作取消收尾，恢复普通分配。需要双 Grip 保持；松开任一 Grip、A/B、重标定或大于 0.18 s 输入间断清目标。腰部仍只升降。源码见 `teleop/controllers/MINK/coordinated_facing.py:61`、`teleop/controllers/MINK/coordinated_facing.py:108` 和 `teleop/controllers/MINK/coordinated_motion.py:718`。

guarded 模式停止时，三段腰 pitch 在原硬加速度/jerk 可行范围内协同减速，尽量保持总 pitch 速度为零；native 模式不施加该硬盒，可直接请求模型允许的零速。见 `teleop/controllers/MINK/arm_continuity.py:196`。胸部几何约束参与正常升降求解，紧急平衡制动可让出这些身体耦合；停止时仍可能有短暂胸部位移或倾角，重新启用升降后恢复几何参考。安全制动见 `teleop/controllers/MINK/balance.py:295`。

## 参数、约束与记录

配置在 `teleop/controllers/MINK/config/coordinated.json`。`orbit_engage_angle_deg` 控制转身接入门槛，`input_turn_blend_s` 控制全角度绕行映射的切换时间，`input_turn_memory_s` 控制输入转身历史，`base_translation_min_m` 为通常水平行程门槛，`shared_translation_min_m` 仅用于双手净姿态变化均小于 `orbit_min_angle_deg` 时的提前平移交接；`shared_base_share`、`shared_fast_base_share` 和 `shared_vertical_torso_share` 控制共同平移、快移与升降参考份额，`shared_vertical_response_s` 控制共同升降响应；`rotation_priority_ratio` 控制旋转任务优先系数，`orbit_response_s` / `facing_response_s` 控制两种转向响应；`facing_soft_angle_deg`、`facing_max_angle_deg`、`facing_release_angle_deg` 为前方扇区设置，`facing_confirm_s` 为确认时间；未列出的键使用模块默认值。`height_geometry_gain` 调节胸部几何误差的恢复速度，不改变原生关节范围。

连续全身 IK 配合 `--limit-policy urdf` 时，关节速度采用 SDK 3.1.3 URDF 原生值，不再叠加肩肘 0.5、腕部 1.5、腰部 0.25 rad/s 的软件速度覆盖，也取消 `ArmReferenceLimit` 的 0.12 rad 反馈领先距离约束。上一成功解仍作初值，关节仅使用模型位置/速度硬边界，不再叠加 4 rad/s²、80 rad/s³ 加速度/jerk 硬界；双臂以前一成功速度作 task cost 0.05 的软正则，见 `teleop/controllers/MINK/coordinated_motion.py:1069`。双臂 direct / 真机及 `guarded` 模式仍保留原 4/80 硬连续性约束。对应 `teleop/controllers/MINK/mink_player.py:190` 和 `teleop/controllers/MINK/mink_player.py:211`。

底盘速度来自当前 MJCF 的轮速伺服命令范围 **±6.2831 rad/s** 与官方 omni 几何，而不是直接套用 URDF 的轮关节速度额定值。纯轴 x/y 最大参考约 **0.6931 m/s**，纯 yaw 约 **1.6118 rad/s**；混合 XY/yaw 先整体缩放到轮速包络，再与 ramp 和停止轴在同一可行集合内规划，不能各轴同时满幅。动态规划另按当前底盘 ramp 预算刷新加速度卸载储备，静态速度包络不变；实际跟踪、驱动力与支撑仍另行检查。实现见 `teleop/controllers/MINK/chassis_speed.py:19` 和 `teleop/controllers/MINK/chassis_speed.py:147`。

底盘 x/y/yaw 在同一 QP 中约束速度、加速度和 jerk。加速度预算由官方物理模型的质心高度、重力、轮组几何和支撑余量导出，见 `teleop/controllers/MINK/chassis_rate.py:31`。仿真继续记录轮地接触；MINK 按模型轮组占地轮廓检查重心、capture point、预测支撑力/力矩、摩擦及非线性候选，不以实测间隙或接触轮数触发硬停止。无有效反馈或没有可验证的运动/制动命令时仍停止。真实硬件后端仍拒绝这一全身模式。

采集记录配置来源、哈希和源码快照。`metadata.json` 中的 `motion_allocation.revision` 应为 `body-priority-native-speed-v5`，`motion_allocation.base_rate_limit` 保存底盘预算，`coordinated_columns` 对应 `ik/coordinated` 的列。新增 `facing_assist`、`facing_source`（0 无、1 朝向、2 位置）、左右 `position_bearing_deg` / `tool_forward_deg` 、`facing_conflict` 和 `facing_position_catchup` 可区分此次辅助、位置收尾与真实绕行；`orbit_episode_angle_deg` 为累计转角，`rotation_priority` 表示底盘 yaw 接力；`action/sdk_velocity` 是命令，`state/model_qvel` 和 `state/base_odometry` 是反馈。版本标识见 `teleop/controllers/MINK/coordinated_motion.py:251`。

## 离线查看与回归

无需 SDK 控制会话的运动学轨迹查看：

```bash
bash scripts/run_mink_teleop.sh \
  --robot t1 --with-base --with-torso --limit-policy urdf \
  --demo circle --headless --duration 5
```

可用 `--trajectory file.json` 替换 demo，`--motion-config file.json` 选择配置，`--stats file.json` 保存指标；移除 `--headless` 打开窗口。离线模式默认不含物理反馈，检查支撑约束时加 `--balance`。

腰部升降的实际 T1 模型回归：

```bash
.venv/bin/python -m unittest teleop.controllers.MINK.tests.test_coordinated_height -v
```
