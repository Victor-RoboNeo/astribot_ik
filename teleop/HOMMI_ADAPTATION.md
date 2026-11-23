# HoMMI 参考与 Astribot 无 head view 适配

本实现借鉴任务组织方式，不是直接运行 HoMMI/RBY1 控制器，也不保证复现论文全部效果。
运行时仍为本项目的 Mink + Astribot 官方 SDK joint 接口，没有新增 HoMMI 依赖。

## 核对的官方源码版本

- [HoMMI](https://github.com/xxm19/hommi/tree/2c002aaf211637d1f6fe98331ce3a444e7f57a8b)，
  commit `2c002aaf211637d1f6fe98331ce3a444e7f57a8b`。
- 其固定的 [rby1-wbc/whole_body_ik.py](https://github.com/real-stanford/rby1-wbc/blob/aa9e6aef05af067fe0ca016cda166f8eea668239/rby1/whole_body_ik.py)，
  commit `aa9e6aef05af067fe0ca016cda166f8eea668239`。
- [该版本 WBIK 配置](https://github.com/real-stanford/rby1-wbc/blob/aa9e6aef05af067fe0ca016cda166f8eea668239/config/wbik.yaml)。

参考代码组合双末端 FrameTask、名义姿态 PostureTask、当前姿态 PostureTask 和底盘 frame
任务；head 目标可单独加入。其调整模式还包含 RBY1 专属躯干耦合等式和 COM 相对底盘约束。

## 本项目的选择

1. 只有左右 EEF 的位置和朝向目标。没有 head/look-at 任务，也不调用 HMD pose 获取接口。
   不把头部保持在世界某点，不用视线驱动躯干。头部关节冻结，头部整体随躯干运动。
2. 低代价的手臂运动优先完成小动作。额外用底盘当前 frame 任务抑制底盘运动，因为
   Mink 的 PostureTask 不作用于自由浮动底盘；仅调整原来的 PostureTask 不足以减少底盘参与。
3. 每周期先做一次仅手臂的几何预估，使用 URDF 位置范围，不下发该解。根据预估姿态相对
   启动实测姿态的变化、以及双手剩余位姿误差，连续增加腰部辅助程度。
   预估不采用速度约束，避免单纯手柄移动较快被误判为几何上不可达；最终执行解仍有 URDF 速度约束。
4. 腰部当前 frame 任务按底盘坐标系分配软运动代价：上下对应 z，前后对应 x，左右/yaw
   降低腰部旋转代价。代价方向会随底盘坐标转换，不随头部转动。倾斜方向保留软运动惩罚。
5. 最终解仍同时包含双末端、姿态和运动偏好任务。没有严格的词典序优先级，目标跟踪误差
   与姿态/运动代价存在权衡，不能承诺未按侧的物理 EEF 绝对不动。
6. 不复制 RBY1 的固定躯干关节、关节耦合等式、COM 范围、碰撞约束和额外底盘速度上限。
   SDK 仿真另按 Astribot 自身质量、四轮几何和真实接触实现硬平衡约束，见 [BALANCE.md](BALANCE.md)。
   下文原有离线偏好对比属于未启用该独立平衡模块的基线；实际采集始终先满足平衡约束。
7. 新增柔性回正：以启动时 torso 相对 chassis 的水平位置和姿态为弹簧参考，
   保留腰部升降自由；大范围动作逐步降低底盘代价，目标静止后加强回正。
   `SETTLE` 期间双手目标固定，B 取消该状态。它是本项目新增的软任务，不依赖 HoMMI 的 head view。
   Astribot 的 4 个 torso 关节都可参与，运动硬限位仅来自已安装的官方 T1 URDF。

## 调整参数

`config/arms_first.json` 中的 cost 是 Mink 残差权重，QP 中会平方。越大越抑制对应运动。
减少底盘参与应增加 `base_translation_cost` / `base_yaw_cost`；希望腰部更早辅助，
可减小 `arm_comfort_range_fraction`；希望辅助时腰部更容易动，可减小相应
`torso_*_assist_cost`。这些参数不会触发停止，也不缩窄 URDF 关节范围。

舒适参考取本次 collector 启动实测姿态，A/B 不将机器人带回该姿态。
`weight_transition_s` 只用于权重平滑；双手目标不经过该时间常数滤波。
姿态固定不变时，保留上一次有效目标移动方向，让腰部辅助不会因手柄暂时停住而突然消失。

## 验证范围

测试从 SDK Home 开始，在相同 URDF 限位下比较 `legacy` 与 `arms-first`：小幅单手前移、
双手前伸、下探、上抬、横向平移和转向。检查底盘位移、躯干贡献、末端误差、所有执行解的
URDF 位置/速度边界和冻结自由度；另验证头部关节姿态变化不影响所求动作。

运行回归：

```bash
MUJOCO_GL=egl PYTHONNOUSERSITE=1 .tmp/mink-teleop-venv/bin/python -m unittest \
  teleop.tests.test_sdk_collect teleop.tests.test_sdk_recording \
  teleop.tests.test_mink_robot teleop.tests.test_model_limits teleop.tests.test_motion_priority -v
```

远端 `.tmp/motion_priority_comparison.json` 保存六种离线轨迹的对比指标，
`.tmp/motion_priority_tests.log` 保存回归结果。这是运动学验证；不等同于物理仿真动态跟踪
或真机验证。按本次关闭请求，修改后没有重新打开仿真或实时遥操作。

下次启动：

```bash
bash scripts/run_sdk_simulation.sh
```

另一个终端：

```bash
bash scripts/run_sdk_collect.sh simulation --source xr --with-base --with-torso \
  --limit-policy urdf --motion-profile arms-first --scale 0.5 --hz 30 --execute --viewer
```

A 定零，然后按住对应侧 grip。B 停止并清除零点，必须再按 A 才能继续。
