# 官方仿真的 MINK 平衡保护

MINK 的 SDK 仿真遥操作和数采按模型支撑包络检查实测状态与待下发命令。平衡约束优先于双手跟踪、身体分配与 Home 姿态偏好。[balance.py](balance.py) 实现检查，[config/balance.json](config/balance.json) 保存参数，可用 `--balance-config` 指定配置。独立运动学回放可用 `--balance` 做模型检查；官方仿真的实际轮地接触仅作诊断。

## 怎么检查

- 从 MuJoCo 刚体质量、质心和惯量计算整机重心，以模型轮组占地轮廓内缩 7 cm 作为支撑区；MINK 不再叠加实测接触凸包。轮地间隙的 0.2 mm 阈值仅用于诊断分类，`support_wheels` 与 `loaded_wheels` 继续记录触地和承重的轮子，间隙和轮数不单独触发停止。
- QP 保留重心、capture point 及制动预留，并通过质量矩阵和偏置力预测根部支撑力与力矩。要求法向力为正、水平力在保守摩擦范围内、ZMP 在模型支撑区内。积分后重新做非线性验证；候选不通过时尝试缩减动作或受约束制动，仍无可验证命令就报告 `BalanceFault`。制动诊断保存在 `balance/*`，实现见 `teleop/controllers/MINK/balance.py:234`。
- [实际物理快照](../../simulation_state.py) 含 qpos、qvel、轮地接触与进程信息。读取时验证数据形状、有限值、时间戳、ROS domain、仿真 PID 和模型指纹，不因接触轮数或间隙退出。MINK 仍检查实测重心相对模型支撑区的余量及底盘倾角（默认上限 5°）；元数据 `measured_contact_support_enforced=False` 表明未强制使用实测接触支撑。

## 怎么看结果

按 [COORDINATED.md](COORDINATED.md) 启动。反馈窗口的青色模型支撑框和重心投影在侧边偏移显示；命令通过条件以 `balance/*` 为准。控制台打印实测重心余量和预测 ZMP 余量。HDF5 保存真实 `state/model_qvel` 与逐帧平衡诊断，会话 `provenance/balance_config.json` 保存所用配置。

在默认 `--limit-policy urdf` 下，连续全身 MINK 采用 SDK 3.1.3 URDF 的关节位置、速度边界，不叠加肩肘/腕部/腰部软件速度覆盖、0.12 rad 反馈领先界或关节 4/80 加速度/jerk 硬界；双臂以前一成功速度作 task cost 0.05 的软正则。实测越界反馈保留，指令位置按 URDF 范围截断。底盘模型轮速包络、ramp 和上述模型平衡检查仍生效；direct / 真机双臂与 guarded 模式保留原硬连续性约束。

底盘指令通过官方 SDK 发送。[FeedbackIK](sdk_ik.py) 用当帧的实测 SDK 累计量、已验证的仿真位置增益和控制器前瞻时间换算底盘位置目标，避免累积远处目标。退出时尝试受约束制动；反馈不可用或制动无解时，释放控制并记录错误。

这些检查基于平坦地面和当前模型参数。负载变化、打滑和外力会影响物理执行；这里没有碰撞避障，也没有验证真机具有同等的接触反馈。
