# Task 1 观测与控制约定

适用：biped_s200049，MPC + WBC + MuJoCo。这里说明仿真数据的定义，不代表已完成实机动态标定。

## 单位与顺序

| 接口 | 字段与含义 |
| --- | --- |
| `/joint_cmd` | 30 个关节，`joint_q` rad、`joint_v` rad/s、`tau` N·m。`tau` 已包含发布端的补偿、跟踪和限幅；接收端不再计算 PD 或补偿。q/v 是控制参考，不是第二条执行通路。 |
| `/joint_states` | 30 个关节，position rad、velocity rad/s、effort N·m。effort 是实际执行器力矩，**不是**含接触、重力和被动力的总关节合力矩。 |
| `/sensors_data_raw`（控制器内部使用，不录 BAG） | 28 个关节，不含夹爪；q rad、v rad/s、vd rad/s²、torque N·m。IMU acc/free_acc m/s²，gyro rad/s。 |
| `/kuavo_arm_traj` | 14 个手臂参考角，沿用原接口的**度**；任务 1 只允许外部动作改变右臂，左臂保持准备姿态。 |
| `/robot_head_motion_data` | 原接口使用度；内部转为 rad。头部俯仰目标 25°是关节角，不等同于相机相对地面的俯视角。 |
| 三路相机 | `/cam_h/color`、`/cam_l/color`、`/cam_r/color` 下的 `image_raw/compressed` 与 `camera_info`。640×480、JPEG quality 95、目标 30 FPS；不改变相机色彩参数来实现灯光随机化。 |

30 关节顺序：左腿 6、右腿 6、左臂 7、右臂 7、头 yaw/pitch 2、左/右夹爪 2。以 `conveyor.JOINT_NAMES` 和 `/joint_states.name` 为准。角度为模型局部关节坐标，不能把它当作世界坐标中的欧拉角。

## 坐标系

- 场景世界系：x 向机器人前方、y 向左、z 向上，长度 m。
- IMU 传感器固定在 `base_link`，模型中旋转为单位旋转；acc、free_acc、gyro 均在这个传感器局部坐标系。保留兼容字段 `header.frame_id="world"`，它不能用于把这些向量直接解释成世界坐标；必须按本字段约定处理。
- IMU 四元数表示传感器局部系到仿真世界系的旋转。MuJoCo 内部顺序 wxyz，ROS 消息使用具名 x/y/z/w 字段；不直接复制数组位置。
- acc 是比力：静止时包含向上的重力等效分量。`free_acc = acc - Rᵀ[0,0,9.81]`，因此静止时接近零，仍是局部坐标表达。
- ROS optical 系为 x 右、y 下、z 前；MuJoCo camera 视线沿局部 -Z，外参转换包含这个差异。
- 相机固定外参从生成的 MuJoCo 模型导出，挂接机器人 TF 树。比赛模式中，关节 TF 从 1000 Hz `/joint_states` 每 5 帧取一帧（目标 200 Hz），直接使用真实关节位置与原采样时间；不再给较早的控制器 observation 换上发布时刻。`odom → base_link` 仍由原估计链路提供。`odom` 是估计器参考系，不应直接假定数值恒等于仿真世界系。

## 时间与因果关系

每步应用最新收到的最终 tau，完成积分后重算派生运动学和传感器，使关节位置、速度、加速度及 IMU 对应同一个积分后状态。`header.stamp` 是该状态采样时的 ROS 墙钟时间；三路相机复制同一个状态快照，并使用这个快照的 stamp。JPEG 编码与传输会晚于采样时刻。

`sensor_time = 启动时间原点 + 已完成步数 × timestep`，用于控制器积分，不能直接与墙钟时间混为同一个时钟。Reset 创建新的场景和时间原点。

命令发布与物理步进是异步的：多个物理步可能使用同一条命令，来不及应用的中间命令也可能被新命令替代。因此不按 BAG 中的行号把命令和状态一一配对。同名 JSON 的 `run.applied_commands` 保存每个任务物理步实际使用的命令 seq、命令 stamp、物理时间和状态 stamp；用这个映射关联 BAG 中的命令与状态。它只记录关联，不增加 BAG 话题或修改已录数据。

## 准备状态与输入边界

- 三种模式共用准备检查，初始化及正式启动前各检查一次；连续 1 秒满足 `config/torque_control.yaml` 中的姿态和速度门槛才启动计时。
- 头部实际 25°±0.1°；重力补偿由当前模型头部、相机等质量和质心导出，在发布端根据实测关节角及 IMU 姿态计算。
- 非零任务目标时间戳超过 0.5 秒或超前超过 0.05 秒会拒绝；保留旧接口的零时间戳约定（表示未提供时间，不提供陈旧检测保障）。
- 末端目标必须为 world 系、有限数且各坐标在 ±2 m 内；零四元数保留位置指令兼容行为，采用默认推送姿态。这个包围范围不是完整可达性保证，IK 仍受关节限位约束。
- 手臂目标越限按原行为截断，但增加限频告警。夹爪输入每侧允许空、1 或 6 个值，至少一侧非空，数值必须在 [0,100]。
- 最终力矩非法或中断 100 ms 会停止物理推进，并保留本轮诊断。

## 追溯与复现

每轮诊断独立保存在 `.competition/runs/<UTC时间>-<模式>-seed<N>-<唯一后缀>/`，包含实际 scene.xml、源码/配置/模型内容哈希、准备状态、任务起点、结果和控制器日志。BAG 命名及 11 个话题白名单不变，`/sensors_data_raw` 不录制，失败 BAG 不保留；每个成功 BAG 的同名 JSON 增加实际灯光、物块参数和运行来源，`bag_seeds.json` 保持原映射格式。

同 seed 恢复物块位置和黑白颜色；灯光仍独立随机。精确恢复灯光需读取保存的实际 scene.xml 或灯光参数，不能只重新传入 seed。物理轨迹受调度和控制数值误差影响，不承诺逐位相同。

## 验证范围

`test_observations.py` 使用完整物理模型核对头部重力；使用已知质量/外力检查 IMU 比力和局部坐标；检查积分后状态一致性、相机投影及 JPEG 通道、非法输入拒绝。真实闭环验证另记录最大头部误差、实际频率、消息最大间隔、力矩一致性及任务分数。

30 FPS/1000 Hz 是目标频率；报告列出实测值和波动，不复制旧消息凑频率。长期运行、实机响应对照和训练模型效果仍需独立验收。

本次包含 C++ 发布端修改，更新到其他部署环境后需要重新执行 `./run_sim_competition.sh build`；Docker 镜像和依赖版本未修改。控制线程当前容器没有实时调度权限，日志可见 SCHED_FIFO 被拒绝，因此不宣称命令发布严格达到 1000 Hz。`physics_step_compute_*` 为物理步函数的墙钟耗时，包含操作系统调度等待，并非纯 CPU 时间。

BAG 保留订阅连接的启动阶段；本次保证正式任务起点前数据已就绪，不保证原始 BAG 的 0 秒所有话题同时齐备。不裁剪、不补帧。每个 BAG 的同名 JSON 沿用侧边流程已有布局，本次扩充字段；没有合并 JSON。

## 开发验证命令

在已有比赛容器内，先加载 ROS 与 `.competition/devel/setup.bash`，并将 `src/robot_competition/python` 追加到 PYTHONPATH。自动测试使用 `MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -m unittest discover -s src/robot_competition/tests -p 'test_*.py'`。整个套件含会话锁测试，不要与实时任务或构建并行运行。

真实验证入口：`recording_ros_smoke.py` 检查 11 话题与命令/状态关联；`check_camera_geometry.py` 核对相机 TF 的时间来源和几何；`calibration_fault_smoke.py` 验证异常力矩停止、恢复及头部小幅响应；`calibration_eval_smoke.py` 验证超过 45 秒与 Reset；`calibration_timeout_smoke.py` 用明确标记的失败场景验证时限；`validate_calibration.py` 负责 120 seed 分类后的 16 场抽测。运行真实验证前确认没有其他会话，并持有 `/tmp/robot_competition.lock`；这些入口直接使用任务适配器，不应再嵌套启动带 Session 锁的 runner。


## 仿真动态响应与力矩接收（2026-11-14）

最终力矩接收回调不再等待物理/IK 共用的场景锁。回调完成格式、时间、有限值和力矩上限检查后，保存最新的完整 (tau, seq, stamp, received)；物理线程在每步开始时取用。执行期间到达的新指令留给下一步，当前步的指令编号和采样状态保持对应。仍然直通最终 tau，不插值、不增加 PD、不在接收端限幅；非有限值、越限及过期指令仍拒绝。

腕部（双臂第 5/6/7 关节）发布端跟踪 Kd 从 0.25/0.35/0.5 调整到 0.7/0.9/1.0 N·m·s/rad。其余跟踪增益、轨迹速度/加速度限制、场景物理参数和评分条件保持本轮修改前的值。未保留试验中的 Python 线程切换间隔调整。此轮生产修改仅涉及 Python 和 YAML，不需要新增依赖或重建镜像。

验证工具：
- test_torque_transport.py：接收不被场景锁阻塞、最新完整指令交接、执行期间到达的指令与下一步对应、非法/过期指令拒绝。
- dynamics_response.py：保持浮动基座、MPC/WBC 和接触，右腕三个关节分别执行 0.05 rad 的平滑往返，检查增量跟随误差、超调、稳定后的速度、头部角度及实际力矩；不能据此宣称所有关节、所有指令都已完成动态辨识。
- summarize_dynamics.py：从真实物理采样重建右手末端，分开统计等待阶段（2～15 秒）与动作阶段（18 秒之后）的 5 Hz 高通残差。该指标包含正常转向和接触响应，不是绝对定位误差；分析滤波不修改任何发布或录制的数据。
- 分类验证仍使用 validate_calibration.py；同组 seed 的修复前后对照与后续采集检查保存在 .competition/dynamics-*。

接收等待减少不等于普通 Linux/ROS 调度成为硬实时。物理仍以最新有效指令推进，可能连续多步使用同一条指令；每步实际使用哪条指令仍由既有采集元数据记录。11 话题白名单、真实等待数据、TF/时间对齐、每包 JSON、45 秒 action/collect 时限及 eval 无时限约定不变。
