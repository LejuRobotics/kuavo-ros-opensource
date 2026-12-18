# Kuavo 5W 刚体遥操作上机与验收

## 环境与编译

使用 Ubuntu 20.04、ROS Noetic、仓库匹配的 Kuavo 模型和硬件 SDK。C++ 需要 Eigen、Pinocchio、Drake、OCS2、protobuf 和 yaml-cpp。离线工具使用同一个 ROS Python 环境中的 NumPy、SciPy、PyYAML、Pinocchio、rosbag 和 protobuf。Quest 的已生成 Python schema 使用 protobuf 3.20 或更高版本。依赖安装、硬件协议栈、MuJoCo 和首次生成模型资产见 [普通 ROS 环境构建步骤](usage_quickstart_zh.md)。以下命令在包含本仓库 `src` 的 catkin 工作区执行，示例目录为 `~/catkin_ws`。

```bash
cd ~/catkin_ws
source /opt/ros/noetic/setup.bash
catkin build kuavo_msgs
catkin build kuavo_assets --make-args kuavo_assets
catkin build wheel_arm_abs_vel noitom_hi5_hand_udp_python --cmake-args -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=ON
source devel/setup.bash
```

每个新终端先执行 `cd ~/catkin_ws && source devel/setup.bash`。部署前按铭牌设置 `ROBOT_VERSION`，并按现场网络设置 ROS 主机地址。Quest 可通过 `peer_ip` 指定头显 IPv4，PICO 支持现有发现协议。

## 启动与接管

**MuJoCo、WBC 执行和录包**。使用可访问 NVIDIA GPU 的图形会话。可用 `glxinfo -B` 核对渲染器。

```bash
roslaunch wheel_arm_abs_vel quest_rigid_controller.launch real:=false dynamics_backend:=wbc record_acceptance:=true
```

**实机单终端**。刚体实机入口默认 RNEA，读取对应型号资产和对应头显标定。使用 PICO 时将入口换为 `pico_rigid_controller.launch`。

```bash
roslaunch wheel_arm_abs_vel quest_rigid_controller.launch real:=true robot_version:="$ROBOT_VERSION"
```

**实机双终端**。终端一先起控制器，终端二再起同型号的一套遥操作。两个终端连接同一个 ROS master。

```bash
roslaunch wheel_arm_abs_vel load_kuavo_real_velocity_ik.launch robot_version:="$ROBOT_VERSION" with_ik:=false dynamics_backend:=rnea rnea_profile:=rigid ros_ip:=auto
```

```bash
roslaunch wheel_arm_abs_vel quest_rigid_controller.launch real:=true robot_version:="$ROBOT_VERSION" start_controller:=false
```

如需录制双终端的离线动力学输入，先起 `roscore`，在启动终端一之前执行 `rosparam set /dynamics/record_rigid_inputs true`，终端二追加 `record_acceptance:=true`。双终端选头跟手时终端一保留默认头控，终端二传 `head_control_mode:=track_hand`，由终端二启动唯一的跟手节点。单终端直接设置相同参数。

- 三设备就绪后，同时扣下双前扳机首次接管，松开后前扳机控制已配置的末端。X+B 暂停，X+A 或 X+B 恢复。X+Y 上升沿发布 `/stop_robot` 的 `std_msgs/Bool(true)`。
- Quest 右摇杆超过 0.8 持续 100 帧确认，随后须回到 0.5 以内。下拉保留腰 Yaw、上推恢复四维随动。按住 X 下拉锁腰，按住 X 上推开放四轴。PICO 使用独立按键约定。参见 [Quest/PICO 操作说明](usage_reference_zh.md)。
- `ee_type:=auto` 按型号解析双手。灵巧手发布六通道手指指令，SG100 使用已有桥，乐聚夹爪由硬件节点消费手柄话题。头控支持 `vr_follow`、`fixed` 和 `track_hand`。前两种运行中可执行 `rosservice call /quest3/set_head_control_mode "{mode: fixed}"`。
- 两份 `config/rigid_mapper_{quest,pico}.yaml` 均以机器人轴（前、左、上）定义局部偏置，长度单位 m。可用 `mapper_config:=/path/to/calibration.yaml`、`position_scale:=1.0` 或 `wrist_to_tcp_position_ratio:=0.35` 显式选择本次配置。根据实物型号和安装方式分别保存标定。

## VR 数据的时间域、前馈与跟踪修正

- **Quest APK 必须按当前时刻查询**：用 `xrConvertTimespecTimeToTimeKHR(CLOCK_MONOTONIC now)` 得到的 XrTime 调 `xrLocateSpace`，`pose_time_domain` 填 `POSE_TIME_MONOTONIC_NOW`。Quest 3 原生样本中，这种查询方式下手柄速度相对位姿约滞后 6 ms，可直接用作前馈。
- **前馈权重按时间域选择**：`rigid_controller_18d.yaml` 中 `imu_weight`（默认 0.5）用于当前时刻位姿，`predicted_imu_weight`（默认 0）用于预测显示时刻位姿。预测位姿本身已超前约 25–30 ms（星辰 Quest 3S WebXR 录包中角速度相对位姿滞后 24–28 ms），再叠加速度前馈会超前两次。带速度却未声明时间域的目标会被 IK 拒收。8 Hz 档下按整形器公式计算：权重 0 约滞后 30 ms，0.5 约 15 ms 且 2–4 Hz 幅值 1.01–1.02，0.7 约 9–12 ms 且幅值 1.03–1.10。首次上机用 0.5，再与 0.7 做 A/B。
- **前馈限幅**：`imu_linear_speed_limit` 为 2.5 m/s（样本峰值 2.08 m/s），`imu_angular_speed_limit` 为 8 rad/s（样本峰值 6.3 rad/s）。
- **跟踪修正速度**：`tracking_correction_speed`（m/s，默认 0.08，0 关闭）。仅在 ACTIVE 期间，Mapper 用设备自身速度检查相邻两帧的位移，速度解释不了的部分（光学重定位）以不超过该速度补入，最终位置仍精确收敛到实测值。接管、暂停、Recenter、断流及设备失效时清零；HOLD 与臂长标定使用原始位姿；旧 Quest 包没有速度，不受影响。Quest 3 原生样本离线结果：正常胸前动态挥动（峰值 2.08 m/s）P95 偏差 0.00 mm、P99 偏差 0.57 mm（HMD 全程 0.00 mm）；第 28–30 帧 24 mm 跳变单帧步长由 18.67 mm 压至 0.52 mm（约 0.06 m/s），约 308 ms 平滑补完，无可见抽动。

## 台架标定

1. 固定实际腕点，在同一跟踪原点内，分别绕至少两个不平行的轴缓慢翻转手柄。每侧可单独截取一段。下列命令打印两侧原始轨迹半径、RMS、激励条件、标定后 RMS 与可复制的 YAML。以虚拟腕点 RMS 小于 5 mm 验收。CSV 改用 `--csv frames.csv`，时间相对本次录制起点。

   ```bash
   rosrun wheel_arm_abs_vel calibrate_grip_to_wrist_offset.py --bag wrist.bag --side left --start 2 --end 18
   ```

2. 默认人机位置比例为 1。使用选定机器人的实际 T 形臂展核对 `nominal_arm_span_m`。需要适配时，操作员在未接管或已暂停时双臂侧平举并保持三个设备有效。服务按虚拟腕点水平间距中位数计算比例，记录响应中的实测跨度、原始与生效比例。标定比例范围为 0.85–1.20，在下次建立手臂锚点时采用。

   ```bash
   rosservice call /rigid_teleop/calibrate_arm_scale "{reset_to_unity: false, sample_duration_sec: 2.0}"
   rosservice call /rigid_teleop/calibrate_arm_scale "{reset_to_unity: true, sample_duration_sec: 0.0}"
   ```

3. 在台架上逐轴正反向扫速，每个方向采集多档稳态速度。记录 rad、rad/s 和**关节侧实测 Nm**。使用电流估算力矩时先依据实物转矩常数、减速比、符号完成转换。工具按该机型完整 URDF 逐帧扣重力，在稳态段拟合非负库仑与黏性系数。默认 `v0=0.05 rad/s`，`eta=0.65`，参数上限为 0.85。核查每轴双向样本数、R² 和残差后，再把输出配置用于摩擦 A/B。随仓刚体配置中的摩擦系数和比例均为零。

   ```bash
   rosrun wheel_arm_abs_vel identify_rnea_friction.py sweep.bag --robot-version "$ROBOT_VERSION" --topic /sensors_data_raw
   ```

## 录包与重放

在接管前启动录包，保留首次锚点、工况标记、力矩和传感器源时间。现场硬件可同时记录电机电流。开启 `record_acceptance:=true` 时，IK 的分层观测和正式参考镜像以 500 Hz 输出，控制器额外发布同拍动力学输入。

```bash
rosbag record --lz4 -O rigid.bag /wheel_arm/vr_rigid_frame /wheel_arm/rigid_teleop_target /wheel_arm/rigid_anchor /wheel_arm/rigid_joint_limits /velocity_ik_shadow/phase1_layers_v1 /velocity_ik_shadow/reference /whole_body_velocity_ik/reference/shm_mirror /whole_body_velocity_ik/reference/execution_owner/shm_mirror /joint_cmd /sensors_data_raw /dynamics/backend_id /dynamics/applied_torque /dynamics/torque_limited /dynamics/rate_limited /dynamics/rigid_replay_input /sensor_data_motor/motor_cur /rigid_teleop/scenario
```

重放 Quest 标准 66 列 CSV 时，仿真入口追加 `peer_ip:=127.0.0.1`。在本机 10019 响应真实接收器的 UDP 握手，按源 `pose_time_ns` 发包。5 s 静止引导段把接管提前至真实样本之前。暂停与恢复时间相对于真实首帧，倍速运行会同步缩放速度和间隔。

```bash
rosrun wheel_arm_abs_vel replay_quest_native_csv.py frames.csv --mode udp --preroll 5 --engage-at -3.5 --xb-at 30 --xb-at 32 --output replay.json
rosrun wheel_arm_abs_vel replay_quest_native_csv.py frames.csv --mode report --output native.json
```

停止录包后，下面两条命令先对录下的控制器输入独立调用生产 `RneaBackend`，再将其与实际执行后端、同一时刻的参考和光学事件对齐。离线计算使用录下的控制器周期、同拍测量及已受理的加速度。WBC 仿真期间可保持 `/dynamics/rnea_shadow=false`。若实机使用自定义刚体 RNEA YAML，应作为离线工具第四个参数传入。

```bash
rosrun wheel_arm_abs_vel replay_rigid_rnea rigid.bag "$ROBOT_VERSION" offline-rnea.csv
rosrun wheel_arm_abs_vel replay_quest_native_csv.py frames.csv --mode report --bag rigid.bag --replay-metadata replay.json --rnea-csv offline-rnea.csv --event-frame 29 --output closed-loop.json
```

## 七项验收

可在录制时通过 `/rigid_teleop/scenario`（`std_msgs/String`）写入 JSON。每条新标记结束上个窗口，`{"case":0}` 结束最后一段。也可在 YAML 的 `windows` 中标注相对各 bag 起点的秒数。下例中的时间和臂侧应换成实际采集记录。每种配置单独录包时，可在窗口内写 `bag: ratio035.bag`，路径相对于命令行首个 bag 的目录。

```yaml
windows:
  - {case: 1, variant: static, start_s: 4.2, end_s: 35.5, no_squeal_observed: true}
  - {case: 3, variant: ratio035, bag: ratio035.bag, arm: left, start_s: 10.0, end_s: 23.0}
  - {case: 5, variant: linear, arm: right, axis: y, drive_joint: 5, start_s: 40.0, end_s: 76.0}
```

| 用例 | 要录的工况及参数 | 主要证据 |
| --- | --- | --- |
| 1 | `static`，窗口从接管首帧延续超过 30 s。操作者听检后填 `no_squeal_observed` | 精确首帧锚点、双手实测静止位置和姿态 RMS、力矩限幅与听检 |
| 2 | `waist`，双手固定，实际完成腰 X、Z、Pitch、双向 Yaw 行程 | 世界系参考和测量 FK 的 P50/P95，实际腰部运动 |
| 3 | `ratio0`、`ratio035`、`ratio1`，同侧 `arm`，慢速 1 Hz 多轴翻腕 ±45° | 每帧刚体 TCP 几何、实测轨迹、姿态、J1–J3 峰速及肘位移 |
| 4 | `clutch`、`deadband`、`bend0`、`bend45`、`bend90`、`release` | HMD 低头和偏航激励、实际腰部四维、Roll 串扰及解除连续性 |
| 5 | `linear`（1–5 Hz）及 `large`（2–4 Hz、35°–60°）。指定 `arm`、世界旋转 `axis`；线性段用 `drive_joint` 指明该臂驱动轴 | 原始 grip→实测与正式 FK→实测的频响、相干度、滞后，18 轴速度及加速度撞限比例，J3 与肩肘代偿 |
| 6 | `off`、`on` 各 30 s，1–3 cm/s 往复，指定 `arm` 和 `joint`（1–7）；`static_off`、`static_on` 分别记录静止段 | 实测误差、换向速度及力矩尖峰、静止底噪、40 Hz 以上电流 RMS |
| 7 | `joint_limit`、`workspace`、`left_loss`、`right_loss`、`hmd_loss`、`recenter`、`pause_resume`。遮挡段包括恢复后至少 200 ms | 主 QP 返回码、有界制动和恢复、未遮挡部分继续运动、epoch 与 X+B 上升沿 |

工作空间球壳若采用实测几何，可以标明 `arm`、世界系 `shell_center_m` 和 `shell_radius_m`。未提供几何时使用录下的 reach pressure 验证确实接近边界。现场测量容差可用 `measurement_tolerance` 为离合静止行程显式指定，取值单位同被验通道（m 或 rad）。频响需包含 1、2、3、3.91、5 Hz 的充分周期。只在确认没有高频啸叫后才填写肯定的听检结果。

```bash
rosrun wheel_arm_abs_vel evaluate_rigid_teleop_bag.py rigid.bag --manifest windows.yaml --output-dir results
```

报告生成 `acceptance.md`、`acceptance.json`。窗口、配对信号、所需激励或人工听检缺失时，对应项显示 `NOT_TESTED`。记录到超限时显示 `FAIL`，程序返回 1。没有标注工况的 bag 仍可依据按钮、epoch 和显式有效位识别暂停恢复、重定位及遮挡。ROS 接收戳、同主机单调时钟和硬件报告的头显时钟分别处理。
