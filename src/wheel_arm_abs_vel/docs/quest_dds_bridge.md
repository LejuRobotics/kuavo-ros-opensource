# Quest3 QRT1 DDS → ROS1 刚体遥操桥接说明

本包通过 `quest_dds_rigid_bridge_node` 订阅 `leju-robot-core`（分支 `zhongxu/feat/quest-qrt1-protocol`）发布的 CycloneDDS 话题 `rt/teleoperation/quest/motion_frame`（`leju::msg::dds_::QuestMotionFrame_`），将其转换为刚体控制器入口话题 `/wheel_arm/vr_rigid_frame`（机器人坐标轴 `+X前 +Y左 +Z上`）与 `/quest_joystick_data`，直接驱动整套刚体遥操控制器（`dual_mode_grip` 双模式按键表 + 500 Hz 刚体 QP + 可选 21D 底盘可达性）。

## 1. 启动方式

1. 在 `leju-robot-core` 侧（分支 `zhongxu/feat/quest-qrt1-protocol` ≥ `b9e9d961`）启动 Quest3 QRT1 网关，配合 `quest3-shared10019-reconnectfix.apk`（共享 **UDP `10019`** + `11050–11060` 发现广播）：
   ```bash
   leju_teleoperation_quest3_gateway --domain 0 --device-ip <QUEST_IPV4>
   ```
2. 在本仓库启动刚体控制器（`input_source:=quest_dds`）：
   ```bash
   roslaunch wheel_arm_abs_vel quest_dds_rigid_controller.launch \
     robot_version:=62 real:=false dds_domain_id:=0 \
     enable_reachability_base:=true base_locked:=false
   ```

## 2. 桥接层核心语义保障

- **IDL 线上兼容**：`idl/leju_qrt1/` 从 `leju-robot-core` (`zhongxu/feat/quest-qrt1-protocol`, `f2e426f4`) 原样同步，使用同版 CycloneDDS 0.10.2 `idlc -l cxx` 生成 `leju::msg::dds_::QuestMotionFrame_`，订阅 QoS 对齐 `leju::dds::kSensorsQos`（`KEEP_LAST(5)`、`BEST_EFFORT`、`VOLATILE`）。
- **坐标变换**：按 OpenXR 右手地面系（`+X右 +Y上 +Z后`、`xyzw`）→ 机器人系（`+X前 +Y左 +Z上`）做 `(-z, -x, y)` 与 `(w, -qz, -qx, qy)` 转换并归一化，逐设备独立保留 `pose_valid` / `velocity_valid`。
- **时钟与断流重连**：订阅端采用主机 `CLOCK_MONOTONIC` 重采 `receive_time_ns`，不将 `header.stamp` 墙钟或 Quest 时钟直接相减；检测到 QRT1 网关重连（序号归零/重启或主机断流 `> 0.35 s`）或参考空间/源 `tracking_epoch` 变化时，自动递增下游 `tracking_epoch` 并清空旧按键快照，强制 `rigid_controller_mapper_node` 安全进入 `CONTROL_HOLD`。
- **`input.valid == false` 防误松手**：针对 QRT1 `DETACHED` 或短时丢输入占位全零：
  - 立即将摇杆 `stick_x / stick_y` 置零（防止底盘或折叠臂误漂移）；
  - 短时（默认 `<= 150 ms`）保持 `grip / trigger / pressed / touched`，不伪造按键松开边沿（如误触发 `B`/`Y` 单击）也不松开夹爪；
  - 持续失效（`> 150 ms`）安全清零 `grip` 和按键使对应手臂平稳进入 `arm_release_hold`（保持姿态与夹爪开合），同时保留 `trigger` 开合度。
