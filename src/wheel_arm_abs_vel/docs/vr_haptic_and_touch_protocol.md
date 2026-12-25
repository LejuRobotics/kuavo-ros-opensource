# Quest 3 & PICO 4 刚体遥操作客户端对接说明（按键、触摸与震动协议）

机器人端（`kuavo-ros-control` `dev` 及 PICO v248 对接分支）已完成 **01~06 全套双模握把按键状态机**、**作业底盘联动开关（`双 Grip + 单击 X`，默认关闭）**、**PICO 电容触摸字段兼容解析**、**通信断流实时看门狗**以及 **Quest（`15170` 现存通道 + `10019` QRT1 通道双发）/ PICO（`12345`）下行震动实时推送**。

---

## 一、两端工作量速览

| 平台 | 通信通道 | 上行（VR → 机器人）需改项 | 下行（机器人 → VR）需改项 |
| :--- | :--- | :--- | :--- |
| **Quest 3** | UDP `10019`（`QRT1` `quest_teleop.proto`）<br />+ UDP `15170`（`robot_state.proto`） | **无需改动**（120 Hz 位姿/速度、摇杆/扳机/握把、`X/Y/A/B` 按下与电容触摸 `first_touched` / `second_touched` 均已就绪） | 1. **现存 APK 免改即震**：机器人端已自动在 `15170` 端口 `RobotState.arm_force_feedback` 中以 100 Hz 合成全部脉冲包络（与接触力取最大值），现存 APK 开箱即震；<br />2. **新版 APK 结构化升级**：读取 `10019` `ReceiverStatus.haptic`（字段 `3`）按 `event_seq` 去重播放，并增加 **1.0 s 断链本地长震兜底**。 |
| **PICO 4** | UDP `12345`（`PDT1 v1` + `body_tracking_extended.proto` + `pico_diagnostics.proto` + `voice_prompt_command.proto`） | 经 `6/0 ↔ 7/0`（`pico_diagnostics.RigidProfile`）协商后在流 `1/4` 上行 `VRData.rigid_frame = 10`（含 `sync_sequence = 13`）与 `ControllerState`（`primary_touch = 8`、`secondary_touch = 9`、`input_generation = 14`、`input_valid = 15`）；手动 IP 在 `1/3` 收发 `teleop_command = 8` / `teleop_response = 9` | 全部下行封装 **80 字节 PDT1 固定头**并原样回填 16 字节会话 UUID：会话进入活跃态后（手动 IP 收到 `START` 后）在 `1/3` `RobotData` 下发 `optional HapticCommand haptic = 6` 与 `optional .pico_protos.VoicePromptCommand voice = 7`（线格式与 APK 完全一致；无事件时每 `100 ms` 发空 `robot_data {}` 维持心跳），并在 `4/0` 回传收帧进度及经 `2/0 ↔ 3/0` 拟合的单向时延 |

---

## 二、Quest 3 端对接明细（`quest_teleop.proto` + `15170` 兼容说明）

### 1. Protobuf 增量定义（`10019` `QRT1` 通道）

```protobuf
message HapticCommand {
  uint64 event_seq = 1;    // 会话内严格单调递增序号（从 1 开始；仅当 event_seq > last_seq 时执行一次）
  uint32 hand_mask = 2;    // 目标手柄位掩码：1=左手，2=右手，3=双手
  uint32 pattern = 3;      // 波形枚举：1=短震1次，2=短震2次，3=轻短震1次，4=轻短震2次(联动开)，5=强短震2次(拒绝/限位)，6=长震1次(急停/追踪丢失/通信故障)
  float amplitude = 4;     // 归一化振幅 [0.0, 1.0]
  uint32 pulse_ms = 5;     // 单次脉冲时长 (ms)
  uint32 gap_ms = 6;       // 多脉冲间隔时长 (ms，pulse_count > 1 时生效)
  uint32 pulse_count = 7;  // 脉冲次数 (1 或 2)
  uint32 priority = 8;     // 优先级：0=确认，1=告警/限位，2=故障/急停（高优先级立即抢占低优先级）
  string reason = 9;       // 诊断标签（如 mode_work, base_linkage_on, base_linkage_off, fold_enabled, soft_stop, tracking_loss, comm_fault）
}

message ReceiverStatus {
  uint64 last_tx_seq = 1;
  bool takeover_active = 2;
  HapticCommand haptic = 3; // 新增：最新手柄震动指令
}
```

### 2. Quest 接收与兼容防重逻辑

- **未升级 APK**：直接通过现有 `15170` 端口 `RobotState.arm_force_feedback.max_force[0..1]`（`0~255`）接收接触力与按键脉冲包络，无需改 APK 即可震动。
- **升级后 APK**：若客户端已启用 `10019` `ReceiverStatus.haptic` 结构化脉冲播放，在本地播放 `ReceiverStatus.haptic` 脉冲期间以 `max(脉冲振幅, arm_force_feedback / 255.0)` 驱动马达即可避免重复叠加。

---

## 三、PICO 4 企业版 v248 端对接明细（`body_tracking_extended.proto` + `pico_diagnostics.proto` + `voice_prompt_command.proto`）

> 协议源文件位于 `src/manipulation_nodes/pico-body-tracking-server/protos/`；Python 绑定统一在支持 `proto3 optional` 且兼容 `protobuf 4.x/5.x` 的环境（如 `ubuntu-dev-26` 容器内的 `protoc 3.21.12`）运行 `bash src/manipulation_nodes/pico-body-tracking-server/gen_proto.sh` 重新生成并同步（实机系统全局 Python 须安装 `protobuf >= 4.21`，`whole_body_ik_runtime.sh` 会设置 `PYTHONNOUSERSITE=1`）。
> 说明：关于 `301` 停止确认语音，当前与 Quest 现状保持一致——`rigid_controller_mapper_node` 发出 `/stop_robot` 指令同拍即触发 `301` 并由 PICO 网关立即转发，尚未等待底层控制器停稳回执。

```protobuf
import "voice_prompt_command.proto";

message VRData {
  Header header = 1;
  optional FullBodyData full_body = 2;
  optional UpperBodyData upper_body = 3;
  optional ControllerData controller = 4;
  optional RobotData robot_data = 5;
  optional VrCommandData vr_command = 6;
  optional DelayDiagnosticCommand delayed_diagnosis_command = 7;
  optional TeleopCommand teleop_command = 8;    // 手动 IP START/END 指令
  optional TeleopResponse teleop_response = 9;  // 单独回 header + teleop_response (responder_id="lower_machine")
  optional RigidTeleopFrame rigid_frame = 10;   // 三刚体位姿帧（流 1/4）
}

message ControllerState {
  bool primary_button = 1;               // 左手 X 按下 / 右手 A 按下
  bool secondary_button = 2;             // 左手 Y 按下 / 右手 B 按下
  bool grip_button = 3;
  bool trigger_button = 4;
  double grip_value = 5;                 // 侧握把模拟量 [0.0, 1.0]
  double trigger_value = 6;              // 食指扳机模拟量 [0.0, 1.0]
  repeated double thumbstick = 7;        // [x, y] 范围 [-1.0, 1.0]
  optional bool primary_touch = 8;       // 左手 X / 右手 A 电容轻触态
  optional bool secondary_touch = 9;     // 左手 Y / 右手 B 电容轻触态
  optional bool trigger_touch = 10;
  optional bool thumbstick_touch = 11;
  optional bool thumbrest_touch = 12;
  optional bool thumbstick_button = 13;
  optional uint64 input_generation = 14; // 须等于 RigidTeleopFrame.sync_sequence
  optional bool input_valid = 15;        // 同侧位姿有效且 input_valid=true 时才采纳输入
}

message HapticCommand {
  uint64 event_seq = 1;
  uint32 hand_mask = 2;                  // 1=左手，2=右手，3=双手
  uint32 pattern = 3;                    // 1~6，按整行参数填写
  float amplitude = 4;                   // [0.0, 1.0]
  uint32 pulse_ms = 5;
  uint32 gap_ms = 6;
  uint32 pulse_count = 7;
  uint32 priority = 8;                   // 0=确认，1=告警/限位，2=故障/急停
  string reason = 9;
}

message RobotData {
  ItemMassForceResponse item_mass_force_response = 1;
  repeated double motor_cur = 2;
  repeated double eef_cur = 3;
  ControlMode control_mode = 4;
  optional DelayedDiagnosisResult delayed_diagnosis_result = 5;
  optional HapticCommand haptic = 6;                    // 下行手柄触觉震动指令
  optional .pico_protos.VoicePromptCommand voice = 7;   // 下行头显语音播报指令（独立包名防符号冲突，线格式与 APK 一致）
}
```

---

## 四、震动播放规范、标准波形表与通信断链触发机制（Quest & PICO 通用）

### 1. 客户端播放与断链本地兜底 4 条规则

1. **严格序号去重**：仅执行 `event_seq > last_haptic_seq` 的事件；重连或新建会话时清零 `last_haptic_seq`。
2. **高优先级抢占**：`priority == 2`（急停 / 追踪丢失 / 通信故障）必须立即打断并覆盖正在播放的 `priority 0/1` 脉冲。
3. **双脉冲时序**：当 `pulse_count == 2` 时，播放第 1 段 `pulse_ms`（振幅 `amplitude`）→ 静默 `gap_ms` → 播放第 2 段 `pulse_ms`。
4. **物理断链本地自触发兜底（关键异常处理）**：
   - **链路仍通 / 上行抖动 / 追踪丢失**：机器人端看门狗检测到上行帧超时（`comm_fault`）时，默认双模握把配置（`hold_on_stream_loss=false`）会在 `timeout` 处立即锁定底盘并释放双臂跟随，若连续 `1.0 s` 仍未恢复则下发 `voice_code=303` 语音告警（旧兼容配置 `hold_on_stream_loss=true` 会直接切入 `CONTROL_HOLD` 并下发 `pattern=6` 长震）；追踪丢失（`tracking_loss`）与软急停（`soft_stop`）均下发高优先级事件。
   - **Wi-Fi 彻底断链 / 机器人离线（下行 UDP 包物理无法送达头显）**：**VR 客户端必须运行本地接收看门狗**——在活跃会话期间，若连续 **`1.0 s`** 未收到机器人下行包（Quest 连续丢失 2 帧 `0.5 s` `ReceiverStatus` 心跳，或 PICO 连续 `1.0 s` 未收到 `RobotData`）或 socket 发送报错，**VR 客户端立即在本地自触发 1 次双手长震**（`hand_mask = 3, amplitude = 0.95, pulse_ms = 380, pulse_count = 1`，每次断链仅触发 1 次，恢复收包后复位）。

### 2. 标准波形与触发场景全表（`pattern = 1 ~ 6`）

| `pattern` | 波形名称 | `amplitude` | `pulse_ms` | `pulse_count` | `gap_ms` | `priority` | 机器人触发场景（`reason`）与目标手（`hand_mask`） |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| `1` | 短震 1 次 | `0.65` | `70 ms` | `1` | `0` | `0` | 切入 `Move` 移动模式（`mode_move`，双手 `3`）；腰胸/折叠臂跟随锁定（`fold_locked`，左手 `1`） |
| `2` | 短震 2 次 | `0.65` | `70 ms` | `2` | `70 ms` | `0` | 启动接管 / 切入 `Work` 作业模式（`mode_work`，双手 `3`）；腰胸/折叠臂跟随开启（`fold_enabled`，左手 `1`） |
| `3` | 轻短震 1 次 | `0.35` | `50 ms` | `1` | `0` | `0` | **作业底盘联动已关闭**（`base_linkage_off`，**双手 `3`**）；灵巧手切换手势成功（`gesture_next` / `gesture_prev`，右手 `2`） |
| `4` | 轻短震 2 次 | `0.35` | `50 ms` | `2` | `60 ms` | `0` | **作业底盘联动已开启**（`base_linkage_on`，**双手 `3`**） |
| `5` | 强短震 2 次 | `0.78` | `65 ms` | `2` | `60 ms` | `1` | 操作被拒（`mode_rejected` / `base_linkage_rejected` / `fold_rejected` / `gesture_rejected`）；臂/腰/底盘到达限位（`arm_limit_left` 左 `1`、`arm_limit_right` 右 `2`、`torso_limit` / `base_limit` 双手 `3`，限频 `≥ 0.65 s`） |
| `6` | 长震 1 次 | `0.95` | `380 ms` | `1` | `0` | `2` | 按下 `X + Y` 软件急停（`soft_stop`，双手 `3`）；旧兼容模式 `hold_on_stream_loss=true` 下的追踪丢失 / 通信超时（默认 `hold_on_stream_loss=false` 下通信断流 1.0 s 与追踪丢失 0.35 s 仅下发纯语音，彻底断链由 VR 端 1.0 s 看门狗本地自触发长震） |

---

## 五、附：双模按键联调自测清单（完整对齐版）

| 编号 | 手柄操作 | 机器人预期行为 | 预期手柄震动反馈 |
| :---: | :--- | :--- | :--- |
| **01** | 同时按下 **`X + A`**（无需先按侧边 `Grip`） | 启动接管 / 原点重标定，默认进入 `Work` 作业模式 + 腰胸锁定 + 作业底盘联动**关闭**（未捏 `Grip` 时机械臂保持静止待命，捏下 `Grip` 后平滑跟随） | 双手短震 2 次（`mode_work`，`pattern=2`） |
| **02** | 单击右手 **`B`** | `Work` ↔ `Move` 模式切换（摇杆未回中或底盘移动中拒绝切换） | 切 `Move` 双手短震 1 次（`1`）；切 `Work` 双手短震 2 次（`2`）；被拒双手强短震 2 次（`5`） |
| **03-A** | `Work` 模式下，**双侧 `Grip` + 单击左手 `X`** | **切换作业底盘自动联动开关（默认关闭）**；开启后在 `Work` 模式下按住双侧 `Grip` 允许底盘随大范围伸手自动协同（`Move` 模式下按此键拒绝） | **开启：双手轻短震 2 次（`base_linkage_on`，`pattern=4`）**；<br />**关闭：双手轻短震 1 次（`base_linkage_off`，`pattern=3`）**；<br />`Move` 下被拒：双手强短震 2 次（`5`） |
| **03-B** | `Move` 模式下，按住双侧 `Grip` + 推左摇杆 `XY` / 右摇杆 `X` | 手动摇杆驱动移动底盘前后平移与旋转（松开任一侧 `Grip` 底盘即停） | 到达限位时双手强短震 2 次（`5`） |
| **04** | `Work` 模式下，**双侧 `Grip` + 单击左手 `Y`**；解锁后推右摇杆上下 | 开启/锁定腰胸跟随；解锁时推右摇杆上下控制躯干升降（回中自动定高） | 开启左手短震 2 次（`2`）；锁定左手短震 1 次（`1`）；锁腰推杆或到限位双手强短震 2 次（`5`） |
| **05** | 单/双侧 `Grip` 配合食指 `Trigger`；双侧 `Grip` + 轻触 `Y+A` / `Y+B` `0.25 s` | 捏 `Grip` 手臂跟随、扳机控末端开合，松 `Grip` 冻结姿态与抓取开度；轻触切灵巧手手势 | 切手势成功右手轻短震 1 次（`3`）；二指夹爪等不支持时右手强短震 2 次（`5`） |
| **06** | 任意时刻同时按下左手 **`X + Y`**；或拔网线/遮挡追踪模拟异常 | `X + Y` 立即触发 `/stop_robot` 软急停并切 `CONTROL_HOLD`；默认 `hold_on_stream_loss=false` 下，通信断流在 `timeout` 处锁底盘并释放双臂跟随、`1.0 s` 播报 `303`，追踪丢失 `0.35 s` 播报 `304~306`（`hold_on_stream_loss=true` 兼容模式下才直接切 `CONTROL_HOLD`） | 软急停为双手长震 1 次（`380 ms`，`pattern=6`）+ 语音 `301`；默认模式下断流与丢追由机器人播报纯语音 `303` / `304~306`（物理彻底断链由 VR 本地 1.0 s 看门狗自触发 `380 ms` 长震） |

---

## 六、头显语音播报协议（Quest UDP `15170` 与 PICO v248 UDP `12345` 共用码表）

复用现有 **UDP `15170`**（`robot_state.proto` → `RobotState`），在 `arm_force_feedback = 5` 之后新增独立可选字段 `voice = 6`（旧版客户端自动忽略未知字段）：

```protobuf
message VoicePromptCommand {
  uint64 event_seq = 1;    // 单调递增序号（PICO 会话内从 1 递增；Quest 跨重启取单调纳秒时间戳；仅新语音事件递增，用于去重）
  uint32 voice_code = 2;   // 语音事件码（0 = 不播报）
  uint32 priority = 3;     // 0=状态切换，1=操作失败，2=停止/异常/恢复
  bool interrupt = 4;      // true = 立即打断当前播报并清空待播队列
  uint32 ttl_ms = 5;       // 有效期 (ms)，默认 2000，超时丢弃
  string reason = 6;       // 事件标签（用于日志排查）
}

message RobotState {
  Header header = 1;
  EndEffectorState ee_state = 2;
  JointState joint_state = 3;
  ItemMassForceResponse item_mass_force_response = 4;
  optional ArmForceFeedback arm_force_feedback = 5;  // 已有：力反馈与手柄震动
  optional VoicePromptCommand voice = 6;             // 新增：头显语音播报
}
```

### 1. 机器人端发送与防抖机制

- **即推 + 1.5 s 重发**：Quest 端由 `robot_state_server_velocity.py` 经 UDP `15170` 异步推送；PICO 端由 `monitor_pico.py`（`pico_input/feedback.py`）经 UDP `12345` 即时推送（高优额外在 `30 ms / 100 ms` 突发补发），两者均在 `1.5 s` 内随周期包重发同一 `event_seq` 防丢包。
- **与震动完全解耦**：高频震动（`voice_code = 0`，如限位、手势、复位）不会覆盖重发窗口内的 `voice`；纯语音事件（`pattern = 0`，如 `304~308` 与摇杆/扳机缺握把 `205`）不触发手柄震动。
- **3 秒源头防抖**：`201~205` 在映射节点（`rigid_controller_mapper_node`）与网关发送端（Quest `robot_state_server_velocity.py` / PICO `monitor_pico.py`）均按 `voice_code` 独立做 `3.0 s` 防抖；`102~108` 正常切态不节流。

### 2. 机器人端已适配事件码表

| `voice_code` | `priority` | `interrupt` | 触发场景 |
| :---: | :---: | :---: | :--- |
| `102` | `0` | `false` | `X + A` 全身准备确认（作业模式、底盘联动关闭、折叠臂锁定） |
| `103` | `0` | `false` | 右手 `B` 切移动模式 |
| `104` | `0` | `false` | 右手 `B` 切作业模式 |
| `105` | `0` | `false` | 作业模式底盘停稳时，双侧握把 + `X` 开启底盘联动 |
| `106` | `0` | `false` | 作业模式底盘停稳时，双侧握把 + `X` 关闭底盘联动 |
| `107` | `0` | `false` | 作业模式双侧握把 + `Y` 开启折叠臂 |
| `108` | `0` | `false` | 作业模式双侧握把 + `Y` 锁定折叠臂 |
| `201` | `1` | `false` | 头显位姿无效时按 `X + A` |
| `202` | `1` | `false` | `X + A` 解锁失败 |
| `203` | `1` | `false` | 底盘未停稳时尝试切换联动 / 切换模式 |
| `204` | `1` | `false` | 移动模式下尝试切换底盘联动或折叠臂 |
| `205` | `1` | `false` | 未按对应侧握把时发起切换、推杆或食指扳机控制 |
| `301` | `2` | `true` | `X + Y` 软件停止确认 |
| `303` | `2` | `true` | 活跃会话通信中断（`>= 1.0 s` 超时） |
| `304` / `305` / `306` | `2` | `true` | 左手 / 右手 / 头显跟踪连续丢失（`>= 0.35 s`） |
| `307` | `2` | `false` | 仅在触发过 `303` 后重新恢复通信 |
| `308` | `2` | `false` | 仅在触发过 `304~306` 后三路全部恢复 |
