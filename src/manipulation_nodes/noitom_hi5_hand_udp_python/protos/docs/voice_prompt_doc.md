# 头显语音播报协议（UDP 15170）

机器人 → Quest 单向。复用 `robot_state.proto` 的 `RobotState`，与力反馈（手柄震动）同包、
字段解耦。机器人只下发**事件码**，Quest 端按 `voice_code` 映射本地音频/TTS。

```text
QuestControlFSMNode.cpp (C++, 独立进程)
        |  publish /quest3/voice_prompt  (kuavo_msgs/VoicePromptEvent)
        v
+-------------- robot_state_server.py (Python, 20Hz) --------------+
| VoicePromptSlot  -- event_seq / pending / expire_at(monotonic)  |
|        | snapshot()                                            |
|        v                                                       |
| mount_voice()  ->  RobotState.voice                            |
|        |                                                       |
|        v                                                       |
| UDPServer.broadcast()                                          |
+------------------------------+---------------------------------+
                               | UDP 15170
                               v
                       Quest APK (按 voice_code 播报)
```

图中最上面的 `publish` 一环当前不存在：仓库里只有 `/quest3/voice_prompt` 的订阅方，
没有发布方。补上发布方之前 `RobotState.voice` 恒为空，头显不会有任何播报。

## 数据来源

| 项 | 值 |
| --- | --- |
| 协议 | UDP `15170`，`protos/robot_state.proto` 的 `RobotState.voice` |
| 生产入口 | ROS 话题 `/quest3/voice_prompt`（`kuavo_msgs/VoicePromptEvent`） |
| 机器人侧实现 | `scripts/voice_prompt_slot.py`（事件槽）+ `scripts/robot_state_server.py`（20Hz 下发） |
| 轮臂变体 | `src/wheel_arm_abs_vel/scripts/robot_state_server_velocity.py`（同一 15170 协议的第二份实现） |
| 接收端 | Quest APK（按 `voice_code` 播报） |

## Protobuf 结构

```protobuf
message VoicePromptCommand {
  uint64 event_seq = 1;   // 单调递增序号（单调时钟派生，跨进程重启不回退）
  uint32 voice_code = 2;  // 语音事件码（0 = 不播报）
  uint32 priority = 3;    // 0=状态切换，1=操作失败，2=停止/异常/恢复
  bool interrupt = 4;     // true = 立即打断当前播报并清空待播队列
  uint32 ttl_ms = 5;      // 有效期 (ms)，默认 2000，接收端本地计时
  string reason = 6;      // 事件标签（仅用于日志排查）
}

message RobotState {
  Header header = 1;
  EndEffectorState ee_state = 2;
  JointState joint_state = 3;
  ItemMassForceResponse item_mass_force_response = 4;
  optional ArmForceFeedback arm_force_feedback = 5;
  optional VoicePromptCommand voice = 6;   // 本协议
}
```

字段名、编号、类型不可改（接收端按号解析）。

## ROS 接口

`kuavo_msgs/VoicePromptEvent.msg`（**不含 `event_seq`**，序号由机器人侧独占维护）：

```text
uint32 voice_code
uint32 priority
bool   interrupt
uint32 ttl_ms
string reason
```

```bash
# 手工注入一条事件
rostopic pub -1 /quest3/voice_prompt kuavo_msgs/VoicePromptEvent \
  "{voice_code: 102, priority: 0, interrupt: false, ttl_ms: 2000, reason: 'manual test'}"
```

## 发送机制

1. **单槽、最后写入胜出，但高优事件有最小帧保护**：`voice_code` 合法的新事件替换
   pending，`event_seq` 取单调时钟纳秒值（同一时刻连发也保证严格递增），重发窗口重置。
   用单调时钟而不是自增计数器，是为了让机器人进程重启后序号不回退——接收端按
   `event_seq > last_voice_seq` 去重，序号回退会让新事件被当成重复丢掉。
   例外：在途事件的 `priority` 更高、且还没发满 2 帧时，新事件进推迟槽（只留一个，
   后到覆盖先到），等它发满 2 帧再提上来。否则同一次状态联动里后发的低优提示会把
   `301` 挤掉，一帧都发不出去；若接收端开着静音，被挤上去的低优提示也不会播。
2. **立即 + 1.5s 重发**：新事件在下一个 20Hz tick 就下发，并在随后 1.5s 内每帧携带
   **同一** `event_seq` 重发，抗 UDP 丢包。
   `ttl_ms` 只约束接收端的排队时长，由接收端本地计时；它与机器人侧的 1.5s 重发
   窗口没有关系，两个数值不要混用。

3. **`voice_code = 0` 不覆盖**：不递增序号、不替换 pending、不刷新窗口。高频力反馈
   （震动）链路因此不会打断语音重发。
4. **保证强度**：间隔 ≥ 1 个实际 tick 的事件必达；同一 tick 间隔内连续到达的多个事件
   按单槽覆盖，只有最后一个会被发出（20 条/秒是固有上限）。高优事件按上一条的规则
   至少先发 2 帧，不受这条覆盖。
5. **除 `voice_code` 外，参数越界一律 clamp，不丢事件**：

   | 参数 | 越界行为 | 理由 |
   | --- | --- | --- |
   | `voice_code` | `0`、`1~99`、三区间之外、类型错 → **丢弃** | `0` 是「无事件」占位；有效区间只有 100~108 / 201~205 / 301~308，其余接收端不播 |
   | `priority` | 整数越界 → clamp 到 `[0,2]`；类型错 → 回落 `0` | 丢弃会把 `301「机器人已停止」`这类安全播报整条吞掉 |
   | `ttl_ms` | 越过 `1~60000` → 回落 `2000` | 同上 |
   | `reason` | 字符 ≤ 64 且 UTF-8 字节 ≤ 256；孤立代理字符清掉 | 防止 protobuf 赋值抛异常吞掉整条事件 |

   越界一律 clamp/回落，不打日志、不抛异常（事件槽只负责协议，告警是调用方的事）。

## 事件码表

| `voice_code` | `priority` | `interrupt` | 触发方 | 场景 | 文案 |
| --- | --- | --- | --- | --- | --- |
| `100` | 0 | false | Quest / 集成 | 首次启动进入遥操 | 请先Meta键标定后，按下X + A解锁 |
| `101` | 0 | false | Quest | Meta 键标定完成 | 已标定完成 |
| `102` | 0 | false | 机器人 | `X + A` 全身准备确认 | 已就绪，作业模式，底盘联动关闭，折叠臂锁定 |
| `103` / `104` | 0 | false | 机器人 | 右手 `B` 切移动 / 作业模式 | 移动模式 / 作业模式 |
| `105` / `106` | 0 | false | 机器人 | `双侧扳机 + X` 开 / 关底盘联动 | 底盘联动已开启 / 已关闭 |
| `107` / `108` | 0 | false | 机器人 | 作业模式 `双侧扳机 + Y` 开 / 锁折叠臂 | 折叠臂已开启 / 已锁定 |
| `201` | 1 | false | Quest / 机器人 | 标定失败 | 标定失败，请检查VR |
| `202` | 1 | false | 机器人 | `X + A` 解锁失败 | 解锁失败 |
| `203` | 1 | false | 机器人 | 底盘未停稳 | 请先停稳底盘 |
| `204` | 1 | false | 机器人 | 移动模式下尝试切换 | 请先切换到作业模式 |
| `205` | 1 | false | 机器人 | 未按对应侧扳机 | 请按住对应侧扳机 |
| `301` | 2 | **true** | 机器人 | `X + Y` 软件停止确认 | 机器人已停止 |
| `302` | 2 | **true** | Quest / 集成 | 按下 `X + Y` 后 500ms 未收到 301 | 停止未确认，必要时使用实体急停 |
| `303` | 2 | **true** | 机器人 / Quest 本地 | 活跃会话中断（上行 10019 或下行 15170 任一断） | 连接中断，机器人状态未知 |
| `304` / `305` / `306` | 2 | **true** | 机器人 / Quest | 左手 / 右手 / 头显跟踪丢失（≥0.35s） | 左手跟踪丢失 等 |
| `307` | 2 | false | 机器人 / Quest 本地 | 触发过 303 后恢复 | 连接已恢复 |
| `308` | 2 | false | 机器人 / Quest | 触发过 304~306 后三路全部恢复 | 跟踪已恢复 |

`303` / `307` 按断的是哪条链路分两个来源：

| 断哪条 | 谁能检测 | 谁发布 |
| --- | --- | --- |
| 下行 15170 断（机器人崩/网断） | 只有 Quest（1.0s 收不到包） | Quest 本地 |
| 上行 10019 断（Quest 崩/网断） | 只有机器人（`monitor_quest3.py` 的 `idle_time >= joystick_timeout_sec`） | 机器人；此时 15170 仍通 |

两条链路都要发，接收端自己去重：本地已播过 `303` 时会推迟远端来的同码事件，
本地已判定故障时也不再播 `307`。`302` 是 Quest 专属（等不到 `301` 时的兜底），机器人不发。

## 接收端规则（Quest 侧）

1. **序号去重**：仅处理 `event_seq > last_voice_seq`；重连或新会话清零 `last_voice_seq`。
   机器人侧的序号由单调时钟派生，跨进程重启不回退；只有整机重启才可能回退，而那时
   接收端早已判断为断链并换了会话。
2. **打断与过期**：`interrupt = true`（`301~306`）立即打断当前播报并清空队列；`307~308`
   保留播报但不打断高优告警；排队超过 `ttl_ms`（接收端本地计时）丢弃。
3. **3 秒防抖**：`201~205` 同一 `voice_code` 3 秒内只报一次。发送方做源头节流，
   接收方按同 `voice_code` 兜底去重；`100~108` 正常切态不节流。
4. **静音开关**：关闭普通提示时屏蔽 `priority <= 1`，保留 `priority = 2`。
5. **本地兜底**：`X + Y` 后 500ms 未收到 `301` 播 `302`；1.0s 未收到 15170 包播 `303`。

## 安全边界

不得以语音播报作为停止确认依据，停止确认必须以控制器状态或实体急停为准。

`/quest3/voice_prompt` 是 ROS1 话题，没有鉴权：同网段任意节点都能发布，从而让操作员
相信「机器人已停止」而机器人实际未停。这与伪造 `/stop_robot`（让机器人真的停下）
方向相反，属于可欺骗操作员的风险。

建议在网络层做隔离。`callerid` 白名单只能防误发，不能防伪造（ROS1 的 callerid 由发布方
自报）。

## 部署注意

本仓库是 catkin_tools 工作区，不是 `catkin_make`：

```bash
catkin build kuavo_msgs
source devel/setup.bash
python3 -c "from kuavo_msgs.msg import VoicePromptEvent; print('voice msg ok')"
```

不重源 devel 时节点走旧 `PYTHONPATH`，找不到 `VoicePromptEvent`，语音功能关闭而其余功能
正常。启动时有一条 warn 说明这一点，上面第三行是正向确认。

`protos/robot_state_pb2.py` 落后（缺 `VoicePromptCommand`）时，订阅照建、15170 照发，
但事件在组装阶段被丢弃。启动时同样有一条 warn 指明 pb2 需要重新生成。

## 生成物说明

`protos_c/*.pb.*` 是 x86 的预生成 C++，由 `protoc 3.6.1` 生成以匹配该平台的
`libprotobuf`。3.6.1 不支持 proto3 `optional`，升级 `libprotobuf` 前无法重新生成，
因此该目录不含 `voice` 字段。
