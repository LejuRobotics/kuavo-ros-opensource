# Kuavo S62 刚体遥操作使用手册（绝对式 / 增量式双模式）

> [!IMPORTANT]
> 本方案隶属于 **`kuavo-ros-control`**（ROS1 Noetic / Catkin 架构，核心功能包 `wheel_arm_abs_vel`），面向 Kuavo S62 轮臂机型提供 **500 Hz 全身速度 IK + RNEA 动力学刚体遥操作**。所有核心运行参数均已内置为默认最优值，**日常启动无需额外堆砌参数**：终端 1 只需按实机填写**机器型号与末端型号**，终端 2 默认即**绝对式**，切**增量式**只需多加一个 `teleop_mode:=incremental`。
>
> 核心特性一览：
> - **绝对式 / 增量式双独立启动模式**：绝对式支持 `X + A` 启动/复位与重捏 `Grip` 自动对齐并关节插值平滑到位；增量式直接捏 `Grip` 零抽动启动/续接，且**同样支持 `X + A` 一键全身复位**（下肢/腰部 + 双臂 + 头部全部回初值，且不改变当前腰部锁定/激活状态）。
> - **翻腕肩肘精确解耦**：1-DOF 零空间精确运动学解耦（抵消 `J_swivel * J_6^+ * u_6` 泄漏）+ 高速 C² `SO(3)` 旋转滤波，正常翻腕肩肘纹丝不动、翻腕迅速无粘滞，仅在 J5 逼近 ±87.5° 机械限位时平滑交由肩肘接力。
> - **全身协同与安全**：弯腰实时动态肩心低位伸手、手臂自然伸直无卡顿、手腰严格解耦防晃、全系末端（乐聚夹爪 / 强脑 / Revo2 / SG100）扳机比例控制、原厂 `kuavo.json` 电机 `kp`/`kd` 保持。

---

## 一、系统架构流向

```mermaid
flowchart LR
    VR["Quest 3 / PICO 头显与手柄 (UDP 10019 / QRT1)"] --> MON["quest_rigid_monitor_node"]
    MON --> MAP["rigid_controller_mapper_node (1:1 SE3 映射 & 双模握把状态机)"]
    MAP --> IK["pinocchio_velocity_ik_node (500 Hz 18D/21D ProxQP)"]
    MAP --> EE["rigid_end_effector_bridge (夹爪 / 灵巧手连续控制)"]
    IK --> SHM["共享内存 Reference (500 Hz)"]
    SHM --> CTRL["WheelAbsoluteControllerNodelet (500 Hz RNEA 动力学 + 原厂 kp/kd)"]
```

---

## 二、编译流程

在工控机（Ubuntu 20.04 `x86_64` 或 AGX Orin `arm64`）普通用户（如 `lab`）下执行：

### 1. 全新工作空间首次编译

```bash
cd /home/lab/yyb/kuavo-rigid-controller-ultra   # 或你的实际工作空间根目录
source /opt/ros/noetic/setup.bash

catkin config --cmake-args \
  -DCMAKE_ASM_COMPILER=/usr/bin/as \
  -DCMAKE_BUILD_TYPE=Release

catkin build humanoid_controllers kuavo_monitor hardware_node \
  noitom_hi5_hand_udp_python wheel_arm_abs_vel -j$(nproc)
```

### 2. 日常更新代码后的快速增量编译（约 20~60 秒）

```bash
cd /home/lab/yyb/kuavo-rigid-controller-ultra   # 或你的实际工作空间根目录
source /opt/ros/noetic/setup.bash
catkin build --no-deps wheel_arm_abs_vel -j$(nproc)
```

> [!NOTE]
> 若工作空间为基于底层 `devel` 的 overlay（如 `kuavo-rigid-controller-ultra`），`source devel/setup.bash` 会自动优先加载本工作空间的 `wheel_arm_abs_vel` 并继承底层驱动包。

---

## 三、启动命令（默认最简，区分绝对式 / 增量式）

> [!WARNING]
> 真机运行需要 `root` 实时调度权限。因为 `sudo su` 会重置环境变量，请务必在进入 `sudo su` **之后**再 `source devel/setup.bash`。
> 所有滤波、带宽、胸挂标定、RNEA 动力学参数均已内置为默认最简值——**终端 1 只需按实机填写机器型号与末端型号，终端 2 绝对式零参数直启，增量式只需多加 `teleop_mode:=incremental`**。

### 终端 1：启动底层控制器与末端驱动（绝对式 / 增量式通用）

只需按你的实机填写 `robot_version`（机器型号）和 `ee_type`（末端型号）：

```bash
sudo su
source /home/lab/yyb/kuavo-rigid-controller-ultra/devel/setup.bash   # 替换为实际工作空间路径
roslaunch wheel_arm_abs_vel load_kuavo_real_velocity_ik.launch robot_version:=62 ee_type:=lejuclaw
```

- `robot_version`：机器型号版本（例如 S62 填 `62`，S63 填 `63`）。
- `ee_type`：实机末端型号（乐聚夹爪 `lejuclaw`、强脑灵巧手 `qiangnao`、触觉强脑 `qiangnao_touch`、Revo2 `revo2`、黑漫 SG100 `heiman`、灵心巧手 `linker_hand`，或填 `auto` 自动识别）。
- 等待终端 1 提示电机初始化完成、机器人站稳就绪后，再启动终端 2。

---

### 终端 2：启动 Quest 3 刚体遥操作（二选一）

> 终端 2 会自动继承终端 1 的机器型号与末端协议，**不需要**重复填 `robot_version` 或 `ee_type`。

#### 方式 A：绝对式启动（默认，无需任何额外参数）

```bash
sudo su
source /home/lab/yyb/kuavo-rigid-controller-ultra/devel/setup.bash   # 替换为实际工作空间路径
roslaunch wheel_arm_abs_vel quest_rigid_controller.launch
```

#### 方式 B：增量式启动（仅多加一个参数 `teleop_mode:=incremental`）

```bash
sudo su
source /home/lab/yyb/kuavo-rigid-controller-ultra/devel/setup.bash   # 替换为实际工作空间路径
roslaunch wheel_arm_abs_vel quest_rigid_controller.launch teleop_mode:=incremental
```

> [!TIP]
> 默认已开启局域网自动发现头显；若遇到跨网段或路由器禁止 UDP 广播导致未自动连上，只需在终端 2 命令末尾追加头显 IP：`peer_ip:=192.168.5.6`（替换为你的 Quest 3 实际 IP）。

---

## 四、绝对式 vs 增量式使用方式对比

| 对比维度 | 绝对式（默认，无需加模式参数） | 增量式（仅追加 `teleop_mode:=incremental`） |
| :--- | :--- | :--- |
| **终端 2 启动命令** | `roslaunch wheel_arm_abs_vel quest_rigid_controller.launch` | `roslaunch wheel_arm_abs_vel quest_rigid_controller.launch teleop_mode:=incremental` |
| **如何开始接管** | 1. 先同时按下 **`X + A`** 激活会话（双手短震 2 次）；<br />2. 捏住左/右侧握把 **`Grip`** 开始 1:1 跟随。 | **无需先按 `X + A`**：任意舒适姿态下直接捏住左/右侧握把 **`Grip`** 即刻激活并开始跟随（首次双手短震 2 次）。 |
| **松开后再重捏 `Grip`** | 自动按你当前站位与朝向重新对齐原点，机械臂通过**关节空间五次多项式插值**自然平滑过渡到 1:1 目标姿态（无需再按 `X + A`）。 | 以此刻机械臂当前位姿作为新锚点，手部平移与手腕姿态**从当前处 1:1 增量叠加**；重捏瞬间零抽动、零跳变。 |
| **`X + A` 全身一键复位** | 激活状态下再按 **`X + A`**（双手短震 1 次）：全身所有电机（下肢/腰部 + 双臂 14 关节 + 头部）平滑插值回到初始姿态并待命，且**保持当前腰部锁定/激活状态不变**；再按 `X + A` 重新激活。 | **同样支持 `X + A` 全身一键复位**（双手短震 1 次）：全身所有电机（下肢/腰部 + 双臂 14 关节 + 头部）平滑插值回到初始姿态并待命，且**保持当前腰部锁定/激活状态不变**；复位后随时再捏 `Grip` 即可直接继续作业。 |
| **手部 / 腰部映射特性** | 1:1 绝对空间映射（支持 T-Pose 自动标定臂展）；空间直觉强、适合快速大范围操作与搬运。 | 相对位姿连续递进（像用鼠标“抬手回中再滑”）；适合精细微调、狭小空间递进与长时间轻松作业。 |
| **腰部 / 夹爪 / 急停** | **完全一致**：`双侧 Grip + Y` 开关腰部跟随、`Grip + Trigger` 比例控制夹爪/灵巧手、左手 `X + Y` 紧急软急停。 | **完全一致**：`双侧 Grip + Y` 开关腰部跟随、`Grip + Trigger` 比例控制夹爪/灵巧手、左手 `X + Y` 紧急软急停。 |

---

## 五、标准操作流程（SOP）

### 方式 A：绝对式操作流程（默认启动）

1. **启动就绪**：先后启动终端 1（等机器人站稳）和终端 2，确认终端 2 打印 `[QuestRigidMonitor] QRT1 pose stream active` 与 `[RigidMapper] Received first FK anchor`。
2. **激活会话**：自然站立（若希望自动标定个人臂展，可双臂水平展开呈 T-Pose），同时按下 **`X + A`** 启动接管（双手短震 2 次）。
3. **捏握把跟随**：捏住左/右侧握把 **`Grip`**，系统自动对齐当前站位，机械臂平滑插值到位后进入 1:1 实时跟随；松开即原地稳稳保持，走动换位后直接重捏 `Grip` 即可自动跟随新站位。
4. **腰部与末端**：
   - 默认锁腰保证下盘稳固；需要俯身/转身/下蹲时，**按住双侧 `Grip` + 单击左手 `Y`** 切换腰部解锁/锁定。
   - 按住对应侧 `Grip` 并扣动食指 **`Trigger`** 比例控制夹爪或灵巧手开合；松开 `Grip` 会锁定当前抓取开度，不会掉物。
5. **复位与退出**：松开 `Grip` 后按 **`X + A`** 一键全身平滑回初值（不改变腰部锁/开状态），再在终端 2 按 `Ctrl+C` 退出；突发情况随时按左手 **`X + Y`** 急停。

### 方式 B：增量式操作流程（`teleop_mode:=incremental`）

1. **启动就绪**：终端 1 与绝对式完全相同，终端 2 追加 `teleop_mode:=incremental` 启动，确认数据流与 FK anchor 正常。
2. **直接捏握把开控**：无需按 `X + A`，双手放在最省力的位置，**直接捏住左/右侧握把 `Grip`** 即可激活并跟随（首次双手短震 2 次）。
3. **分步增量递进**：
   - 按住 `Grip` 移动手部与翻转手腕，机械臂以按下瞬间为原点做 1:1 增量运动；
   - 手臂伸到极限或手势别扭时，**松开 `Grip`**（机械臂与夹爪原地锁定不动），把人手轻松收回舒适区；
   - **再次捏住 `Grip`** 继续往前推或旋转，全程 $C^2$ 零抽动无缝续接。
4. **腰部、末端与一键复位**：
   - 腰部切换（`双侧 Grip + Y`）、右摇杆手动升降（腰部解锁时 `双侧 Grip + 右摇杆上下`）、夹爪扳机（`Grip + Trigger`）均与绝对式完全一致。
   - 需要一键归位时，松开 `Grip` 同时按 **`X + A`**（双手短震 1 次），全身电机（含腰部、双臂、头部）平滑回初值且保持腰部锁定/激活状态不变；归位后直接再捏 `Grip` 即可重新开始。
5. **安全退出**：松开 `Grip` 停稳（或先按 `X + A` 复位），终端 2 按 `Ctrl+C` 退出；突发情况随时按左手 **`X + Y`** 急停。

---

## 六、手柄按键功能全表（`dual_mode_grip` 双模键位）

### 1. 按键分工速览（Quest 3 Touch Plus / PICO 4）

- **侧握把键（Side Grip，中指捏合）**：**手臂使能离合（Deadman Clutch）**。捏哪侧哪侧跟随，松开即原地锁定姿态与抓取开度。
- **食指扳机键（Front Trigger，食指扣动）**：**末端夹爪 / 灵巧手连续比例控制**（`0% ~ 100%` 对应张开到闭合）。
- **左手键**：`X`（下键）、`Y`（上键）、左摇杆（Left Stick）。
- **右手键**：`A`（下键）、`B`（上键）、右摇杆（Right Stick）。

### 2. 组合键功能表

| 功能模块 | 按键操作 | 生效条件 | 详细行为说明 |
| :--- | :--- | :--- | :--- |
| **01 启动 / 全身一键复位** | 同时按下 **`X + A`**（无需按 `Grip`） | 非底盘移动中 | - **绝对式**：未激活时按 `X + A` 启动接管（双臂展平呈 T-Pose 可自动标定个人臂展）；已激活时再按 `X + A` 触发**全身所有电机平滑插值复位**（膝/腿/腰 + 双臂 14 关节 + 头部全部回初值），**不改变当前腰部锁定/激活状态**。<br />- **增量式**：随时按 `X + A` 触发同样的**全身所有电机平滑插值复位**（不改变腰部锁/开状态），复位后直接捏 `Grip` 即可再次接管。 |
| **02 单/双臂跟随与离合** | 左手 **`Grip`** / 右手 **`Grip`** | 绝对式需已 `X + A` 激活；<br />增量式随时直接捏合启动 | - **绝对式**：从双手松开重新捏 `Grip` 自动对齐当前站位/朝向，关节空间五次多项式插值平滑进入 1:1 跟随；松开原地保持。<br />- **增量式**：首次捏 `Grip` 直接启动接管；每次松开后重捏以当前机械臂位姿为新锚点增量叠加，手肘与手腕零跳变。 |
| **03 腰胸跟随开关** | **按住双侧 `Grip`** + 单击左手 **`Y`** | `Work` 模式 | 切换 **腰胸解锁跟随 ↔ 腰胸稳固锁定**（默认锁定）。解锁且按住双侧 `Grip` 时敏捷跟腰俯身/转身/蹲起，弯腰向下伸手自动按实时肩位拓宽下探深度；松开任一侧 `Grip` 或再次按 `Y` 立即平顺刹停。 |
| **04 腰部手动垂直升降** | **按住双侧 `Grip`** + **右摇杆上下（`Right Stick Y`）** | `Work` 模式 + 腰胸已解锁 | 上推升高、下拉下蹲；松开摇杆回中后自动在新高度重建基准，不回弹。 |
| **05 作业底盘联动开关** | **按住双侧 `Grip`** + 单击左手 **`X`** | `Work` 模式 | 切换 **作业底盘自动联动 开启 ↔ 关闭（默认关闭）**（默认开启了底盘通道但作业联动关闭，不影响按 `B` 切 `Move` 模式手动开车）。 |
| **06 末端夹爪 / 灵巧手抓握** | 左/右食指扳机 **`Trigger`**（`0.0 ~ 1.0`） | 对应侧 `Grip` 已按住 | 连续比例控制左/右夹爪或灵巧手开合；松开同侧 `Grip` 自动锁定当前抓取开度，换手/休息不掉物。 |
| **07 灵巧手预设手势切换** | **按住双侧 `Grip`** + 轻触 **`Y + A` / `Y + B`**（驻留 `0.25 s`） | 多指灵巧手（强脑 / Revo2 / SG100） | `Y + A` 切换下一个手势（`power_grasp` → `pinch` → `tripod` → `point`）；`Y + B` 切换上一个手势。 |
| **08 作业 / 移动模式切换** | 单击右手 **`B`**（不按其他键） | 摇杆回中且底盘静止 | 在 `Work`（上肢作业）与 `Move`（底盘移动）间切换；`Move` 模式下腰部冻结，按住双侧 `Grip` 用左摇杆控前后/平移、右摇杆控转向。 |
| **09 紧急软急停（最高优先级）** | 同时按下左手 **`X + Y`** | **任何时刻** | 立即向 `/stop_robot` 发布停机指令，同时遥操作进入 `CONTROL_HOLD` 保护状态。 |

### 3. 手柄触觉震动反馈（Haptics）

> [!TIP]
> 终端 2 已默认启动 `15170` 状态与震动桥接服务（`robot_state_server`），现存 Quest 3 APK 无需重新打包即可直接收到接触力反馈与以下全部脉冲提示。

| 震动模式 | 触发场景 |
| :--- | :--- |
| **短震 2 次** | 启动接管（绝对式 `X + A` / 增量式首次捏 `Grip`）或切入 `Work` 模式（**双手**）；腰胸跟随**已开启**（**左手**） |
| **短震 1 次** | `X + A` **全身所有电机平滑复位**（绝对式 / 增量式通用，**双手**）；切入 `Move` 模式（**双手**）；腰胸跟随**已锁定**（**左手**） |
| **轻短震 2 次** | **作业底盘联动已开启**（`双侧 Grip + 单击 X`，**双手**） |
| **轻短震 1 次** | **作业底盘联动已关闭**（**双手**）；灵巧手手势切换成功（**右手**） |
| **连续轻脉冲** | 关节逼近软限位预警（按左右侧对应触发） |
| **长震 1 次（`380 ms`）** | 触发 `X + Y` 软急停、追踪丢失（`tracking_loss`）或通信断链故障（`comm_fault`，**双手**） |

---

## 七、进阶可选参数说明（日常均可省略保持默认）

按需在对应终端 `roslaunch` 命令末尾以 `参数名:=参数值` 追加即可：

### 1. 终端 1 参数（`load_kuavo_real_velocity_ik.launch`）

| 参数名 | 默认值 | 可选值 | 作用说明 |
| :--- | :--- | :--- | :--- |
| `robot_version` | 环境变量 `ROBOT_VERSION` | `62` / `63` / `210062` / `400062` 等 | **机器型号版本**（建议每次在终端 1 显式指定）。 |
| `ee_type` | `auto` | `auto` / `lejuclaw` / `qiangnao` / `qiangnao_touch` / `revo2` / `heiman` / `linker_hand` / `none` | **末端执行器型号**（建议每次在终端 1 显式指定，终端 2 自动继承）。 |
| `base_locked` | `false` | `false` / `true` | **底盘车轮硬件互锁**：默认 `false`（激活后直接按 `B` 切 `Move` 模式并用左摇杆移动底盘；`Work` 模式下底盘自动联动仍默认关闭）；需硬锁底盘静止时传 `base_locked:=true`。 |
| `enable_reachability_base` | `true` | `true` / `false` | **21-DoF 底盘速度通道**：默认 `true`；纯定基座测试可传 `enable_reachability_base:=false base_locked:=true`。 |
| `dynamics_backend` / `rnea_profile` | `rnea` / `rigid` | `rnea` / `wbc`；`rigid` / `legacy` | 底层低延迟 RNEA 刚体动力学后端与低噪前馈参数集。 |

### 2. 终端 2 参数（`quest_rigid_controller.launch`）

| 参数名 | 默认值 | 可选值 | 作用说明 |
| :--- | :--- | :--- | :--- |
| `teleop_mode` | `absolute` | `absolute` / `incremental` | **遥操作模式**：默认 `absolute`（省略不写）；切增量式仅需追加 `teleop_mode:=incremental`。 |
| `peer_ip` | `""`（自动发现） | 如 `192.168.5.6` | **Quest 3 局域网 IP**：跨网段或禁用广播的路由环境下显式指定。 |
| `hmd_mount_mode` | `chest` | `chest` / `head` | **头显佩戴方式**：默认 `chest`（挂胸口裸眼直视，肩心偏移 `[-0.155, 0.0, +0.10]`）；头戴第一视角填 `head`。 |
| `head_control_mode` | `track_hand` | `track_hand` / `vr_follow` / `fixed` | **机器人头部控制模式**：所有模式默认 `track_hand`（自动注视机器人双手中点并随活动手平滑偏移）；可选 `vr_follow`（需 `hmd_mount_mode:=head`）或 `fixed`。 |
| `enable_torso_follow` | `false` | `false` / `true` | 接管时腰部初始状态：默认锁定（推荐，运行中随时 `双侧 Grip + Y` 切换）。 |
| `stiffness` | `Flexible` | `Flexible` / `Stable` | 腰部阻尼档位：`Flexible` 敏捷跟腰，`Stable` 重稳态。 |
| `dynamic_bandwidth_hz` | `10.0` | `8.0` / `10.0` / `12.0` | 末端位置跟踪带宽（默认 `10.0 Hz`，旋转通道内置 `1.5×` 至 `15.0 Hz` $C^2$ $SO(3)$ 敏捷翻腕）。 |
| `enable_reachability_base` | `true` | `true` / `false` | **21-DoF 移动底盘通道**：默认 `true`（直接按 `B` 切 `Move` 模式可按住双侧 `Grip` 用左摇杆移动底盘，`Work` 作业联动默认关闭）；纯定基座测试可传 `enable_reachability_base:=false base_locked:=true`。 |
| `real` / `start_controller` | `true` / `false` | `true` / `false` | 默认对应真机双终端分离启动；MuJoCo 仿真一键启动可传 `real:=false start_controller:=true`。 |

---

## 八、常见问题排查（FAQ）

1. **报错 `[load_kuavo_real_velocity_ik.launch] is neither a launch file in package [wheel_arm_abs_vel]...`**
   - **原因**：先 `source` 后才执行 `sudo su`，导致 `root` 的环境覆盖了 `ROS_PACKAGE_PATH`。
   - **解决**：先执行 `sudo su`，进入 `root` 后再执行 `source /home/lab/yyb/kuavo-rigid-controller-ultra/devel/setup.bash`。
2. **终端 2 一直收不到 Quest 画面/数据？**
   - 检查 Quest 3 与工控机是否在同一网段；若路由器屏蔽了 UDP 广播，在终端 2 追加 `peer_ip:=<Quest_IP>`。
   - 若采用默认 `hmd_mount_mode:=chest` 挂胸口，请贴住头显眉心距离传感器防止息屏休眠。
3. **末端夹爪或灵巧手不动作？**
   - 检查终端 1 启动日志中的末端类型是否与实机一致，确保终端 1 传入了正确的 `ee_type:=...`。
   - 确认已按住对应侧 `Grip`（绝对式需先按 `X + A` 激活，增量式直接捏 `Grip` 即可激活），再扣动食指 `Trigger`。
4. **改了遥操参数或切换绝对式 / 增量式需要重启终端 1 吗？**
   - **不需要**。切换绝对式/增量式或修改终端 2 参数/`rigid_controller_18d.yaml`/`rigid_mapper_quest.yaml` 后，只需在**终端 2** `Ctrl+C` 重启即可秒级生效。仅更换 `robot_version`、`ee_type`、`base_locked` 或 RNEA 底层动力学配置时才需重启终端 1。
