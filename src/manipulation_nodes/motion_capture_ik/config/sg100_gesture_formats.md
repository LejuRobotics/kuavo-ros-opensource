# SG100 手势与 TEST 兼容启动

在原有 ROS 工作空间完成依赖构建后，加载工作空间并选择所用的主控入口。独立测试手时可以运行下列命令。

```bash
source devel/setup.bash
roslaunch motion_capture_ik sg100_hand_control.launch sg100_test_profile:=true
```

TEST 的独立入口 `roslaunch sg100_teleop hand.launch` 也可直接使用。它复用公共手驱动，默认设备为 /dev/lefthand 和 /dev/righthand，默认关闭额外的 Mapper 转发。

轮臂全身 IK 在原有 `roslaunch wheel_arm_abs_vel load_kuavo_real_velocity_ik.launch` 命令末尾增加 `sg100_test_profile:=true` 即可。整机主控已负责串口驱动，独立手控用于单独调试。先启动主控，再启动 Quest。公共入口和轮臂全身 IK 都支持用 `sg100_left_port`、`sg100_right_port` 指定实际设备；轮臂独立 `sg100_hand.launch` 沿用 `left_port`、`right_port`。

| 项目 | 默认 beta | `sg100_test_profile:=true` |
|---|---|---|
| 左右串口 | /dev/LJ485A、/dev/LJ485B | /dev/lefthand、/dev/righthand |
| 公共驱动输出限制 | 归一化数值乘 10 后编码，沿用原入口增益 | SDK 直传，默认 kp=10、kd=0.2、output_limit=0.6 |
| 轮臂全身 IK 输出限制 | SDK 直传 | SDK 直传 |
| 上电抓握 | 准备位后执行 | 跳过，可用 sg100_startup_grip 显式选择 |
| 手势库 | 公共包 config 中的三个现场手势 | config/sg100_test 中的 safe_pose、open、fist、point、pinch |
| Quest 切手势 | 轻触 Y+A/B 满 0.8 s；按 Y 锁定或解锁扳机 | 轻触 X+A/B 满 0.3 s；扳机连续跟随 |

手势切换沿用 beta 的松手消抖、摇杆居中和独立 VR 服务。左右手服务和手指位置钳位在两种配置下均生效。机型仍取当前控制器配置，V3/V4 使用自己的模型。公共驱动支持单独指定 `sg100_output_limit_units:=normalized` 或 `sdk`。命令中两个逐关节 output_limit 数组同样采用该单位。更换单位前按原始配置核对实际 SDK 编码。

硬件反馈越界超过 0.1 rad 时，两条驱动均向 `/sg100_hand_joint_limit_exceeded`（std_msgs/Bool）报告，窗口为 0.2 s，缺失反馈不产生正常结论。公共独立手控和嵌入式初始化支持 `sg100_init_retry` 及 `sg100_init_retry_interval`（默认 5 s）。

## 折线格式

保留现有 `name`、`position`、`torque_ff`、`kp`、`kd`、`output_limit`、`mode` 格式。每关节的 position 曲线覆盖 0～100；其他五组字段可使用空曲线沿用现有默认行为。

## beta 纯位置 action_list

兼容 `cy/dev/beta-heiman` 的两帧纯位置配置：每行严格为 `[触发百分比, 11 个关节角度]`。角度单位为弧度，直接保留数值，不做角度单位猜测或二次转换。

```yaml
- name: example
  action_list:
    - [0,   0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
    - [100, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
```

示例仅用于说明格式。动作采用位置控制，扳机 0～1 对应百分比 0～100，关节目标逐段线性插值；不改变关节顺序、动作名称、增益或底层限位。

允许四帧及以上的纯位置折线，首末必须为 0 和 100，中间触发百分比必须非降序。**恰好三行不按三帧位置解析**：beta 的 Python `build_sg100_hand_positions_with_force` 将其解释为模式/初始位置/行程，含义不同。

本适配不支持 beta 的特殊三行混合力控布局，以及 `-1` 模式、`-2` 力矩、`-3` kp、`-4` kd、`-5` 输出限制参数行。遇到这些布局会明确报错，不能把模式、力矩或增益当作角度。需要力控时使用当前已有的六字段折线格式。

同一文件可以有两种格式的不同手势，但单个手势不能混用 `action_list` 与六字段。无效 action_list 会拒绝整个文件，避免跳过错误动作后改变手势编号。

通过手势服务修改/保存时统一输出六字段折线格式；保存、再加载后位置轨迹和手势顺序保持一致。新增兼容不需要另开 Python 末端控制器或第二个串口驱动。

测试用 `test/data/sg100_action_list_left.yaml` 与 `right.yaml` 是收到的配置快照，不会覆盖本目录的实际运行配置。数值正确读取不代表已通过实际抓取验收。
