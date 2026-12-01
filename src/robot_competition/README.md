# 比赛仿真共用框架

本包基于 dev，迁移 openlet 的 Docker、进程清理、采集及模型评测框架。
任务 1「开关件对齐」、任务 2「食品盒收纳」已接入 4pro 夹爪仿真；任务 3「快递袋分拣」接入 4pro 灵巧手和刚体包裹，详见 [Task3 说明](TASK3.md)。
选择未实现任务会返回非零状态，不启动 Docker、不重置成绩、不调用旧赛事场景。

参考提交：openlet `9356d5fa990b270939186517176f9df1fa2622c0`。
开发基线：dev `4f1fe1b84426f25b6adfed5a4956642a383a0e48`。

## 统一入口

在仓库根目录运行：

```bash
./run_sim_competition.sh setup
# 仅当提示需要构建时执行；可复用时直接运行 task。
./run_sim_competition.sh build -j 6
./run_sim_competition.sh task
./run_sim_competition.sh task 1
./run_sim_competition.sh task 1 --action
./run_sim_competition.sh task 1 --action 5 --seed 10 30 5
./run_sim_competition.sh task 1 --collect
./run_sim_competition.sh task 1 --collect 100
./run_sim_competition.sh task 1 --collect 100 --real
./run_sim_competition.sh task 1 --collect --real
./run_sim_competition.sh task 1 --eval
./run_sim_competition.sh task 1 --eval 5 --seed 10 30 5
./run_sim_competition.sh status
./run_sim_competition.sh stop
```

不带参数执行 `bash run_sim_competition.sh` 时显示使用帮助，正常退出。
裸 `task` 显示 1/2/3 菜单；`task 1` 默认 eval。非交互终端必须填写任务编号。
action/collect/eval 互斥，real 只能配合 collect，数量必须为正整数。
当前 action/collect 单轮时限：Task1 为 45 秒、Task2 为 35 秒、Task3 为 60 秒。
当前 eval 超时起点：Task1 为 55 秒，仅提示一次、不扣分；Task2 为 45 秒，每满 1 秒扣 1 分；Task3 为 70 秒，每满 1 秒扣 2 分。Task2/3 最多扣 20 分，按有效 start 后的实际时间计算，完成后冻结；三个任务均不因 eval 超时自动结束。

- action [N]：连续执行 N 轮标准动作，省略数量默认为 1，不录制 BAG。正常任务失败后继续下一轮，全部成功退出码为 0，否则为 1。
- collect：执行标准动作并录制。省略数量默认为 1。
- collect N：尝试 N 轮，正常任务失败也计入尝试次数。
- collect N --real：本次成功保存 N 个 BAG 才停止；旧 BAG 不计入目标。
- eval [N]：完成初始化后等待外部推理程序；超时提示和罚时按文首现行规则执行，不因超时自动结束。指定 N 时最多执行 N 轮，第 N 轮结束后退出；省略 N 时持续提供 start/reset 服务。框架不安装或启动模型。
- stop：仅停止本框架会话，保留已交付 BAG。
- status：显示容器及容器内运行会话。构建期间不会显示成比赛会话。

种子规则（三种模式共用）：

- 默认起始种子为 **47**；不填写 --seed 时按 47、48、49……执行。
- --seed 接受空格分隔的一个或多个整数，按原顺序使用，不排序、不去重。
  例如执行 5 轮、--seed 10 30 5，实际种子为 10、30、5、6、7。
- 列表不足时从最后一个值加 1 继续；列表较长时只使用所需部分。
  --seed 47 47 可以重复生成同一随机布局。
- 每次命令重新按本次参数确定起点；BAG 续号与种子序列独立。
- collect --real 的失败尝试也消耗种子，但不占成功 BAG 编号。
- 种子范围为 0～4294967295；递增越界报错，不回绕。固定轮数可提前检测越界，
  --real 和持续 eval 在需要越界种子时停止并报错。
- eval 仍由外部 start/reset 驱动：start 前 reset 不消耗轮次或种子；
  start 后 reset 结算当前轮（未完成则失败），再进入下一个种子。
  重复 start 不多计轮次；前几轮成功后仍等待 reset，第 N 轮结束则保存成绩、
  发出成功通知（仅成功时）并退出，不再创建第 N+1 轮。
  没有完成且没有 reset 的 eval 单轮可持续运行，不因设置总轮数而自动跳过。

real 没有隐藏的尝试上限，持续任务失败时会持续运行，可 Ctrl+C 停止。
Docker/构建/权限/磁盘等基础设施错误直接报错，不无限重试。

## Docker 与编译

默认镜像：`kuavo_opensource_mpc_wbc_img:0.6.1-gpu`。
默认容器：`kuavo-robot-competition`。

先准备 Docker、GPU 驱动和 NVIDIA Container Toolkit，并通过 docker pull/load 准备镜像。
setup 不自动安装 Docker、下载镜像或删除容器。
当前部署方式是完整源码仓库挂载到容器，再使用 competition devel 环境。catkin 安装清单包含三个任务动作脚本，但不表示把 install 目录单独拷走就能运行：模型与部分资源仍按源码布局定位。不要用独立 install 目录代替上述部署流程。

```bash
./run_sim_competition.sh setup --mount-collect-path /data/competition
```

不设置路径时，BAG 根目录为本包的 `outputs/bags`。
相对路径按当前宿主机工作目录解析。容器内统一路径为 `/competition_bags`。
后续 collect 自动使用容器挂载配置，无需重复填写路径。
setup 再次执行时会校验镜像、仓库、网络及采集目录；挂载不符明确报错。
要更换路径，可选择另一个容器名，或自行停止并重建原容器，不会自动删除原数据。

```bash
COMPETITION_CONTAINER=kuavo-competition-another ./run_sim_competition.sh setup --mount-collect-path /data/another

# 仅当 setup 提示需要构建时执行：
COMPETITION_CONTAINER=kuavo-competition-another ./run_sim_competition.sh build
```

环境变量 `COMPETITION_IMAGE`、`COMPETITION_CONTAINER` 选择镜像和容器。
`COMPETITION_GPU=0` 在首次 setup 时不请求 GPU；真实场景的渲染能力需单独验证。
容器挂载整个仓库到 `/root/kuavo_ws`，使用 host 网络及可用的 X11 socket。
图形模式校验 DISPLAY 并授权本地 root 使用 X11；--headless 不访问 X11。
同一容器一次只允许一个比赛会话或构建任务；不会抢占已运行的会话。

build 使用独立的 catkin profile `competition`，产物位于仓库根目录：
`.competition/build`、`.competition/devel`、`.competition/logs`。
构建目录不放在 ROS 包内，避免 rosrun 扫描到重复入口。
不会清理原来的 build/devel。构建目标包含 robot_competition、
kuavo_msgs、ocs2_msgs、humanoid_controllers、humanoid_interface_ros、robot_localization 及其依赖。
容器未固定 ROBOT_VERSION；具体机器人配置属于任务。


### setup/build 的产物复用检查

- `setup` 按指定参数配置容器、挂载和 Python 依赖，之后检查构建状态；不自动编译。
  可复用时直接成功，缺少记录/产物、编译输入或环境变化时返回非零并提示执行 `build`。
  检查失败不会撤销已经完成的容器配置，也不会删除旧产物。
- `build` 在状态一致时直接返回，不调用 catkin/C++ 编译器；有变化时保留
  `.competition/build`、`.competition/devel`，使用 catkin/Make 更新目标。
  修改头文件可能使多个依赖模块重编，这仍属于增量构建。
- 成功记录保存在 `.competition/build-state.json`，只有构建、SDK 消息准备及产物检查
  全部通过才更新；构建失败或构建期间继续修改编译输入，不写成功记录。
  历史产物没有记录时，先执行一次增量 build 建立记录，不清空重编。
- 检查采用仓库 `src` 下编译输入的内容摘要，包含未提交修改、未忽略的新文件、
  删除文件、C/C++/CUDA 源码和头文件、消息、动态配置、CMake、package.xml、setup.py、
  链接用库及构建入口本身；不是只比较 Git 提交号或文件时间。
  普通运行期 Python、README 和场景资源修改不触发 C++ 构建。
  扫描范围保守覆盖整个 src；其他包的编译输入变化也会进入原生增量构建检查。
- 同镜像重建容器、修改 BAG 挂载目录不影响复用；镜像 ID、系统软件包/编译器、
  Python 主次版本和构建配置用于识别环境变化。环境变化或已有产物被改写时可能需要
  重新生成整个目标集，但不会删除构建目录；仅缺少产物时由 Make 增量补齐。
- `task` 启动也执行相同检查，避免 setup 后修改 C++ 又误用旧程序。
  检查本身不启动机器人、不改变评分或录包内容。

本次验证：207 项单元测试通过；实际 setup 对编译输入变化、产物缺失返回非零，
普通 Python 改动可复用；同镜像重新创建测试容器并更换 BAG 挂载后 setup 成功。
真实 C++ 注释修改（保留原时间戳）触发对应对象重编，未改动的 WBC 对象未重编；
原文件恢复后重新完成增量构建。无变化 build 实测约 0.48 秒。
记录在服务器仓库的 `.competition/build-reuse-validation/`，没有运行任务动作或采集。

### 在宿主机安装赛事 SDK

build 成功后，会把本仓库 competition profile 编译出的 `kuavo_msgs`、
`ocs2_msgs`（包含 msg/srv）同步到 `src/kuavo_humanoid_sdk/kuavo_humanoid_sdk/msg/`。
这些是 Git 忽略的生成文件；重复 build 会刷新并移除旧消息文件，不携带容器绝对路径软链接。
缺少任一消息包时 build/SDK 打包会报错，不再静默安装缺消息的 SDK。
build 不会自动修改宿主机 Conda 环境，也不运行 SDK 的 `install.sh`。

在仓库根目录完成 build 后，在需要使用 SDK 的 Python 环境中安装：

```bash
conda activate letools
source /opt/ros/noetic/setup.bash
KUAVO_HUMANOID_SDK_VERSION=1.3.3 python -m pip install --no-deps --no-build-isolation --no-index --force-reinstall ./src/kuavo_humanoid_sdk
python -c 'from kuavo_humanoid_sdk import KuavoSDK, KuavoRobot, KuavoRobotState, DexterousHand; print("SDK import OK")'
```

这里保留当前 LeTools 使用的 SDK 版本 1.3.3；安装命令不升级其他依赖。
`--no-deps` 适用于已具备 SDK 依赖的环境；新环境仍需先安装 ROS 与 SDK 的运行依赖。
消息生成后不需要 source 容器的 `.competition/devel/setup.bash` 来导入 SDK 内部消息；
ROS 的 `rospy`、标准消息等依然由宿主机 ROS 环境提供。
SDK 可导入不等于仿真提供所有硬件、语音、视觉等服务；实际功能仍取决于对应节点和可选依赖。

### eval 控制权与异常等待

每轮初始化检查头部实测25度、双手和夹爪准备姿态，通过后才通知模型就绪。

Task1/2/3 初始化及等待 start 时，每条新鲜有效的最终力矩最多推进一个 1 ms 物理步，
避免较慢 CPU 上反复使用旧力矩。初始化动作进度和连续稳定窗口按 MuJoCo 实际时间计算，
姿态目标和验收阈值不变；动作阶段墙钟上限为原阶段时长的 3 倍，站姿/就绪检查最多
15 仿真秒或 45 墙钟秒。相机、控制器和服务启动超时仍按原规则。
只有首次被接受且成绩状态保存成功的 start 才切回原运行期步进规则（Task1/2 不限复用，
Task3 每条指令最多一步）；重复 start 不再次切换，reset 后重新执行初始化。
eval 交出控制权后仍允许模型在 start 前调整姿态，start 不重新验收初始姿态。
这些等待不计入任务时间；正式任务轨迹、时限和 100 ms 指令断流保护不变。

交接后可控制双臂、夹爪和头部，start 只记录实际起始状态并开始任务，不重复限制初始姿态。
未满分不因超时、姿态变化或倒地自动判失败/reset；action、collect 原有检查和期限不变。
SDK/LeTools 的 rq2f85 /gripper/command 使用0～255闭合量；录包反馈标记的同话题消息不会回灌控制。

满分后保存成绩、发送 /simulator/success=true 并收回外部控制，双臂保持当时姿态；
有限 eval 达到配置轮数时结束，否则等模型 reset。每轮初始 success=false 表示尚未成功。
未满分由模型调用 reset，保存实际分数后重建下一轮；start/reset 返回的 success 仅表示请求结果。

倒地姿态保护仅在模拟200049、eval交接后不触发退出，不修改真实机器人或其他模式。
控制器求解失败、无效最终力矩、通信中断等技术异常会暂停物理和观测发布，
将尚未结算的轮次标记 invalid（不计入有效平均分），保留 reset 服务等待模型重置。
不复用旧消息时间戳伪造新观测，不自动重启；初始化失败仍会明确报错。
异常后的 start 返回失败并提示 reset；已开始的异常轮 reset 后消耗当前seed，开始前不消耗。

## BAG、评分和日志

```text
<采集根目录>/
  task1/{task1_001.bag,task1_002.bag,bag_seeds.json}
  task2/{task2_001.bag,bag_seeds.json}
  task3/{task3_001.bag,bag_seeds.json}

outputs/scores/
  action/task1/{score.json,score.txt,average.json,average.txt}
  collect/task1/{score.json,score.txt,average.json,average.txt}
  eval/task1/{score.json,score.txt,average.json,average.txt}
  ... task2、task3 同样组织

outputs/logs/<模式>/taskN/<会话标识>.log
```

BAG 按任务独立编号，例如 `task1_001.bag`、`task1_002.bag`、`task2_001.bag`。
只有成功保存才分配编号，失败不占号；下次采集从当前任务目录中已有编号的最大值继续，
不回填中间空号。编号至少三位，超过 999 后自然扩展为 1000。已有 BAG 不覆盖；
历史时间戳 BAG 保持原名、不计入新编号序列；没有编号文件的任务从 001 开始。

成功采集时在对应 task 目录维护 bag_seeds.json，以 BAG 文件名映射到实际种子。
仅为实际采集的任务创建文件；例如 task1/bag_seeds.json：

```json
{
  "task1_001.bag": 47,
  "task1_002.bag": 49
}
```

这里种子 48 的失败尝试没有 BAG 和映射记录。后续采集读取旧 JSON 并追加，
保留当前任务此前记录，各任务 JSON 互不混存；映射与 BAG 跟随 --mount-collect-path 指定的目录。
共用文件锁保护跨任务/容器追加，JSON 使用临时文件原子替换。
映射格式损坏时明确报错，不重建覆盖；映射写入失败时回滚本次未完成交付的新 BAG，
不计入成功采集数。历史 BAG 没有可靠种子信息的，不猜测补填。
映射中保留的编号也参与续号，避免删除 BAG 后复用旧映射的编号。

兼容旧版本：collect 启动时自动将采集根目录的 bag_seeds.json 按任务拆分，
与任务目录已有映射合并；BAG 不移动、不改名。全部写入并核对成功后，旧文件
改名为 bag_seeds.json.bak。相同 BAG 的 seed 冲突、格式错误或备份已存在时明确报错，
不覆盖冲突记录或旧备份；写入中断保留根目录原文件，下次启动可继续迁移。
迁移和采集沿用根目录的 .bag_seeds.lock，避免跨任务/容器竞争。

复现命令例如 --action --seed 49。保证相同代码、模型和配置下的物块位置与颜色一致（灯光独立随机），
不保证整个运控、碰撞及相机画面逐帧相同；修改随机化算法或范围后需要使用原版本复现。

录制在任务初始化后开始。框架等待 rosbag 的 begin_write 通知和指令、状态、三路相机的
TCPROS 订阅连接就绪，再放行标准动作；高频数据使用 TCP_NODELAY。
各话题的连接建立时刻可能不同，BAG 开头会包含短暂的初始化记录区间。
只有任务评分器判定成功、rosbag 正常关闭且 BAG 非空可读，才交付正式 BAG 并计入成功数。
失败、中断及未成功交付的临时 BAG 会删除；已有 BAG 不会覆盖或清理。

三种模式使用同一个任务评分器、计时边界和完成规则。
新会话通过前置检查后，重置该模式/任务的四个成绩文件。
当前轮准备、运行、结束均覆盖 score；average 累计本次会话的有效完成轮次。
正常结束但失败的轮次计入平均；异常或中断标记 invalid，不计入平均。
average.json 保留本次会话的有效轮次明细，不另建批次目录。
JSON 为权威结果，各文件分别使用原子替换；文件之间不是数据库事务。
BAG 写入故障不会增加采集成功数；已经完整结算的有效任务成绩仍保留。
指定 mount-collect-path 只改变 BAG 目录，不改变评分和日志目录。
所有 outputs 均被 Git 忽略。


终端成绩输出（action / collect / eval 共用）：

- 交互终端中，过程得分使用加粗亮黄色，每轮结算使用加粗亮绿色，最终汇总使用加粗亮青色。
  输出重定向或通过管道保存时保持纯文本，成绩文件不写入颜色控制符。

- 每次总分增加，在 score.json/score.txt 写入成功后打印新增分项、本轮累计分、
  已结算平均分及有效轮数。重复采样不重复打印；同一次采样中的多项加分合并列出。
- 每轮结算后，在 average.json/average.txt 写入成功后打印本轮最终分及更新后的平均分。
- 当前轮未结算时不进入平均；首轮过程中显示 0.00（0轮）。平均分不是加分事件的平均值。
- 正常退出或可正常清理的中断/异常退出时，共同入口只打印一次本次运行汇总。
  eval 等待下一轮时不打印最终汇总。进程被强制 SIGKILL 时无法保证执行退出日志。
- 分数和分项含义、有效轮次规则、BAG 成功判定及四个文件格式均保持原有逻辑。

例如上一轮已结算 100 分、当前轮为第 2 轮：

```text
[task1 collect][第2轮 seed=48] 得分：到达边沿 +20 | 本轮累计：20 | 已结算平均分：100.00（1轮）
[task1 collect][第2轮 seed=48] 得分：进入收纳箱 +10、全部完成奖励 +10 | 本轮累计：100 | 已结算平均分：100.00（1轮）
[task1 collect][第2轮 seed=48] 本轮结束：100分 | 已结算平均分：100.00（2轮）
[task1 collect] 本次运行结束 | 有效结算：2轮 | 总得分：200 | 最终平均分：100.00
```

上例省略中间加分行；每行即时 flush 到终端。

## 新任务接入

1. 在 python/robot_competition/tasks 下添加任务模块和资源。
2. 在 tasks/registry.py 的对应编号填入模块名，例：
   `robot_competition.tasks.task1.adapter`。
3. 模块实现 `preflight(mode)` 和 `prepare(seed, guard)`。
4. 如增加 Python 子包，将其加入 setup.py 的 packages 列表。
5. 任务资源使用相对包路径定位，补充 catkin 安装规则（需要安装布局时）。
6. 添加该任务的场景/评分验收测试，再将菜单状态改为可运行。

不需要复制入口、Docker、录制器、评测协议或成绩存储代码。

接口约定：

- preflight(mode)：检查任务资源、配置与依赖。失败应在创建成绩会话之前抛错。
- prepare(seed, guard, mode)：返回上下文管理器，按 action/collect/eval 模式创建本轮独立环境。退出时释放本轮订阅、
  文件等资源。物块位置和颜色由 seed 决定，同版本同种子在三种模式中一致；灯光每轮独立随机。
- 所有长寿命子进程使用 `subprocess.Popen(argv, start_new_session=True)`，
  并通过 `guard.add(process, process_group=True)` 登记；不要私自守护化或脱离管理。
- 每轮重建 SDK 和评分状态，不复用上一轮的粘滞状态。

环境对象提供：

| 成员 | 约定 |
|---|---|
| initialize() | 有界等待仿真和控制器就绪，完成固定初始化；不能执行正式任务动作 |
| action_command | 标准动作的 argv 列表；可供 action 和 collect 使用 |
| record_topics | 明确的训练数据话题白名单，避免录入任务答案和内部真值 |
| check() | 检查本轮仿真健康；基础设施异常抛错 |
| sample(elapsed) | 返回 total、components、done、success，可附加 reason |
| handover() | eval 交接控制权，确认成功时返回 True |

sample 的 total 必须是有限数值；components 为可 JSON 序列化字典；
done/success 必须是布尔值。success 只能在 done 时为 True。
完成状态应保持稳定；sample 不重新启动计时，不读取模式来更改评分规则。
正常失败/超时通过 done=True、success=False 返回；不要以基础设施异常代替任务失败。
任务动作脚本退出时框架会结算；若尚未达成任务完成条件，该轮判失败。

初始化阶段可用 `common.runner.RoundStartupError` 表示可继续下一次尝试的失败。
已关闭 BAG 的已识别数据质量拒收按失败尝试处理，保留诊断并继续采集；其他异常停止会话。prepare/initialize/check/sample/handover 必须有界并支持中断。

框架迁移刻意不包括 400062/SG100 及旧任务专用动作、场景和评分规则。
Task 1 的模型、场景、控制接口和评分细则见下文。

## 外部评测协议

- 框架提供 `/simulator/reset` 和 `/simulator/start`，类型均为 std_srvs/Trigger。
- 外部评测端提供 `/simulator/init`（Trigger），框架在环境就绪后回调。
- 框架发布 `/simulator/success`（std_msgs/Bool），成功时每轮只发布一次 True。
- `/model_simulator/ready` 和 `/model_simulator/accept_commands` 为锁存 Bool。
- reset 只接受换轮请求，不在请求回调中初始化；主循环清理旧轮次后建立新环境。
- start 在 reset 交接期间等待新一轮就绪，最多等待 60 秒。
- 初始化回调有超时和重试；回调缺失不会无故重启已准备好的场景。
- 只使用 ready 的客户端也可以调用 start，开始计时与评分。
- reset 会结算已经开始的有效轮次；尚未开始的轮次不会进入平均成绩。
- 任务实现负责让控制器遵守 accept_commands 信号，并真正完成 handover；
  框架不硬编码特定机器人的手臂或底盘服务。
- 正常失败不会发布成功 True，外部评测端应按任务超时/结束策略请求 reset。
- 所有模式同一时刻只运行一个任务；默认沿用 ROS_MASTER_URI，支持复用现有 master。

## 验证

无需 ROS 的测试，在仓库根目录运行：

```bash
python3 -m unittest discover -s src/robot_competition/tests -p test_framework.py -v
```

容器内真实 ROS/rosbag 冒烟测试使用独立 master 端口；测试任务不会进入正式注册表。
运行前确认 11329 端口未被其他工作占用：

```bash
docker exec -e ROS_MASTER_URI=http://127.0.0.1:11329 -e ROS_HOSTNAME=127.0.0.1 \
  kuavo-robot-competition bash -lc \
  'source /opt/ros/noetic/setup.bash && python3 /root/kuavo_ws/src/robot_competition/tests/ros_smoke.py'
```

测试覆盖真实录包、失败删除、按成功数补采、平均成绩、Ctrl+C 清理，以及
init/start/success/reset 和 reset 后立即 start 的交接。
这组测试只检查共用框架；Task 1 的物理场景与相机检查见下文。

进程清理和 ROS master、init 回调代码迁移自 openlet；
清理仅针对本次登记的进程及后代，不按全局进程名称批量杀进程。

## 框架迁移阶段验证记录（2026-11-12，接入 task1 前）

- 服务器 Ubuntu 20.04、ROS Noetic，默认运行镜像。
- 独立 competition profile 在最终 .competition/ 构建目录完整复验：63 个包全部成功，16 个依赖包有编译警告，无失败；耗时约 11 分钟。
- 无 ROS 自动化检查：14 项通过。
- 真实 ROS/rosbag：失败 BAG 删除、成功数补采、平均成绩、Ctrl+C 清理、reset/start 交接通过。
- Docker：默认目录重复 setup、自定义含空格目录挂载、宿主机可见写入、挂载冲突拒绝均通过。
- 构建后 rosrun 入口唯一、Python 包导入、统一入口 status 均通过。
- 三个正式任务均标记未实现；未运行或验收 4pro 物理场景。

## Task 1：开关件对齐

评分满分 100：三个物块到达边缘各 20 分，进入收纳箱各 10 分。
必须先取得全部 90 分（边缘 60 + 入箱 30），才奖励 10 分并判定成功。
仅三个物块入箱不再判定完成；边缘、入箱仍各记一次且不扣回。
action/collect 仍在 45 秒未完成时失败；eval 在 55 秒提示一次超时，不扣分、不自动结束。

当前使用 dev 的 biped_s200049 双夹爪模型，接入 dev 的双足 MPC + WBC。
本轮仅支持/验证夹爪版本，灵巧手配置不在这条控制链路的支持范围。

控制链路为：上层动作/模型目标 → dev 手臂轨迹接管和 MPC → WBC → 发布端最终力矩 → /joint_cmd → MuJoCo。
MPC 目标频率 50 Hz；WBC、状态反馈和物理步进目标频率 1000 Hz，物理步长 1 ms。
机器人采用浮动基座、足底接触和重力，不固定基座，不使用本体重力补偿开关，
运行中不覆盖机器人 qpos。仅在物理暂停的启动阶段加载控制器生成的初始状态。
外部手臂目标通过 dev 的 humanoid_VR_hand_control 转成完整轨迹，等待 MPC 完成外部模式接管后运动。
WBC 使用 dev 已有的有界位置/速度插补器，限制关节指令速度和加速度，
避免低频目标直接跳变。两个夹爪默认闭合（主动关节 q=0），标准动作全程保持闭合。
传感器 sensor_time 与原生 MuJoCo 一致，按实际物理步数递增；header.stamp 仍记录发布时刻。

**最终力矩约定：**

- 继续使用 kuavo_msgs/jointCmd 的 /joint_cmd；没有新增力矩指令话题。
- 所有数组长度均为 30：原顺序腿部 12、双臂 14、头部 2，再追加左/右夹爪主动关节
  l_f_bar_1_joint、r_f_bar_1_joint。具体名字顺序与 /joint_states.name 一致。
- joint_q、joint_v 分别为 rad、rad/s，tau 为关节侧 Nm。
  tau 包含 WBC 力矩、发布端跟踪修正和手臂动力学补偿，并在发布前按模型限幅。
  头部使用控制器 PD 加发布端跟踪修正；两个夹爪主动关节的 PD 同样在发布端计算。
- 额外跟踪增益在 config/torque_control.yaml；原生手臂补偿参数来自
  src/mujoco/config/actuator_dynamics_config.yaml。配置和初始状态发布在运行时元数据话题中，不录入训练 BAG。
- frame_id 为 competition_final_tau_v1；joint_kp/joint_kd 全零，tau_ratio 全一，
  control_modes 全 2。MuJoCo 使用单位传动比 motor，接收端只校验与映射，
  不再补偿、计算 PD 或裁剪 tau。不满足约定的消息直接报错并停止物理推进。
- 这项 30 关节约定仅在比赛 launch 启用；默认 dev 启动路径不改变，
  不能把比赛的消息直接接到预期 28 关节的旧接收器。
- 第一份 MPC 规划、新鲜最终力矩及 sim_start 都就绪才推进物理。
  运行中最终力矩或状态反馈中断超过 100 ms 时停止，不能继续用旧指令推进。

训练 BAG 录制以下 14 个话题：
- /cam_h/color/image_raw/compressed、/cam_l/color/image_raw/compressed、/cam_r/color/image_raw/compressed；
- /cam_h/color/camera_info、/cam_l/color/camera_info、/cam_r/color/camera_info；
- /joint_cmd、/joint_states、/tf、/tf_static、/kuavo_arm_traj。
- /sensors_data_raw、/gripper/state、/gripper/command。

/sensors_data_raw 持续发布供 MPC/WBC 使用，并录入新 collect BAG 以适配 LeTools；历史 BAG 不作改写。

/joint_states.effort 是 MuJoCo 实际执行器力矩，不是目标位置误差推算值；
这不等同于关节所受的全部合力矩（重力、碰撞和被动力另属物理响应）。
/competition/* 和 /control_robot_hand_position 不再录入 BAG；运行时话题仍用于控制及调试。
/competition/applied_command 的四个整数依次为
[指令 seq、指令时间戳 ns、物理步结束时间 ns、对应 joint_states 时间戳 ns]；
/competition/control_metadata 发布模型哈希、关节顺序、单位、限幅、补偿/跟踪配置和 seed。
移除这两个录包话题后，BAG 检查仅验证指令/实际状态格式；逐物理步力矩一致性由
tests/live_mpc_wbc.py 在运行时验证，不依靠时间戳猜测对应关系。
内部物块真值和评分状态不进入训练 BAG。此前的历史 BAG 不自动修改。

重新执行 ./run_sim_competition.sh build 后再启动任务。
控制器日志位于 .competition/task1-controller.log；初始化完成前不生成开关件、不开始任务计时。

- 坐标：x 向机器人前方、y 向左、z 向上；传送带向 -y 运动，
  即机器人视角从左到右。右手沿 +x 将盒子推到远离机器人的上侧长边，
  盒子进入边沿 5 mm 区域后，夹爪先后退再抬起；盒子留在带面上继续向右运输，
  最后从 -y 右端自然落入收纳盒。窗口旋转不会改变这些方向定义。
- 白色桌面长 134 cm、宽 60 cm，顶面高 77.5 cm；完整承托传送带和收纳箱。
  桌子沿机器人正前方 +X 前移 10 cm，桌面中心 x=0.53 m；
  传送带独立放在 x=0.44 m（较上一版只前移 1 cm），带宽范围 x=0.275–0.605 m，
  保证右手可达，收纳箱随右端边沿通道对齐。
  传送带中心 y=0，与机器人纵向中心线对齐，长度范围 y=-0.51–0.51 m；
  桌面中心 y=-0.12 m，延伸到收纳箱底部，箱体不嵌入桌面。
  传送带长 102 cm、宽 33 cm，表面高 100 cm，速度 3.8 cm/s；
  四角金属支脚和橡胶脚垫直接接触桌面。整机质量 4 kg（带面主体 3 kg、两侧框架各 0.15 kg、四支脚各 0.15 kg、四脚垫各 0.025 kg），使用自由关节与真实碰撞，
  无固定约束；小推力下靠摩擦保持稳定，夹爪持续施加足够推力时可平移、转动。
  三个开关件均为长 6 × 宽 4 × 高 4 cm，长边沿传送方向；
  白色/黑色壳体带双按钮或翘板外观，装饰不额外改变碰撞包络。
- 每个盒子底面在带面上方 10 cm 生成，整个盒子离边缘至少 2 cm。
  使用框架轮次 seed 随机化横向位置；上一盒子后沿离生成位置前沿
  达到 15 cm 净距后，才生成下一盒子（按物块边沿计算，不是中心距）。盒子离开传送带后由重力/碰撞驱动。
- 收纳盒在传送带右端，靠近出口的外壁距出口 1 mm；沿宽度方向，
  靠近机器人一侧的箱口内沿位于上侧带边向内 4.5 cm（4 cm 物块 + 5 mm），
  即 x=0.560 m；另一侧内沿为 x=0.640 m，箱口净宽为 8 cm。
  箱口对准边沿运输通道；壁厚 1 cm，内部为 8 × 22 × 15 cm，
  外底高 77.5 cm、内底高 78.5 cm、箱口高 93.5 cm。箱底完整放在桌面上，
  带面比箱口高 6.5 cm，物块从右端自然落入箱口。收纳箱固定在桌面位置，
  不会随传送带移动；大幅推离传送带会影响落箱。
- 初始化头部实测俯仰向下 25°；双夹爪前端（手部局部 -Z）水平朝向
  机器人正前方 +X；左右腕分别滚转，使夹爪开合轴（手部局部 X）
  平行桌面、两片夹指左右并排，左右相机安装座均朝上。
  同时验证朝前与滚转姿态，初始化验收角度误差不超过 1°、位置误差不超过 2.5 cm。手部目标参考点分别为
  (0.24, 0.30, 1.08)、(0.24, -0.30, 1.08) m。
  双手向身体方向后撤约 19 cm，完整夹指网格位于带面近侧边沿后方，
  指尖与带面投影保留至少 2 cm 间隙；待机和回位时均不占带面上方。
  以真实夹爪的朝向和开合平面为约束，不通过旋转画面或网格伪装姿态。
  相机沿用 biped_s200049 的 camera_l_base/camera_r_base 安装姿态及
  camera_to_realcam_l/r_frame 镜头位置，随手部真实姿态运动，保留实际画面旋转。
  腕部仿真垂直视场为 95°；这是仿真参数，不代表实机标定值，
  CameraInfo 与该视场一致。初始化不生成盒子、不计时。
  正式开始后只放行右臂/右手控制，左侧保持原位。
  右手接近、推动和撤回使用同一平放朝向，位置平滑过渡，回位恢复上述姿态。
  待物块移动到 y=-0.20 m 后接近，在右手可达区域推动；推动参考点高于带面 4 cm，保证平放的手掌与带面留有间隙。
  下探后等待手部到位，再开始推送；前段较快，进入边沿附近后减速，撤手后再抬起。
  IK 在关节达到限位时固定饱和分量并重新求解其他关节，避免直接裁剪导致停滞。
- 进入指定侧边 5 mm 区域：每盒 20 分；物块碰撞外壳完整进入箱内：
  每盒 10 分；先取得全部 90 分（边沿 60 + 入箱 30），再奖励 10 分并成功。
  按当前旋转姿态计算外壳各方向边界，全部位于四面内壁内侧和箱口以下才算入箱。
  底部允许最多 1 mm 的软接触穿透，侧壁及箱口不使用此容差。
  部分进入、卡箱口和从箱口上方经过不计分；完整进入后立即记一次，不要求停稳。
- action/collect 在 45 秒内未完成才判任务失败；eval 在 55 秒提示一次超时，不扣分、不判失败、不停止动作或评分。掉地、漏推等不提前退出，已经取得的分数保留。
  eval 结束后保留环境和 reset/start 服务，等待下一轮。
- 标准动作通过 ROS 读取内部物体位姿并发送右手目标；不修改盒子位置。
  物体真值和内部成绩状态用于标准动作/调试，不录入训练 BAG。

接触传送采用带面目标速度对应的切向摩擦力，只有盒子真实接触带面时施加，
受库仑摩擦上限约束；接触处使用 MuJoCo 原生扭转摩擦抑制撤手后的持续自转。
带面与物块的显式接触对使用 `condim=4`、`friction=".005 .005 .005 0 0"`：
前两项为小的滑动摩擦系数，第三项为扭转摩擦参数；避免零滑动摩擦与非零扭转
摩擦组合导致 MuJoCo 3.2.3 椭圆摩擦锥求解出现非凸线搜索告警。
带面纹理持续移动；切向驱动力给传送带施加等大反向力及力矩。
生成位置、边沿评分、纹理及标准动作随传送带实际位姿变化。
未通过逐帧改写盒子位姿、隐形侧挡墙或锁定位置实现传送。

### 现代仓储作业区背景

- 参考选定概念图：浅灰墙面、灰色地面、橙色横梁货架、纸箱与蓝色周转箱、
  高窗、卷帘门、打包台、停放的手动搬运车，以及橙色通道线和白色任务区边线。
- 背景由 common/warehouse_scene.py 生成，均为静态无碰撞几何体；
  保留原任务地面碰撞、26 个传送带标记和 4 个场景相机，不新增自由关节。
  同一 XML 用于物理环境、原生窗口副本和三路观测相机。
- 使用简单几何体、哑光材质和两个灯光；只有主灯投影。
  高窗为不透明色板、光影为 MuJoCo 原生效果，不采用概念图的离线写实渲染。
  默认视角稍拉远以展示仓储环境，可继续用原生窗口旋转、平移和缩放。
- 背景可单独移除 add_warehouse(root) 调用及其导入；
  该函数只修改视觉参数和装饰物，不修改任务尺寸、生成规则或评分区域。
- 原有 BAG 保留，但背景和初始姿态变化后的图像分布不同，旧 BAG 不作为当前场景验收数据。

### 控制与观测

| 话题 | 类型 / 约定 |
|---|---|
| /kuavo_arm_traj | sensor_msgs/JointState，position 为左7+右7个关节角，单位度；左侧保持初始化姿态 |
| /control_robot_hand_position | kuavo_msgs/robotHandPosition；只读取右侧，夹爪使用首值 0–100（开→闭）；灵巧手使用6值（拇指2、食指、中指、无名指、小指） |
| /competition/task1/right_target | geometry_msgs/PoseStamped，frame_id=world，米；右手位姿控制，支持位置和四元数朝向；全零四元数沿用旧版固定推动朝向 |
| /sensors_data_raw | kuavo_msgs/sensorsData，本体28个关节观测为弧度；运行时使用并录入 collect BAG |
| /joint_states | sensor_msgs/JointState，本体关节弧度 |
| /cam_h/color/image_raw/compressed | 头部 JPEG（CompressedImage），640×480，目标30 Hz |
| /cam_l/color/image_raw/compressed | 左腕 JPEG，同上 |
| /cam_r/color/image_raw/compressed | 右腕 JPEG，同上 |
| 对应 /camera_info、/tf、/tf_static | 相机内参；机器人动态 TF 与安装链接到 optical frame 的固定外参 |
| /competition/task1/state | 内部调试 JSON：seed、盒子状态、逐盒事件、计时和得分；不录包 |
| /mujoco/box1/pose 至 box3/pose | 内部物体位姿；不录包 |

关节控制与笛卡尔控制二选一，新的关节命令会退出笛卡尔控制。
开始前、结束后不接受任务动作。reset 重建物体、随机状态和控制器。
标准动作使用物体真值作为示范控制器；外部视觉策略通过图像和关节观测控制，
任务模块不会替外部策略自动推盒。

setup 安装 requirements-simulation.txt 中固定版本的 MuJoCo/PyOpenGL。
相机默认使用 EGL GPU 离屏渲染；task 默认另开 MuJoCo 原生交互窗口，--headless 时不打开窗口。
MUJOCO_GL=osmesa 可用于没有 GPU 的调试，但软件渲染帧率较低。
录包包含图像、内参、外参、本体观测和控制命令，不包含物体真值/成绩。

### 采集就绪、TF 与时间对齐

- 等待动作时，物理仿真、MPC/WBC、真实状态、三路相机和手臂保持目标继续发布。
  不冻结机器人，不补零，不把旧状态重新标记为新采样。
- collect 先启动 rosbag，检查全部录制话题的连接，并检查录制进程自身的消息接收计数
  已增长；再检查新鲜数据、图像内参配对及图像时刻的 TF。真实等待数据保留在 BAG 开头。
  就绪检查上限 15 秒，失败指出缺失项且不开始动作。
- 任务开始才启动原有计时；等待不占 action/collect 的 45 秒，eval 仍无此限制。
  不要求各话题在原始 BAG 的第一个纳秒同时出现。
- 三个 optical frame 通过模型导出的静态外参连接 zhead_2_link、camera_l_base、camera_r_base，
  经机器人动态 TF 连到 base_link 和 odom。删除旧 world→optical 边；不假设 world=odom。
  机器人动态部分沿用控制器状态估计，不能将 odom 下的结果当作 MuJoCo 世界真值。
- 跨话题按 header.stamp 对齐：关节反馈和 sensorsData 使用同一份步进后状态的采样时间；
  三路图像及内参使用复制该场景状态时对应的反馈时间，早于渲染/JPEG编码结束。
  sensorsData.sensor_time 仍为控制器使用的物理步进时钟，不直接与相机 header.stamp 混算。
  指令发布时间与执行后状态采样时间存在真实延迟，不强行设为相同时间。
- 成功任务关闭 BAG 后由独立子进程检查实际文件，避免解析数据争用实时仿真线程：话题非空、任务开始前数据覆盖、有限数值与维度、
  时间不倒退、消息序号连续、没有超过 0.5 秒的发布中断、任务期间三路帧及内参配对，
  并逐帧检查到 base_link/odom 的 TF。检查不通过报错，不计为有效采集。
  0.5 秒是完整性拒收门槛，不是相机帧率验收标准；相机仍要求约 30 Hz。
- 每个成功 BAG 同目录保存同名 JSON，例如 task1/task1_001.json，包含
  task_start_ros_ns、task_end_ros_ns、bag_start_ros_ns、seed 及 audit。
  相对任务时间为 (header.stamp.to_nsec() - task_start_ros_ns) / 1e9；负数是等待数据。
  原有 task1/bag_seeds.json 继续保持 {"task1_001.bag": 47} 格式，不改历史 BAG。
- 现有话题名、消息定义、空的可选字段、手臂目标的度与反馈的弧度约定保持不变。
  训练 BAG 不增加 competition 话题。该修复仅改 Python，无需重建 Docker 镜像或 C++ 控制器。

### Task 1 验证命令

```bash
docker exec -e PYTHONDONTWRITEBYTECODE=1 \
  kuavo-robot-competition bash -lc \
  'source /root/kuavo_ws/.competition/devel/setup.bash && python3 -m unittest discover -s /root/kuavo_ws/src/robot_competition/tests -v'

# 使用空闲端口，包含 eval 超过60秒继续控制、reset中立即start、外部控制成功
docker exec -e ROS_MASTER_URI=http://127.0.0.1:11339 -e ROS_HOSTNAME=127.0.0.1 \
  kuavo-robot-competition bash -lc \
  'source /root/kuavo_ws/.competition/devel/setup.bash && python3 /root/kuavo_ws/src/robot_competition/tests/task1_ros_smoke.py'
```

### 录包数据修复验证（2026-11-14）

- 新增 tests/test_recording_data.py：等待保持目标、有效/新鲜数据门槛、缺失/异常 BAG
  拒收、空字段兼容、相机安装外参与 MuJoCo 在不同姿态下的一致性。
- tests/recording_ros_smoke.py 在指定的验证目录运行真实 collect，并在 BAG 校验结束后
  再检查仿真线程和控制器健康状态。使用独立 ROS_MASTER_URI，避免与其他运行实例冲突。
- 最终版本 seed48：100 分、38.87 秒；约 1.20 秒真实等待前缀，不占任务时限。
  任务期间 6,966 次相机到 base_link/odom 的 TF 查询通过；38,906 组原始传感器与关节
  状态按 header.stamp 完全匹配，3,483 张图像均对应同一时刻的关节状态。
  执行力矩在记录的最终 joint_cmd 中有一致数据，受检消息序号无缺口。
- 验证产物在 outputs/validation/recording-readiness-20261114-final，未改生产 BAG。
  失败采集删除、成功编号追加、Ctrl+C 清理、eval reset/多轮流程的 ROS 回归通过。

```bash
docker exec -e PYTHONDONTWRITEBYTECODE=1 \
  -e ROS_MASTER_URI=http://127.0.0.1:11359 -e ROS_HOSTNAME=127.0.0.1 \
  kuavo-robot-competition bash -lc \
  'source /root/kuavo_ws/.competition/devel/setup.bash && python3 /root/kuavo_ws/src/robot_competition/tests/recording_ros_smoke.py /root/kuavo_ws/src/robot_competition/outputs/validation/recording-data --seed 48'
```

以下带日期的验证记录是对应版本的历史证据；话题数量、时限和交接行为以文首现行规则及当前任务说明为准，不能据旧记录判断现版本行为。

### 修复前夹爪版本验证记录（2026-11-12，旧侧箱布局）

- competition 构建：62 个包成功，3 个已有依赖包有警告，无失败。
- 共用框架 15 项测试通过；夹爪的初始化、种子、评分边界和物理动作测试通过。
- 6 个种子的标准动作均在 45 秒内取得 100 分；模拟观测延迟后，种子 1、4、42 仍通过。
- 实际 Docker/ROS 采集：23.84 秒、100 分，成功保存 BAG。
- RTX 4090 EGL 录包：三路相机各 725 帧，分别 29.85 fps，最大帧间隔 40.8 ms。
- BAG 包含图像、内参、外参、动作与关节观测，不包含物体真值/成绩。
- 真实 45 秒无动作超时、初始化命令拦截、reset 中立即 start、外部 ROS 控制、成功通知和退出清理已验证。
- 旧低帧率测试 BAG 存放在 outputs/validation，不留在训练 BAG 的 task1 目录内。
- 本次验收对象为 biped_s200049；灵巧手保留切换配置，不作为本次验收范围。

### 右端落箱与站姿修复验证（2026-11-12，旧 10 cm 间距 / 18 cm 箱宽）

- 验收对象仅为 biped_s200049；灵巧手配置保留，未测试。
- 原模型基座高 0.82 m 配合零位腿部导致鞋底穿地约 6.42 cm；
  现按网格最低点校准，初始和任务结束时双脚网格及接触面误差均小于 1 mm。
- 种子 1、2、3、4、5、42 均 100 分，约 31.78–32.64 秒完成。
  回归检查要求推完时实际盒子边沿进入 5 mm 区域；到达右端之前，
  盒子保持带面支撑，横向外接边界不越出带边（数值容差 0.5 mm）。
- 种子 1、4、42 增加 30 Hz 观测及额外一帧延迟后，仍全部通过同样的路径、评分和时限检查。
- 原生窗口真实 ROS 采集：31.61 秒、100 分；
  BAG 为 20261112T120659_009202Z.bag，三路各 957 帧、29.85 fps，
  最大帧间隔 45.4 ms；图像、动作、关节及 TF 检查通过。
- 旧侧箱布局的 BAG 保留；它们不代表当前右端落箱流程。

仅运行本次夹爪回归（不启动灵巧手测试）：

```bash
docker exec -e PYTHONPATH=/root/kuavo_ws/src/robot_competition/python:/root/kuavo_ws/src/robot_competition/tests \
  kuavo-robot-competition python3 -m unittest \
  test_task1.Conveyor.test_layout_initialization_and_seed \
  test_task1.Conveyor.test_gripper_home_and_cameras \
  test_task1.Conveyor.test_warehouse_is_static_and_visual_only \
  test_task1.Conveyor.test_pose_orientation_and_legacy_position_command \
  test_task1.Conveyor.test_scoring_geometry_once_and_timeout \
  test_task1.Conveyor.test_conveyor_support_mobility_and_frame \
  test_task1.Conveyor.test_gripper_can_push_conveyor \
  test_task1.Conveyor.test_flat_gripper_working_range \
  test_task1.Conveyor.test_standard_action_physics -v
```

### 15 cm 间距、窄箱及腕部相机验证（2026-11-12，旧相机正立姿态）

- 两次后续生成均检查实际边沿净距至少 15 cm，箱口内沿和 8 cm 净宽有几何断言。
- 六组随机种子以及种子 1、4、42 的额外一帧观测延迟均通过：
  三盒依次推到边沿、留在带上运输并从右端入箱，100 分且小于 45 秒。
- 相机检查覆盖左右安装位置、初始化水平/正立角度，以及操作区域中最近、
  最远物块的投影完整落入 320×240 图像；初始化不生成物块。
- 原生窗口真实采集：34.92 秒、100 分；
  新 BAG 为 20261112T123608_071860Z.bag，三路各 1055 帧、29.84 fps，
  最大帧间隔 45.6 ms，观测/动作/TF 与内部真值隔离检查通过。
- 原生窗口评测协议复验通过：45.02 秒无动作超时；reset 后立即 start，
  外部 ROS 策略 100 分，墙钟用时 37.09 秒；退出清理无残留。
- 旧间距、旧箱宽或旧相机参数下的 BAG 保留，不作为本次场景验收数据。

### 仓储背景与夹爪水平姿态验证（2026-11-12）

- 仅验收 biped_s200049；夹爪、相机安装、背景静态/无碰撞、净距、箱口、
  评分边界及位姿命令检查通过；灵巧手未测试。
- 六组随机种子和三组额外观测延迟场景均通过，三盒全部从右端入箱，
  100 分且小于 45 秒；左手保持原位，鞋底贴地。
- 实际模型共 269 个几何体、2 个灯光；夹爪实测前端朝向 +X，
  左右俯仰误差均小于 0.01°。
- 原生窗口真实采集：35.16 秒、100 分。
  BAG 为 20261112T141314_501162Z.bag；三路各 1062 帧、29.85 fps，
  最大帧间隔 43.8 ms，图像/动作/TF 与内部真值隔离检查通过。
- 原生窗口评测复验：45.04 秒无动作超时；reset 后立即 start，
  外部策略 37.43 秒完成、100 分，退出清理通过。

### 白色桌面、可移动传送带及开关件验证（2026-11-12）

- 仅验证 biped_s200049；灵巧手未测试。
- 八项场景检查通过，覆盖初始化/相机、随机生成、仓储背景、位姿命令、
  评分边界、传送带支撑/受力/坐标变换、实际夹爪推动，以及完整任务。
- 六个随机种子及三组额外观测延迟均通过：三件依次推到边沿、留在带上运输、
  从右端入箱，100 分且小于 45 秒；左手保持原位、鞋底贴地。
- 箱体外底与桌面同高；四个脚垫均有桌面接触。8 kg 传送带在 2 N 横向力下
  半秒位移小于 1 mm，80 N 下可移动；真实夹爪持续推压可使传送带移动超过 2 cm。
  移动/旋转后的生成点、边沿评分和带面纹理均跟随实体。
- 原生窗口真实采集：35.77 秒、100 分。
  BAG 为 20261112T145529_963624Z.bag；三路各 1082 帧、29.86 fps，
  最大帧间隔 44.5 ms；观测/动作/TF 与内部真值隔离检查通过。
- 原生窗口评测流程复验通过：无动作 45.04 秒超时；reset 后立即 start，
  外部 ROS 策略 100 分，物理用时 36.18 秒；退出清理通过。
- 头部截图来自上述 BAG 的 18.02 秒帧（原始 320×240 RGB）；
  整体场景截图来自运行中的 MuJoCo 原生窗口。
- 验证期间 MuJoCo 偶有 Linesearch objective is not convex 求解器提示；
  本轮轨迹、接触、分数及时限断言均通过，未出现仿真发散或任务退出。

### 加宽桌面/传送带与夹爪平放修正（2026-11-12）

- 桌宽 60 cm，桌子沿 +X 前移 10 cm；带宽 33 cm，带中心独立放在 x=0.44 m，
  只比上一版前移 1 cm。箱体随出口边沿通道对齐，外底完整落在桌面。
- 修正旧姿态仅保证夹指朝前、实际开合方向却竖直的问题。左右手反向滚转，
  两片夹指左右并排，真实相机安装座朝上；未旋转图片或网格伪装效果。
- 右手使用平放姿态完成整个任务。工作区 IK 与网格间隙检查通过，
  推送参考点高于带面 4 cm，手掌最低点与带面留有至少 2 mm 间隙。
  下探到位后再推送，进入边沿附近减速并撤手；关节限位使用约束后的重新求解。
- 九项夹爪测试通过；包含六个随机种子及三组额外观测延迟，
  均 100 分且小于 45 秒，推完后保持带面支撑并从右端落箱。
  仍沿用完整物块不横向越出带边（0.5 mm 数值容差）的回归检查。
- 最终代码原生窗口采集：37.85 秒、100 分，BAG 为
  20261112T154912_192771Z.bag；三路各 1145 帧、29.85 fps，最大间隔 50.3 ms。
  图像/动作/TF 与内部真值隔离检查通过。
- 三路相机截图取自同一时间戳的真实 RGB 消息；整体场景为原生 MuJoCo 窗口截图。
  本次未测试灵巧手。

### 加长、机器人居中与双手后撤验证（2026-11-13）

- 桌面 134 × 60 cm、传送带 102 × 33 cm；带长中点 y=0 与机器人对齐。
  四角支脚向两端移动，右端窄箱继续完整落在桌面，箱底与桌面同高。
- 待机参考点改为 (0.24, ±0.30, 1.08) m，双手后撤约 19 cm。
  初始化实测整个夹指网格位于带面投影之外，且与近侧边沿至少相距 2 cm；
  保持水平朝前、左右开合，相机安装关系不变。
- 带速改为 3.8 cm/s，仍采用 15 cm 物块边沿净距；纹理扩展为 26 条并按实际带长循环。
  下探到位检查分开处理高度/前后误差与沿带方向的跟随误差，避免延迟观测导致卡住。
- 九项夹爪检查通过；六个种子和三组延迟观测均通过 100 分、45 秒时限、
  横向边沿/带面支撑及左手保持原位的回归断言；灵巧手未测试。
- 最终原生窗口采集：38.00 秒、100 分。
  BAG 为 20261112T161035_961310Z.bag（UTC 文件名）；
  三路各 1147 帧、29.84 fps、最大间隔 47.6 ms，录包内容检查通过。
- 三路截图使用同一观测时间戳，取自上述 BAG；整体图由原生窗口实际截取。
  自由视角稍拉远并下移取景中心，以完整显示加长后的桌面和桌腿。

BAG 帧率检查（填写实际 BAG 路径）：

```bash
docker exec kuavo-robot-competition bash -lc \
  'source /root/kuavo_ws/.competition/devel/setup.bash && python3 /root/kuavo_ws/src/robot_competition/tests/check_task1_bag.py /competition_bags/task1/<时间戳>.bag'
```

## MuJoCo 原生交互窗口

task 默认打开 MuJoCo 原生 GLFW 窗口，已替换 OpenCV 固定视角预览。
默认从机器人正侧方观察桌面，可用鼠标旋转、平移、缩放，用 [ / ] 切换场景相机，Esc 返回自由视角。
执行器控制面板默认隐藏；窗口使用独立模型/状态副本，不运行第二套物理仿真，也不向真实环境回写状态。
窗口暂停、重置或扰动显示副本不会暂停比赛计时或修改真实物体；比赛重置仍使用 /simulator/reset。
头部和左右腕部相机继续用独立 EGL 渲染线程输出 640×480、30 Hz JPEG 压缩图像；观察窗口的视角不影响录包视角。

图形模式使用当前 DISPLAY，未设置时尝试 :0；先检查宿主机和 Docker 的 X11 访问权限。
当前服务器的用户桌面是 :1，SSH 启动窗口时可明确指定：

```bash
DISPLAY=:1 bash run_sim_competition.sh task 1 --action
DISPLAY=:1 bash run_sim_competition.sh task 1 --collect 100 --real
DISPLAY=:1 bash run_sim_competition.sh task 1 --eval
```

无窗口模式显式添加 --headless，不检查 X11，仍输出三路相机并支持采集/评测：

```bash
bash run_sim_competition.sh task 1 --collect 100 --real --headless
bash run_sim_competition.sh task 1 --eval --headless
```

关闭窗口等同于 Ctrl+C：停止整个会话，删除当前未完成的 BAG，保留已成功交付的 BAG；--real 不会在用户关闭窗口后重试。
action 完成后退出；collect 每轮有序关闭旧窗口再打开下一轮；eval 完成后保留窗口，reset 时重建。
后台视图状态队列只保留最新一帧，窗口卡顿不会阻塞物理控制。窗口启动超过 15 秒或异常退出会报错并清理进程。

新增窗口进程回归测试无需 ROS/X11：

```bash
python3 -m unittest discover -s src/robot_competition/tests -p test_native_viewer.py -v
```

实际原生窗口的 reset/start/无超时评测检查（先授权 DISPLAY=:1，11339 端口需空闲）：

```bash
DISPLAY=:1 xhost +SI:localuser:root
docker exec -e COMPETITION_TEST_DISPLAY=:1 -e ROS_MASTER_URI=http://127.0.0.1:11339 -e ROS_HOSTNAME=127.0.0.1 \
  kuavo-robot-competition bash -lc \
  'source /root/kuavo_ws/.competition/devel/setup.bash && python3 /root/kuavo_ws/src/robot_competition/tests/task1_ros_smoke.py'
```

本次窗口改动仅验证 biped_s200049。已验证原生窗口鼠标/键盘操作、带窗口的成功采集、三路约30 fps，
以及 --collect 2 --real 在第二轮关闭窗口后保留第一轮 BAG、删除第二轮临时 BAG 并停止。
窗口进程测试覆盖主动关窗、显示端阻塞时不阻塞物理线程、启动失败时回收子进程。

### MPC/WBC 接入与平稳性修复（2026-11-13）

- 保留 dev 双足 MPC/WBC、浮动基座与真实足底接触；不恢复固定基座或重力抵消。
  最终力矩仍由控制器发布到 /joint_cmd，接收端不再计算 PD、补偿或裁剪。
- 双夹爪初始化及标准动作默认闭合（主动关节目标 0 rad）。
  传感器采样时间按物理步进累计，避免把线程调度抖动传给状态估计。
  手臂使用原生有界 q/v 插补，并限制速度、加速度；补偿及跟踪力矩均在发布前完成。
- 撤手、抬手、返回等待位按实际末端到位情况切换，接近物块时额外检查带面净空。
  修复仅按规划时间切换导致夹爪碰撞并推偏 4 kg 传送带的问题。
  保留传送带质量、摩擦和可推动特性，不通过固定传送带绕过碰撞。
- 随机种子 2/3 实际控制复验：37.948/37.594 秒，均 100 分；
  夹爪最大角度偏移 0.000057/0.000053 rad，逐物理步力矩误差为 0。
  实测物理步进约 1000 Hz，指令发布约 977/980 Hz，MPC 约 50 Hz，
  三路相机约 29.83 FPS；这是服务器实测平均值，不代表硬实时保证。
- 相比旧固定基座方案，浮动基座仍会有正常的微小平衡调整；
  以实际动作平稳性、闭合状态和任务结果验收，不保证轨迹逐帧完全相同。

- 30 项单元测试通过，包含低速实际手部尚未到位时不得提前切换动作的回归检查。
  验证脚本：tests/live_mpc_wbc.py、tests/task1_ros_smoke.py、
  tests/check_task1_bag.py、tests/compare_motion.py。

- 最终带原生窗口采集：37.71 秒、100 分；
  BAG 为 20261113T092738_102261Z.bag。三路各 1144 帧、29.84 FPS，
  最大帧间隔 41.8 ms；38,351 个关联物理步的力矩误差为 0 Nm，
  未录入评分或物块真值。双夹爪最大偏移分别为 0.00000072/0.000059 rad。
- 同为 30 Hz 重采样、5 Hz 高通的右腕三轴速度波动 RMS：
  旧固定基座约 [0.0118, 0.0254, 0.0206] rad/s，
  修复前约 [2.859, 1.295, 1.871]，最终约 [0.0465, 0.0652, 0.0325]。
  相对修复前降低约 95%～98%，仍略高于旧版，不能表述为完全一致。
- 原生窗口评测复验通过：一分钟无动作站立、开始前指令隔离、
  45 秒超时、重置时立即 start，以及外部 ROS 动作脚本重新完成任务。

- 最终原生窗口连续 collect 3：种子 1/2/3 全部成功，耗时
  37.81/37.31/37.63 秒，每轮均 100 分，3 个成功 BAG 均已保留。
  补拍阶段曾有一次 action 非零退出，其终端日志被后续补拍覆盖，原因未确认；
  后续单轮 action 与上述连续采集未复现。不能据此宣称已排除所有偶发失败。

### eval 取消时间限制（2026-11-13）

评测模式同时取消物理时间和墙钟时间的 45 秒终止条件；手臂、夹爪指令和评分在 45 秒后继续工作。action/collect 仍使用 45 秒限制。此前验证记录中的 eval 超时行为属于旧版本。

### 640×480 JPEG 相机输出（2026-11-14）

三路原生渲染为 640×480，目标 30 FPS，JPEG 质量固定为 95。
图像话题改为各相机的 image_raw/compressed，类型 sensor_msgs/CompressedImage，
format 为 rgb8; jpeg compressed bgr8；不再默认发布或录制未压缩 Image。
camera_info 与图像采用相同的相机命名前缀，内参及投影矩阵同步更新；同一帧的图像和参数具有相同时间戳。
读取端可用 cv_bridge.compressed_imgmsg_to_cv2(msg, desired_encoding="rgb8")；
直接用 cv2.imdecode 时得到 BGR，按需要转为 RGB。历史 BAG 不自动转换。
三路 JPEG、三路 camera_info 和原有六个机器人话题共 12 个录包话题，仍排除 /competition/*。
相机安装、视场角、动作评分、action/collect 的 45 秒限制及 eval 无时间限制均保持不变。

实际验证（2026-11-14）：
- 32 项单元测试通过；原生窗口 eval 在 60 秒后仍接受手臂和夹爪指令，
  重置后外部动作脚本于 37.62 秒完成，100 分。
- collect 单轮 37.71 秒、100 分；BAG：
  /competition_bags/task1/20261114T014928_296064Z.bag。
  逐帧解码确认三路均为 640×480，帧率均约 29.85 FPS，最大帧间隔 44 ms，
  camera_info 内参、时间戳及 12 个话题白名单均通过检查。
- 头部/左腕/右腕每帧平均 JPEG 为 53.9/64.6/63.3 KB。
  该轮图像载荷 208.3 MB，同帧数未压缩 RGB 理论载荷 3166.6 MB，
  图像部分缩小约 15.2 倍；包含机器人话题的整份 BAG 为 380.7 MB（十进制）。
- 独立运控验证：物理步进 1000.07 Hz、joint_cmd 发布 977.61 Hz、MPC 50.00 Hz，
  实际施加力矩与对应 joint_cmd.tau 的最大误差为 0，夹爪维持闭合；
  该轮 37.96 秒、100 分。这里只验证本次相机改动的回归，
  不表示此前记录的偶发退出问题已经修复。
- 原生窗口完整录像为 43.2 秒，包含三个物块入箱后的画面；三路相机截图
  直接由同步 CompressedImage 解码获取。


### 相机话题命名统一（2026-11-14）

三路 RGB 图像统一为 /cam_h/color/image_raw/compressed、
/cam_l/color/image_raw/compressed、/cam_r/color/image_raw/compressed，
与 ICRA 和 dev 赛事仿真文档一致。对应内参话题为
/cam_h/color/camera_info、/cam_l/color/camera_info、/cam_r/color/camera_info。
发布、录包连接检查、录包白名单及测试订阅同步更新；
本任务三路 RGB 及内参不再使用旧 /camera/ 前缀，已有 BAG 保持原名称，历史验证记录按当时版本理解。
订阅端需迁移到上述新名称；图像仍为 640×480、目标 30 FPS、JPEG 质量 95，
消息类型和相机坐标系 frame_id 保持不变。

更名后实际采集验证：37.71 秒、100 分；
/competition_bags/task1/20261114T020849_366863Z.bag 的 12 个话题白名单检查通过，
三路新名称 JPEG 均为 640×480、约 29.86 FPS，对应 camera_info 配对通过。

### 动作平滑与全生成范围修复（2026-11-14）

本节更新上面的平稳性实现与验收记录，保留 MPC/WBC、浮动基座、足底接触、
最终 /joint_cmd.tau 直通执行和原有评分规则。

- 标准动作的阶段过渡采用五次曲线，撤离阶段保留进入时的速度；三个物块之间
  在安全高度等候，完成三个物块后才回初始位，减少重复往返。
- 30 Hz 观测与约 50 Hz 动作发布之间只对参考时间和物块纵向位置做最多 50 ms
  的短时外推，时间保持单调。边缘得分与动作完成仍依据实际观测的物块轮廓。
- 所有种子统一使用已检查可达性的接近走廊，避免近侧物块的高位目标超出手臂
  工作范围。实际末端净空和到位条件仍保留；目标停滞时在走廊内重新规划，
  不按种子写特例，也不改变生成范围、碰撞、质量或摩擦。
- 保留控制器原生有界 q/v 插补；加速度上限为 8 rad/s²、速度上限为 2 rad/s、
  位置跟踪系数为 35 rad/s（不是 MPC/WBC 运行频率）。Kp/Kd 保持原值。
  不叠加 Python 参考滤波器或原始差分速度前馈，MuJoCo 接收端不再改算力矩。

以下是加入颜色随机化之前的历史几何分类与验证命令；现行脚本和选样见后文。
当时只生成 1..120 的位置清单，
无需运行 120 次仿真。按生成区间 [0.315, 0.565] m 等分近/中/远三段；
若三个物块同段，分别归入近侧、中部、远侧；其余按生成次序的 X 坐标变化
归入由近到远、由远到近、远近交替。各类均有两例，选取边界接近、
较大换位幅度，以及交替运动的两种方向，不根据测试结果挑选容易通过的种子。

| 类别 | 120 个种子中的数量 | 验证种子 |
| --- | ---: | --- |
| 三个均在近侧 | 4 | 65、86 |
| 三个均在中部 | 6 | 30、79 |
| 三个均在远侧 | 2 | 8、24 |
| 由近到远 | 17 | 90、62 |
| 由远到近 | 19 | 118、63 |
| 远近交替 | 72 | 48、113 |

在已 source ROS 和 .competition/devel 的容器内执行：

```bash
python3 src/robot_competition/tests/select_scene_seeds.py > .competition/smooth-scene-classes.json
ROS_MASTER_URI=http://127.0.0.1:11331 OPENBLAS_NUM_THREADS=1 \
  flock -n /tmp/robot_competition.lock python3 src/robot_competition/tests/live_mpc_wbc.py \
  --stand 0 --external-policy --seeds 65 86 30 79 8 24 90 62 118 63 48 113 \
  --output .competition/smooth-classified12
```

每轮使用正式外部动作脚本、原有 45 秒时限及 100 分要求，并检查相机、控制频率、
夹爪闭合、逐物理步力矩一致性。报告保存生成位置和生产代码 SHA256，
用于核对分类、执行代码及结果；遇到失败立即停止，不跳过失败种子。
有限代表场景和边界验证不等价于证明任意种子、任意外界扰动都成功。

验收结果：
- 六类各两例，共 12/12 例通过，全部 100 分，耗时 37.461～37.847 秒。
  各轮报告中的四个生产文件 SHA256 均与当前文件一致，生成位置与分类清单一致。
- 此前八组最近/最远位置组合全部 100 分，耗时 37.152～37.658 秒；
  边界报告生成较早，未记录生产文件 SHA256，该组仅作为补充边界结果，未纳入本次生产文件哈希一致性验证。
- 分类测试的物理步进约 1000 Hz，joint_cmd 发布约 973～983 Hz，三路相机最低
  平均 29.84 FPS。逐物理步实际力矩与对应 joint_cmd.tau 的最大误差均为 0，
  双夹爪最大偏移约 0.000061 rad。38 项单元测试通过。
- 正式 collect 对照（同种子 1）：修复前 BAG 20261114T020849_366863Z.bag，
  修复后 BAG 20261114T031625_419828Z.bag，修复后 37.66 秒、100 分。
  使用物理采样时间、1000 Hz 反馈及 5 Hz 高通，右腕三轴速度波动 RMS 从
  0.03787 降至 0.02041 rad/s（约降低 46%）；右臂峰值速度从 3.33 降至
  2.05 rad/s。该降幅仅是同种子对照结果，不代表全部随机场景的统一降幅。
  旧记录中的 30 Hz 重采样指标与本节采样带宽不同，不直接横向比较。
- 正式 BAG 检查通过：三路原生 640×480 JPEG、各约 29.86 FPS、12 话题白名单。
- 原 120 轮逐轮测试按用户要求中止（前五轮成功，第六轮人为中断），改为上述
  分类验证；没有完成或宣称完成全 120 轮实测。
- 原生窗口复验：eval 超过 60 秒仍接收手臂/夹爪指令，reset/提前 start 后
  外部正式动作于 37.48 秒完成、100 分。完整窗口录像为 43.2 秒（1280×720、30 FPS），
  保留全部物块入箱后的画面；三路截图直接由同步的 640×480 JPEG 话题解码。

### 多轮任务与种子映射验收（2026-11-14）

- 统一入口支持 --action [N]、--collect [N]、--eval [N] 和 --seed S [S ...]；
  action/collect 省略数量为 1，eval 省略数量为持续评测，默认起始种子为 47。
- 真实 MuJoCo action 两轮使用 47、48，均 100 分，耗时 37.55、37.74 秒；
  不填写 --seed 的 collect 使用 47，37.69 秒、100 分，
  task1_001.bag 与 bag_seeds.json 中的 47 对应一致。验证 BAG 存于
  仓库 .competition/seed-rounds-live/bags，未混入常规采集目录。
- 真实 ROS 框架测试验证失败种子47丢弃、成功种子80/82分别映射到001/002；
  旧映射保留，Ctrl+C 清理正确。持续 eval 的初始 reset 不消耗47，
  后续为48；有限 eval 验证 [10,30,31]、重置失败计数、最后成功通知及无额外场景。
- 自动化检查覆盖默认值、顺序/重复/补齐、参数互斥和越界、Docker转发、
  并发映射追加、写入失败回滚，以及映射提交后中断时保留已完整交付的BAG。
  日志：.competition/seed-rounds-unit.log、.competition/seed-rounds-ros-smoke.log。

### 物块颜色和独立灯光随机化（2026-11-14）

- 三个开关件分别以 50% 概率选择已有黑/白外观，允许全黑、全白或混合。
  颜色使用 seed 派生的独立随机序列；原有位置随机序列和生成范围保持不变。
- 每次 Scene 初始化（包括 reset 重建）通过系统随机源抽选一次灯光：
  中性白、暖白、浅黄、浅橙、浅粉、浅紫、浅蓝、薄荷绿，各 1/8 概率。
  该抽选与任务 seed 无关，允许连续重复；一轮内不会重新抽选或闪烁。
- 彩色照明覆盖地面白框：X=[-0.70, 1.30] m、Y=[-1.15, 1.05] m，
  共 2.0×2.2 m。白框与灯光开口共用 WORK_ZONE_X/Y，不靠目测对齐。
- 采用固定向下的 workzone_color 平行光及 2.95 m 高的四块无碰撞、零质量顶部遮光板，
  用 MuJoCo 原生阴影形成矩形照明；普通圆形聚光灯不能同时覆盖四角并限制框外溢光。
  框内机器人、桌面、传送带、箱子和地面接受彩色直射光，背光面及遮挡处保留真实阴影。
  照明不改变物体材质，也不会给相机画面加滤镜；无需 GPU 着色器修改。
- 仓库原有两盏灯保持中性色，原主灯移至遮光板下方（Z=2.85 m）。
  为避免白桌和机器人过曝，中性主灯 diffuse 调为 0.25，headlight 的中性
  ambient/diffuse 调为 0.50/0.10；这是补光强度调整，不是相机标定或图像处理。
  相机位置、朝向、内参、视场角、640×480、30 FPS、JPEG 参数及话题均不修改。
- 八种工作区灯光的 diffuse RGB：中性白=(.35,.35,.35)、暖白=(.65,.40,.17)、
  浅黄=(.65,.60,.06)、浅橙=(.72,.28,.05)、浅粉=(.68,.10,.34)、
  浅紫=(.43,.08,.70)、浅蓝=(.04,.30,.70)、薄荷绿=(.05,.65,.32)。
- 每轮构建并缓存一份 scene.xml，物理模型、原生窗口与相机模型都读取它。
  截图诊断同时保存并读取这份 XML，不能在渲染端再次随机生成外观。
- 终端输出 seed、黑白顺序及灯光名称；内部场景状态包含 box_colors 和 light。
  不增加 BAG 话题，bag_seeds.json 继续仅记录 BAG→seed。
  同版本同 seed 能重建物块位置/颜色，不能据此重建当时独立随机的灯光。

当前分类脚本 tests/select_scene_seeds.py 从默认起点 47 生成 120 个种子（47～166），
按三个物块的黑白顺序分为八类，每类选两例，共 16 例。B=黑、W=白。
选样先覆盖少见的位置类别，再选择换位幅度大或距离边界近的案例；
未按执行结果筛选、跳过失败案例。

| 颜色顺序 | 类内种子数 | 验证种子 |
| --- | ---: | --- |
| BBB | 13 | 64、62 |
| BBW | 17 | 141、106 |
| BWB | 16 | 60、97 |
| BWW | 16 | 113、122 |
| WBB | 15 | 149、152 |
| WBW | 15 | 78、137 |
| WWB | 16 | 58、65 |
| WWW | 12 | 105、119 |

按原有近/中/远三段及换位方向统计，这 120 例中分别有：
近侧 7、中部 5、远侧 1、由近到远 16、由远到近 23、交替 68。
选出的 16 例对应覆盖 2、2、1、3、3、5；唯一全远侧种子149已包含。
灯光不能由 seed 分类，因此单独渲染全部八种预设，并记录实际稳定性测试抽到的灯光。

容器内 source ROS 和 competition/devel 后可复测：

```bash
python3 src/robot_competition/tests/select_scene_seeds.py > .competition/appearance-classes.json
ROS_MASTER_URI=http://127.0.0.1:11331 OPENBLAS_NUM_THREADS=1 \
  flock -n /tmp/robot_competition.lock python3 src/robot_competition/tests/live_mpc_wbc.py \
  --stand 0 --external-policy --seeds 64 62 141 106 60 97 113 122 149 152 78 137 58 65 105 119 \
  --output .competition/appearance-validation
```

### 历史：白框局部照明调整前的分类验收（2026-11-14）

- 52 项单元测试通过；八种灯光均完成三路相机及场景渲染检查。
- 上述 16 个代表种子全部通过真实 MPC/WBC、外部标准动作进程和 MuJoCo 验证，均为 100 分，完成时间 37.370～37.633 秒。
- 本批独立随机灯光恰好覆盖全部八种预设；没有固定或重抽灯光来挑选结果。
- 三路相机最低实测 29.84 FPS；物理步进 999.98～1000.05 Hz。逐步核验实际执行力矩与 /joint_cmd 的 tau 差值为 0，夹爪闭合偏差最大 0.000067 rad，无跌倒或超时。
- 任务运行期间机身 X/Y/Z 位移峰峰值最大分别为 27.38/10.02/3.40 mm；动作活跃阶段右臂关节速度 5 Hz 以上波动 RMS 最大 0.0313 rad/s。位移峰峰值包含正常身体调整，不等同于抖动幅度。
- 证据：.competition/appearance-classes.json、appearance-summary.json、appearance-unit.log，以及 appearance-validation/seed-*/report.json、motion.npz 和 scene.xml。报告记录参与运行的源码 SHA-256，并已核对当前代码一致。
- 本次按要求分类抽测 16 例，未运行全部 120 例；结果不构成任意种子必定成功的保证。

### 白框内局部彩色照明验收（2026-11-14）

- 53 项单元测试通过，包含遮光开口射线检查、灯光与相机模型一致性、seed 复现检查。
- 八色均完成场景、三路相机及俯视图的 MuJoCo 实际渲染。相对中性白，框外可见地面
  （排除边界 8 cm）像素差为 0；彩色模式框内可见地面平均 RGB 绝对差为 22.34～35.36/255。
- 与调整前保存模型比较，原有物体质量、惯量、摩擦、碰撞、执行器、相机标定、传感器及材质值完全一致；
  相同状态运行 20 个物理步，qpos/qvel 逐元素一致。只新增四块无碰撞的顶部遮光板。
- MPC/WBC + MuJoCo 完整任务：seed=47，灯光=浅黄，100 分，37.538 秒，三相机最低 29.83 FPS，物理步进 1000.00 Hz，执行力矩与 /joint_cmd 的差值为 0。
- MPC/WBC + MuJoCo 完整任务：seed=48，灯光=中性白，100 分，37.586 秒，三相机最低 29.82 FPS，物理步进 1000.00 Hz，执行力矩与 /joint_cmd 的差值为 0。
- 本轮运行两例控制回归；此前 120 种子分类、16 例验证属于上一版灯光，不能视作本版重新跑过。
- 证据：.competition/zone-lighting-unit.log、zone-lighting-preview/、zone-lighting-physics-check.txt、
  workzone-summary.json 及 workzone-validation/seed-*/report.json。
  场景预览固定物块布局以便比较颜色，运行时仍按 seed 随机生成。

八色渲染复查（容器内仓库根目录，需一个已有仿真 state.npz）：

```bash
python3 src/robot_competition/tests/render_lighting.py \
  .competition/workzone-validation/seed-47/state.npz .competition/zone-lighting-preview
```

### 终端评分日志验收（2026-11-14）

- 56 项单元测试通过，覆盖三种模式、重复采样、合并分项、文件写入失败、无效轮次和中断汇总。
- 完整 MuJoCo action 验证 seed=47，最终 100 分；6 次过程得分输出，最后入箱与完成奖励分别列明，轮末和最终汇总各一次。
- 已逐项核对新增分之和、本轮累计分及四个成绩文件。collect/eval 的共用入口和退出路径由测试覆盖，本次未重复运行它们的完整机器人任务。
- 证据保存在 .competition/score-logging-unit.log、score-logging-live.log、score-logging-summary.json；真实任务的成绩写入独立的 .competition/score-logging-live/scores，不覆盖已有 outputs/scores。


### 带面接触非凸线搜索告警修复（2026-11-14）

- 触发点：带面与物块显式接触对原先使用 `condim=4`、零滑动摩擦和
  非零扭转摩擦；在 MuJoCo 3.2.3 的椭圆摩擦锥下产生数值不稳定。
  使用生产接触参数、仅保留带面与旋转物块即可复现，不依赖 MPC/WBC。
- 修复：仅将该接触对两个滑动摩擦系数由 0 改为 0.005，保持扭转参数
  0.005、运动带面切向力模型、物体质量、求解器和 1 ms 步长不变。
  未屏蔽告警，未修改 MuJoCo 版本或 Docker 镜像。
- 对照：66 组初始转速中，旧参数 41 组触发、共 63 次告警；新参数
  同组测试零告警。隔离测试稳定输送速度由约 0.038 降至 0.036774 m/s
  （约 3.2%），仍可输送并抑制持续自转。
- 回归测试 `tests/test_contact_solver.py` 从实际场景提取接触参数；
  修改前两个旋转工况均失败，修改后均通过，检查告警、有限加速度、
  自转衰减和持续输送。
- 完整 MPC/WBC + MuJoCo 外部标准动作验证：seed 47、126、149、48
  均 100 分，分别用时 38.776、38.692、38.752、38.717 秒，全部零告警。
  126/149 分别覆盖默认 120 个种子中平均生成位置最近/最远的布局。
  物理步进 999.96～1000.02 Hz，三路相机实测至少 29.82 FPS，
  `/joint_cmd` 与实际执行器力矩误差均为 0。
- 同 seed 47 对照：旧配置本轮未触发告警，37.467 秒；新配置 38.776 秒。
  右臂 5 Hz 以上速度波动 RMS 的向量范数由 0.03351 降至 0.02960 rad/s；
  这是单轮对照，不代表所有随机场景的稳定性保证。
- 验证产物：`.competition/linesearch-baseline/`、`.competition/linesearch-fixed/`，
  未覆盖生产 BAG 或评分目录。

- 全失败超时实测（seed 126，保留真实 MPC/WBC、相机、传送带和录包，
  仅在测试入口将动作进程换成长时间等待，使三个物块均不被推动）：
  action/collect 均 0 分、三个物块均已生成、原因 timeout、零 MuJoCo 告警。
  action 实际失败报告 45.041 秒、物理任务计时 45.001 秒；collect 实际失败
  报告 45.010 秒、物理任务计时 44.960 秒（墙钟先到限时）。
  结果检查每 50 ms 一次，故终端可能比 45 秒晚几十毫秒；不是严格实时截止。
  两轮含初始化/清理的总时间分别为 61.105/61.437 秒，不含外部 ROS master
  的启动和最终关闭。45 秒是单轮任务执行限时，不是整个命令耗时。
  collect 失败后未留下 BAG、partial/active 文件或 seed 映射；eval 不受影响。
  证据：`.competition/linesearch-timeout/report.json`、`linesearch-timeout.log`。
- 完整单元回归 60 项通过（`.competition/linesearch-unit.log`）；测试进程已清理。


### 告警修复后 120 场景分类复验（2026-11-14）

范围：seed 47～166 共 120 个随机场景。沿用 8 种有序黑白排列分类，每类选 2 个不同 seed，实际运行 16 轮完整 MPC/WBC + MuJoCo 标准动作。
选择同时覆盖 6 种位置布局：120 个 seed 中全远侧只有 1 个，已纳入；其余位置类型至少覆盖 2 个。灯光继续独立随机，实际值逐轮记录。

结论：16/16 通过，总分 1600、平均分 100，全部在 45 秒内成功，MuJoCo 告警为 0。
任务用时 38.539～38.827 秒；三路相机 29.81～29.85 FPS；物理步进 999.93～1000.04 Hz。
实际执行器力矩与 /joint_cmd 最大误差为 0。全部实际物块位置/颜色与分类表一致；全部已记录源文件 SHA-256 与当前工作区一致。

| 物块颜色顺序 | 两个 seed | 得分 | 告警 |
|---|---|---|---|
| 黑黑黑 | 64、62 | 100 / 100 | 0 / 0 |
| 黑黑白 | 141、106 | 100 / 100 | 0 / 0 |
| 黑白黑 | 60、97 | 100 / 100 | 0 / 0 |
| 黑白白 | 113、122 | 100 / 100 | 0 / 0 |
| 白黑黑 | 149、152 | 100 / 100 | 0 / 0 |
| 白黑白 | 78、137 | 100 / 100 | 0 / 0 |
| 白白黑 | 58、65 | 100 / 100 | 0 / 0 |
| 白白白 | 105、119 | 100 / 100 | 0 / 0 |

| 位置类型 | 120 个场景中的数量 | 验证数量 |
|---|---:|---:|
| 往返变化 | 68 | 5 |
| 向内递进 | 23 | 3 |
| 向外递进 | 16 | 3 |
| 中间 | 5 | 2 |
| 近侧 | 7 | 2 |
| 远侧 | 1 | 1 |

| seed | 布局 | 实际灯光 | 得分 | 任务秒数 | 最低相机 FPS | 物理 Hz |
|---:|---|---|---:|---:|---:|---:|
| 64 | 中间 | 浅紫 | 100 | 38.757 | 29.83 | 1000.00 |
| 62 | 向外递进 | 暖白 | 100 | 38.779 | 29.83 | 1000.00 |
| 141 | 向内递进 | 浅紫 | 100 | 38.644 | 29.82 | 999.98 |
| 106 | 往返变化 | 薄荷绿 | 100 | 38.786 | 29.83 | 999.98 |
| 60 | 近侧 | 浅黄 | 100 | 38.539 | 29.85 | 1000.00 |
| 97 | 往返变化 | 暖白 | 100 | 38.818 | 29.81 | 999.98 |
| 113 | 往返变化 | 浅粉 | 100 | 38.735 | 29.84 | 1000.00 |
| 122 | 往返变化 | 浅黄 | 100 | 38.777 | 29.82 | 999.95 |
| 149 | 远侧 | 薄荷绿 | 100 | 38.768 | 29.82 | 999.99 |
| 152 | 向内递进 | 浅粉 | 100 | 38.732 | 29.84 | 999.93 |
| 78 | 向外递进 | 浅橙 | 100 | 38.755 | 29.83 | 999.97 |
| 137 | 往返变化 | 浅粉 | 100 | 38.827 | 29.84 | 1000.03 |
| 58 | 中间 | 浅黄 | 100 | 38.708 | 29.84 | 999.98 |
| 65 | 近侧 | 浅粉 | 100 | 38.605 | 29.84 | 1000.04 |
| 105 | 向外递进 | 浅黄 | 100 | 38.730 | 29.82 | 1000.00 |
| 119 | 向内递进 | 浅蓝 | 100 | 38.702 | 29.82 | 999.98 |

这是分类抽样的 16 轮验证，不是全部 120 轮实跑，也不保证任意未测试场景必然成功。
测试输出独立于生产 BAG 和成绩目录；本轮没有修改仿真参数或控制代码。
服务器完整产物：/home/zhangyutao/kuavo-workspace/kuavo-ros-control/.competition/linesearch-classified120/。

### 观测、头部标定与每轮追溯

详见 [OBSERVATIONS.md](OBSERVATIONS.md)。头部重力补偿在 `/joint_cmd` 发布端完成；三种模式共用准备检查。每轮日志位于 `.competition/runs/`，成功 BAG 的同名 JSON 包含本轮来源与实际场景参数；已有 `bag_seeds.json` 格式不变。

### 初始化失稳与批量采集恢复（2026-11-15）

比赛最终力矩模式下，WeightedWbc 和 StandUpWbc 检查 QP 求解返回码、
最终求解状态、解的有限性和约束残差（绝对残差上限 1e-5）。
不合格的解不会发布或更新上一有效解；控制线程记录
`[competition_wbc_fault]` 并停止出力，仿真保留首个控制故障。
其他控制模式沿用原行为。原有 100 ms 力矩中断和姿态安全保护继续生效。

手臂控制模式切换前后，必须连续 1 秒满足站姿检查，且观察至少 3 秒：
机身倾角小于 10°、高度距初始值小于 3 cm，机身线速度/角速度、
关节速度满足现有 ready_limits。15 秒仍未满足则初始化失败。
此阶段不生成任务物块、不开始 action/collect 的 45 秒计时。

仅已识别的初始化控制失败可以继续下一轮：姿态保护、
明确的 WBC 求解错误、站姿稳定超时。action/collect 的失败尝试照常消耗
一个 seed；collect --real 仍只计成功 BAG，失败不占成功编号、不写
bag_seeds.json、不计入有效平均分。连续 3 次初始化失败停止整批运行，
初始化成功即清零连续失败计数。未知错误、磁盘错误、用户 Ctrl+C、
正式任务中的控制故障仍会停止；eval 的外部控制协议和无限时规则不变。

诊断位于 .competition/runs/<本轮目录>/：
- startup.npz/json：初始化物理状态、施加力矩、指令编号/接收年龄、
  物理循环间隔，以及已有控制器目标/观测话题和 ROS 日志。
- control-failure.npz/json、failure.npz、task1-controller.log：
  故障前数据与原始错误；先报控制器原因，避免后续退出错误覆盖。
- 初始化物理记录最多保留最近 30000 帧，控制器观测最多 4000 条，
  日志最多 2000 条；采用内存缓冲，保存时写盘。初始化成功后释放物理
  缓冲并取消额外观测订阅，仅继续监听控制故障日志。
- 正式 BAG 仍录制原有 11 个话题，不增加诊断或 sensors_data_raw 话题。

C++ 修改需要重新执行 build；Docker 镜像与采集目录挂载无须调整。

本轮验证：83 项 Python 单元测试和独立 QP 校验测试通过；按默认 seed
47～166 的 120 个场景分为 8 个颜色类别、兼顾位置类别，每类 2 个，
共 16 个代表场景，再加 seed=215，17 轮全部 100 分，任务耗时
38.581～38.779 秒。真实姿态故障注入验证单次恢复、连续 3 次停止；
恢复后 collect 成功保存 seed=216 的 BAG。原生窗口下 seed=215
另录一包，100 分、38.96 秒，11 个话题、640×480 JPEG/30 FPS 和
TF 相机几何检查通过。正式 168 个 BAG 的文件状态及 seed 映射未变。
详见 .competition/startup-fix-report.md。

边界：原控制逻辑加诊断后的 4 次初始化未复现历史偶发失稳；本轮修复了
已确认的求解结果检查、切换门槛和批量异常处理问题，不能据此认定
历史第一次失稳的触发因素已经被证实或保证任意次数永不失败。


### LeTools rq2f85 录包兼容（2026-11-15）

保留 /joint_states 和原有 11 路录制，增加 /sensors_data_raw 录制及两个只读兼容发布。
/gripper/state 和 /gripper/command 使用 sensor_msgs/JointState，name 固定为
[left_gripper, right_gripper]，frame_id 为 competition_gripper_rq2f85_v1。
position 是兼容编码而非模型原始弧度；velocity/effort 留空，原始关节反馈保留于 /joint_states。

当前控制范围 q=-0.4 为张开目标、q=0 为闭合（不是 URDF 硬限位）。
闭合程度 c=clip((q+0.4)/0.4,0,1)，反馈 position=0.8*c，
指令 position=255*c；LeTools rq2f85 默认非二值归一化后均为 0 张开、1 闭合。
反馈读取当前 MuJoCo 关节位置并继承反馈采样时间；指令只读取校验通过的 /joint_cmd
最后两项目标角度并继承源指令时间。它记录被接收的控制目标，不保证每条指令均被物理步采用，
精确执行关联仍以已有 applied_commands 元数据为准。
两个兼容发布不参与执行，也不修改原来的最终力矩。

新增话题参与 collect 就绪、字段/时间/连续性及关闭后 BAG 完整性检查。
LeTools 使用 4pro、rq2f85、both、is_binary=false 时输出双臂和夹爪共16维 state/action；
不改变 LeTools 源代码，不将 TF 或最终力矩自动加入训练特征。

验证：相关11项单元/回归测试通过；独立采集 seed47、48 均100分（38.80秒、38.90秒），
14话题检查及最终力矩执行关联通过。未修改的 LeTools rq2f85 数转成功：
2 episodes、830帧、10Hz、16维 state/action；三路640×480视频各830帧完整解码通过。
验证目录：outputs/validation/letools_compat_20261115_pq_uykvv；input_bags 为两包及元数据，converted/lerobot 为数据集。
旧200包大小/修改时间及LeTools配置和源码保持不变。

### 实时性能诊断

每轮运行目录 `.competition/runs/<时间>-<模式>-seed<编号>-<标识>/performance.jsonl`
每约 5 秒追加一条汇总，异常暂停和关闭时也保存。不会写入 BAG，不新增 ROS 话题。
记录累计落后、物理步数、仿真/反馈/传感器时间、物块数量、内存和线程数，以及：

- `physics_loop`：整次物理循环（不含主动睡眠）；`physics_lock_wait`：等待场景锁。
- `scene_step`：场景计算总耗时；其中 `belt_and_spawn`、`mujoco_step_forward`、
  `stripes_and_score` 分别记录传送带/生成、物理积分及观测刷新、条纹/评分。
- `feedback`：真实状态组装和发布；`command_callback`：最终力矩校验及入队。
- `scene_publish_viewer`：场景状态与窗口快照发布；相机的等待、复制和渲染编码发布分别记录。
- `mean_ms` 为本统计区间每次调用的平均耗时，`total_mean_ms` 和 `max_ms` 为本轮累计均值和峰值。
  总项包含子项，不可把所有阶段相加；回调统计不包含 ROS 消息反序列化。

累计落后超过 0.25 秒时，终端每约 5 秒提示一次诊断路径。
**eval 超过 2 秒只告警并继续运行**，持续记录当前及峰值落后量；action、collect 超过 2 秒仍暂停。
告警在监控线程输出，不在物理循环逐步打印。指令中断、无效数值和控制器退出等异常保护保持不变。
统计写盘和终端输出在管理线程执行，不进入 1 kHz 物理循环。
MuJoCo 步长仍为 1 ms；不丢步、不修改时钟起点追平落后。
`sensor_time` 仍为起始时间加物理步数，关节反馈使用步进后的采样时间，
相机图像和内参沿用复制状态对应的反馈时间。

### CPU 调度、消息和几何计算

物理线程启动时读取其允许使用的 CPU 的 `cpufreq/base_frequency`，选择其中基频最高的一组。
本机 i9-14900KF 对应 CPU 0–15。只设置当前物理线程的 CPU 亲和性，不修改进程优先级，
不独占核心，也不调整相机、ROS、模型推理或 MPC/WBC 线程。
如果内核未提供完整信息、CPU 同频或设置权限不足，则保留原调度。
每轮 `performance.jsonl` 的 `physics_affinity` 保存原允许范围、实际范围和原生线程 ID。

关节状态和传感器消息对象仅由物理线程复用，每次发布前更新全部采样字段。
这两个话题不是 latched 发布：rospy 在入发送队列前同步序列化为独立字节，
因此后续对象更新不会改变已经发送或排队的数据。话题频率、字段和采样时间语义不变。

评分在每个物理步内统一计算三件物块的世界/传送带坐标与包围盒，
精确相交检查复用该步结果；没有跨步缓存，也没有降低评分检查频率。
5 mm 边沿、入箱、单件计分一次以及 90 分后奖励规则保持不变。

### 正式轮次、完整入箱和手部碰撞球（2026-11-16）

- 三种模式的正式成绩轮次都在共享 Episode.start 首次成功时增加；eval 的
  重复 start、被拒绝 start、准备和 reset 均不增加轮次。日志与 JSON 使用同一编号。
- 开始前成绩为 round=0 / preparing；reset 后保留上一轮结果，下一次有效 start
  才切换到新轮的 running / 0 分。准备日志不表示已经开始。
- 正常结算的 0 分属于有效成绩；技术异常轮排除平均分但保留已开始的编号。
  collect 尝试次数、成功 BAG 数与正式成绩轮次分别统计，--real 和 seed 尝试序列不变。
- 比赛场景移除 zarm_l7_link / zarm_r7_link 下半径 5 mm 的旧球形碰撞体，
  不再显示也不再接触；真实夹爪网格、脚底六点接触、IMU和控制参考 site 均保留。
- 新入箱标准影响三种模式，旧历史成绩不自动改写，不能直接视为通过新标准。

本次验证：75 项针对性测试通过；真实 ROS 的重复 start、开始前 reset、reset 后立即 start、
有限 1/3 轮退出和采集清理通过。新规则下 seed47 实际 collect 为 100 分、38.98 秒，
14 个话题 BAG 检查通过，38,908 条执行力矩与状态关联一致；仅验证这一轮真实采集，
不代表已完成全部随机种子或 ACT 模型评测。

### 采集质量拒收与继续补采（2026-11-17）

- rosbag 正常关闭后，独立检查进程明确报告的数据质量问题（序号缺口、缺话题、
  字段/时间戳或图像/TF 不符合要求等）按失败尝试继续；所有原检查标准保留。
- 拒收包及临时文件删除，不占 task1_XXX 成功编号，不写入 bag_seeds.json。
  --collect N 计一次尝试；--collect N --real 不计成功，按种子序列继续下一次。
- 任务得分与成功 BAG 数分别统计：任务已经得到100分，但录包检查失败时，
  任务成绩仍保留，采集成功数不增加。
- 拒收诊断保存在对应 `.competition/runs/<run>/competition_recorder_*-audit-rejected.json`。
  记录seed、拒收原因、任务起止时间、临时包大小、任务成绩和控制耗时指标。
  序号缺口额外记录各话题统计与前20处缺口的前后序号/采样时间/录入时间/阶段；
  缺失总数不截断。失败 BAG 本身不保留，不伪造或补写消息。
- 录包进程异常退出、收尾超时或关闭后文件缺失的补采规则见下面的收尾修复说明。
  检查进程崩溃/未知错误、读写磁盘异常、诊断落盘失败及用户中断仍停止。保留现有控制异常保护。
- sensors_data_raw 发布队列从10条调整为100条，与 joint_states 一致，以容纳短时积压。
  不改变话题、频率、字段、采样时间戳、最终力矩或0.1秒指令新鲜度保护。
  有限队列不能保证持续过载下不丢消息，最终仍由关闭后的完整性检查决定是否交付。

验证：46项测试通过，包括实际BAG缺两条消息的拒收/诊断/补采测试和rospy有限队列阻塞测试。
seed218独立真实collect重测为100分、38.87秒；14话题完整性检查通过，
sensors_data_raw共40,845条无序号缺口，7,002次TF查询和38,813条执行力矩关联通过。
这是一次重测结果，不证明原丢消息的具体位置，也不保证任意负载下不再丢消息。

## 任务 2：食品盒收纳

使用 4pro `biped_s200049` 夹爪机器人，绿色桌面高 0.78 m。
三个相同的矮款爆米花桶外黄内白，上宽下窄、内部中空。桶身高 100 mm，
口部外径 120 mm、底径 80 mm，白色卷边向外伸出 8 mm，单桶质量 30 g。
碰撞使用分段空心壁、实体卷边和完整圆形底面；底面内的平面支撑提供稳定接触，
没有锁定桶的位置或姿态，也没有开启影响整机接触计算的多点碰撞全局选项。

```bash
./run_sim_competition.sh task 2 --action --seed 47
./run_sim_competition.sh task 2 --action 2 --seed 47 48
./run_sim_competition.sh task 2 --collect 2 --real --seed 47
./run_sim_competition.sh task 2 --eval
```

- 初始化头部实际下俯 25°；Task2 左手目标为 (0.38, 0.24, 0.96) m，右手为 (0.32, -0.30, 1.03) m。
  左手腕向食品盒方向转 25°，通过自然关节参考选择肘部收拢的 IK 解，再按实际机身姿态求解。
  相机安装外参、内参和图像分辨率不变；先抬手避开桌沿，再前移和转腕；初始化稳定后才开始计时。
- 背景为静态商超：两组贴图货架、食品区标牌和简单收银台，装饰不参与碰撞。
  沿用独立随机工作区灯光，没有增加动态灯光或反射效果。
- 标准动作只控制右手，读取仿真物体位姿规划抓取、搬运、松爪；没有给物体加焊接、吸附或位置写入。
  夹爪在桶外侧下降到桶沿高度，再水平靠近，单桶闭合至 100%、双桶闭合至 92% 指令，上下夹住外伸桶沿；下夹指托住外桶，再抬高、搬运并对准、下降套入。eval 继续使用公共 start/reset 协议和外部模型指令。
- seed 决定三个右手可达区域内的二维位置和标准动作顺序。
  三个区域中心依次为 (x,y)=(0.42,-0.10)、(0.56,-0.22)、(0.42,-0.40) m，
  x 为机器人前方、y 为左方，各自 x/y 均在中心 ±1.5 cm 随机。灯光沿用独立随机源，其他场景位置固定。
- 标准动作逐盒套入：先把 A 放入 B，再把剩余 C 放入 A。避免单侧夹沿搬运未刚性固定的双桶；评分仍支持双桶整体搬运收纳。
- 评分上限：抓起 10×2、到达另一盒上方 15×2、实际收纳 20×2、三盒套在一起奖励 10。
  同一过程不会重复加分。盒子底部离桌超过 3 mm 才计抓起，携带的内层盒不重复计抓起。
- 完成只看三个盒子是否实际形成一个嵌套组，不要求松爪、落桌、等待稳定或先取得 90 分。
  因此完成状态与是否获得 100 分是两个概念。
  action/collect 在得到完成奖励后仍执行松爪、向上退手和短暂收尾，BAG 覆盖这段真实动作；
  收尾仍包含在 35 秒上限内。eval 保持原来的完成/start/reset 语义，不等待标准动作收尾。
- 标准动作采用按距离计算时长的五次平滑插值，接近和插入时减速。
  单桶和双桶都从外侧上下夹住外桶沿，不再将夹指伸入两层桶壁之间；先小幅松夹，向后上方退出桶沿，再完全张开；避免下夹指展开时碰到外层桶。
  接近方向按躯干、邻桶和夹爪各部件的空间间隙选择；随机顺序作为优先级，受阻时先取可达邻桶。
  两侧夹指实际接触后才抬升，实际桶底高于其他物体再横移；仍夹稳但高度不足时继续抬升，不误松爪。
  搬运与对准使用观测到的夹持偏移规划平滑轨迹，改变朝向时绕桶中心旋转，不叠加连续位置积分修正。
  小幅松夹和完全张开都等待真实开度反馈；最终稳定后才结束标准动作。
  如果物理接触已提前完成稳定套合，直接松爪收尾，不再等待原定对准目标或继续下压。
  松爪前检查桶之间的实际嵌套、桌面/桶接触支撑、相对倾斜和运动速度；这些只影响动作执行，不增加评分条件。
- BAG、seed 清单和评分使用现有框架，分别归到 task2；三路 JPEG 仍为 640×480、目标 30 FPS，
  录制白名单仍为 14 个话题。不会混入 task1 数据。

任务 2 的接触与夹爪参数单独设置：食品桶滑动摩擦系数 0.25，桌面 0.65，指垫 0.8；
指垫启用滚动摩擦和六维接触，薄壁接触时间常数 6 ms；使用原生接触求解，不额外执行高开销的防滑补算。
夹爪保留闭环连杆约束，去除与闭环重复的 bar3 mimic，允许 bar4 完成开合所需行程，
被动连杆不使用原通用模板的干摩擦。夹爪位置增益为 80 Nm/rad，最终力矩仍由控制器统一补偿、限幅后发布到 `/joint_cmd`。
Task2 外露夹爪连杆参与物体碰撞，碰撞掩码排除机构内部自碰撞，避免锁住闭环。
任务 1 的夹爪模型、接触参数和默认增益 10 Nm/rad 保持不变。这些为仿真设计参数，不代表实机材料标定值。

本次新增控制器参数后需要执行一次 `./run_sim_competition.sh build`，无需更换 Docker 镜像。

验证入口：

```bash
# 在比赛容器中、source ROS 和 .competition/devel/setup.bash 后执行
python3 src/robot_competition/tests/test_food_boxes.py
python3 src/robot_competition/tests/select_food_scene_seeds.py
```

后者将 seed 47～166 的 120 个场景按首次抓取的源/目标位置分为 6 类，
每类按抓取距离选近端、远端两个场景，共 12 个实跑样本；边界几何审计另外覆盖相邻桶和已经套好的桶堆。

上一阶段验证记录（2026-11-17，商超/动作优化前，100 mm 桶、夹爪增益 40）：
12 个分类样本全部 100 分，耗时 36.54～37.98 秒；共 123 项回归检查通过。
eval 的 seed 47/48 均为 100 分，重复 start 和跨轮 reset 检查通过。
独立 collect 两包的得分为 100/85，均实际完成三桶套入并通过 BAG 完整性检查。
LeTools 按当前配置转换出 2 个 episode、777 帧、10 Hz 数据；三路图像和 16 维状态/动作抽样读取通过。
Task1 seed=47 回归为 100 分、38.81 秒。
详细记录、新 BAG、转换数据及截图在
`src/robot_competition/outputs/validation/task2-popcorn-20261117/`，未混入 Task1 的采集目录。


商超与动作优化验证（2026-11-17，左臂/碰撞修复前）：
- 126 项自动检查通过。seed 47～166 分为 6 类、每类 2 个样本，共 12 次实跑全部 100 分；
  包含松爪、退手的完整动作耗时 26.35～28.23 秒。逐轮检查末尾仍为三桶套合、有桌面支撑、夹爪张开。
- Task1 seed 47 回归为 100 分、38.92 秒。Task2 eval 外部标准动作测试客户端连续两轮均 100 分，
  重复 start 幂等和跨轮 reset 通过；这不是 Task2 训练模型的效果验证。
- 独立 collect seed 47/48 均 100 分，BAG 约 276.75/297.10 MiB；14 个话题，
  三路 JPEG 均 640×480、实测约 30 FPS。现有完整性检查通过，末尾含真实松爪状态。
- 未修改 LeTools 代码或配置，通过命令参数指定独立输出目录，转换得到 2 个 episode、580 帧、10 Hz；
  三路图像和 16 维状态/动作抽样读取通过。
- 相同机器人状态、灯光、相机和观察窗口参数的渲染对比：场景 geom 从 538 降至 399；
  三路相机总渲染中位耗时 3.59→2.85 ms，1280×960 观察视图 1.85→1.51 ms。
  这是固定状态渲染耗时，不等同于整机 GPU 占用百分比。
本轮数据、实拍图片和分类结果在
`src/robot_competition/outputs/validation/task2-retail-20261117/`，未混入 Task1 原有数据。

左臂、碰撞与通用轨迹修复验证（2026-11-18）：
- 动作轨迹不按 seed 数字分支。seed 提供场景与抓取优先顺序，接近方向按真实几何间隙选择；
  夹稳、抬升净空、松夹和退出均检查实际状态。标准动作逐盒套入，评分仍支持整组搬运。
- 133 项自动检查通过。初次运行遗漏 EGL 环境变量造成相机测试失败，设置 MUJOCO_GL=egl 后该项通过。
- 275 种边界/桶堆布局的 53,856 个接近姿态采样无违规；3 条受阻候选被拒绝，所有受检布局均有可执行接近。
  另检查 2,320 组搬运组合、22,310 个姿态采样，最大 IK 位置误差约 0.492 mm，躯干/桌面间隙检查通过。
  这些是离散采样与真实接触验证，不是连续空间动力学的形式证明。
- seed 47～166 按 6 类首次搬运方向分类，每类选择近/远两例：
  159、75、140、61、147、90、141、116、63、87、101、165。
  12 次均 100 分，完整标准动作约 30.2～31.7 秒；逐轮确认松爪、退手、三桶套合及支撑稳定，最终最大倾斜约 4.4°。
- seed 75 实跑的 925 个记录帧经原生接触检查，最大接触压入约 0.188 mm，小于 1.5 mm 桶壁厚度。
- Task1 seed 47 回归为 100 分、38.88 秒，本轮未修改 Task1 的模型或控制参数。
- Task2 eval 外部标准动作测试客户端连续两轮（47/48）均 100 分，重复 start 幂等与跨轮 reset 通过；未使用 Task1 模型权重。
- 独立 collect 两次尝试均成功（47/48），两包均 100 分，约 302.2/316.3 MiB。
  14 个话题齐全，三路 JPEG 逐帧解码为 640×480、平均约 30 FPS；录包完整性检查通过，末尾含真实张开状态。
验证数据与图片在 `src/robot_competition/outputs/validation/task2-pose-contact-20261117/`，
BAG 在其 `bags/task2/` 下。第三方全景和抓取近景视频由实际记录的物理状态回放渲染，不是重新运行的动画轨迹。

Task2 商超配色与抬升衔接调整（2026-11-18）：
- 保留绿色任务桌；背景改为暖白墙、灰色货架/收银台、橙色分类牌和商品价签。
  沿用原有场景几何、灯光和三张贴图（512×512、512×128、512×128），不增加商品实体。
  贴图生成脚本为 scripts/build_retail_textures.py；PNG 已随代码提供，运行仿真不需要生成脚本或字体。
- 右手初始化完成时即为抓桶姿态：手指向前、夹指上下开合；保留安全抬手初始化路径。
  标准动作移除单独原地翻腕阶段，按障碍选择的水平方向转动与接近动作同时平滑完成。
- 抬升/横移/对齐沿用上一段命令端点，不以有跟踪误差的实测手位替换命令端点。
  首次抬升预留 20 mm（到位容差 12 mm + 夹持顺应余量 8 mm）；仍必须检查真实桶底净空和双指接触。
  必要补抬也从上一命令继续，未增加刚性连接、物块瞬移或额外抓取力。
- 本轮只改变 Task2 外观、初始右腕和标准轨迹；评分、相机标定、分辨率、帧率及录包话题未改动。

本轮验证：
- 135 项自动检查通过，包括有 10 mm 实际跟踪误差时的 lift→transfer 目标连续性和必要补抬连续性。
- 120 个种子按原有 6 类、每类 2 例实跑，12 轮全部 100 分；完整动作 28.509～29.860 秒。
  24 次抬升均在 1.55 秒内完成，无二次补抬；横移命令高度变化为 0。
  每次横移开始前 0.2 秒至后 0.6 秒的实测手位最大向下波动约 0.35 mm。
  这不是零跟踪误差承诺，也不是任意连续场景的成功证明。
- 53,856 个接近姿态采样和新增高度范围的 22,310 个工作空间姿态采样通过；
  3 条受阻接近候选被拒绝，所有受检布局均有可用路径。2,320 组搬运组合无违规，最大 IK 误差约 0.486 mm。
- seed75 的 880 帧物理状态接触检查，最大接触压入约 0.119 mm，小于桶壁 1.5 mm。
- 同机器人状态、同灯光和视角对比：399 个 geom、3 盏灯、4 张总纹理、1,966,080 总纹理像素均不变。
  三路相机合计渲染中位耗时 2.861→2.881 ms，1280×720 观察视图 1.438→1.424 ms。
  该结果是固定状态渲染耗时，不能换算成整机 GPU 占用百分比。
- eval 外部标准动作客户端连续两轮（47/48）均 100 分，重复 start 幂等及跨轮 reset 通过。
本轮证据和实际状态回放视频在
src/robot_competition/outputs/validation/task2-smooth-retail-20261118/。
- 独立 collect 两包（47/48）均 100 分；约 283.09/297.53 MiB，14 个话题齐全，
  三路 JPEG 全部解码为 640×480、实测约 30 FPS，通过录包完整性检查。
  数据仅保存到本轮验证目录的 bags/task2/，未混入正式采集目录。
- Task1 seed47 回归 100 分、38.84 秒。无需重建 Docker 镜像或 C++ 控制器，重新启动任务即可生效。

Task2 双爪张开与右手自然准备姿态（2026-11-18）：
- 左手 HOME=[0.38,0.24,0.96] 和朝向保持不变，仅将夹爪准备状态改为张开。
  右手 HOME 从 [0.32,-0.30,1.03] 调整为 [0.37,-0.32,0.98] 米：
  向前 5 cm、向外 2 cm、下降 5 cm；保持夹指上下开合的朝向。
- Task2 控制器启动时双夹爪目标均为 -0.4 rad（张开），实际驱动仍经过最终 /joint_cmd 力矩；
  就绪检查验证真实关节角与张开目标的误差，控制元数据同步标注 open。
  Task1 默认仍为 0 rad（闭合），每次启动显式设置参数，避免跨任务残留。
- 标准动作的左爪保持张开。eval 完成交接后仍允许外部模型控制双爪。
- 张开的夹指需要更大的初始化桌沿间隙：先在桌沿后方抬起双手，再移动到最终准备位置。
  该中间避障姿态不改变左手最终位置或朝向。
- 本次涉及 CompetitionTorque.h，其他部署环境更新代码后需要执行一次
  ./run_sim_competition.sh build；无需更换 Docker 镜像。本服务器已完成构建。

本轮验证结果：
- 官方 build 的 62 个包全部成功；136 项自动检查通过。
- 120 个种子按原有 6 类、每类 2 例验证，12 轮均 100 分，完整动作 28.435～29.877 秒。
  共 21,983 次初始化接触采样未发现手部与桌面接触；该检查是离散采样，不是连续空间证明。
- seed75 准备状态双夹爪实测均约 -0.39999 rad；
  右手相对上一版本实测前移约 5.07 cm、外移 2.04 cm、降低 4.87 cm。
  左手目标未变，实测位置与上一轮记录相差约 1.4 mm，属于控制跟踪与浮动基座变化。
- eval 两轮（47/48）均 100 分，重复 start 和跨轮 reset 通过。
- collect 两次尝试均成功、均 100 分。两包任务开始前 /joint_cmd 双爪目标为 [-0.4,-0.4]，
  /gripper/command 为 [0,0]，实际 /gripper/state 接近 [0,0]，均对应张开。
  14 个话题齐全，三路 JPEG 全解码为 640×480、约 30 FPS。
- Task1 seed47 回归 100 分、38.81 秒。
验证证据与独立 BAG 位于 src/robot_competition/outputs/validation/task2-ready-open-20261118/，
未混入正式采集目录。ready-close.jpg 是实际记录状态的 MuJoCo 渲染画面。

Task2 35 秒时限与 eval 罚时（2026-11-18 历史记录；eval 起点现已调整为 45 秒，以文首现行规则为准）：
- action、collect 的任务时限为 35 秒，未完成收纳则失败；失败 BAG 不保留。
  三桶实际套合的完成判定不变，不把松爪/退手额外作为收纳成功条件。
- eval 不设置强制结束时限；罚时分为 min(20, floor(max(0, 用时-35)))。
  35.8 秒扣 0 分，36 秒扣 1 分，55 秒及以后最多扣 20 分。
  最终分=max(0,过程得分和完成奖励之和-罚时分)，扣分后的完成仍可返回 success=true。
- 罚时使用有效 start 以来的实际单调时钟时间，不包含初始化和录包等待，
  不由模型话题时间戳或物理步进速度决定。物理 elapsed 仍用于动作轨迹；
  结果里的 scoring_elapsed 单独记录评分计时，结束后冻结，等待 reset/清理不继续扣分。
- score.json 的 components.time_penalty 是负数；score.txt、average.json、average.txt 使用扣分后的总分。
  总分最低为 0，因此低分场景下 total 可能大于 components 的代数和。
  终端会输出“超时扣分 -1”等过程变化，即使总分已经为 0。
- Task1 保持原有 45 秒规则，不增加 eval 罚时。此次为 Python 修改，无需重建镜像或 C++ 控制器。

本轮验证：143 项自动检查通过；实际无动作 action/collect 均在约 35.000 秒失败，
失败 collect 未保留 BAG。延迟 eval 两轮分别为 98 分（扣 2 分）、80 分（扣 20 分），
重复 start 和跨轮 reset 通过，扣满后仍可正常完成。正常 collect seed47/48 均 100 分，
任务约 30.06/30.00 秒，两个 BAG 的 14 个话题齐全，三路 JPEG 为 640×480、约 30 FPS。
证据及独立验证 BAG：src/robot_competition/outputs/validation/task2-time-limit-20261118/。


### Task3 抓取与时限余量修复验证（2026-11-20）
- 右手抓取深入袋身5mm，接近高度提高至40mm；统一下降到位容差，缩短空手接近和回位指令，载物速度与原有限幅不变。
- 重试预算改用实际计时时间；没有修改质量、摩擦、评分或任务时限。
- 120个seed分四类，每类两例，共8/8成功，含最终回位平均57.72秒，范围56.55～58.70秒；原失败seed129在最终动作下四次独立运行均通过。
- 两包collect均100分，终端用时59.40/57.92秒；15话题、图像、TF、执行tau关联及LeRobot数转检查通过。
- 三任务脚本eval与Task1/2基础action回归通过；191项单元测试通过。
- 最慢collect仅剩约0.60秒余量；未证明任意负载下都不超时。轨迹审计基于状态采样，不是逐物理子步证明。
- 没有Task3模型，未验证真实模型成功率；未验收全新服务器或独立install目录部署。
证据：.competition/task3-reliability-20261120/；详细结果见其中的修复验收报告.txt。

### 录包收尾与异常补采（2026-11-24）

- collect 直接启动 ROS 的 `rosbag/record` 写入程序，等待其真实退出码；
  不再把外层 `rosbag record` Python 启动程序退出当作文件收尾完成。
- 收尾最多等待 30 秒；成功退出且 BAG 存在、非空、没有残留 `.active` 后，
  才执行原有完整性检查和成功编号发布。不改话题、消息、任务动作和评分。
- 录包提前退出、退出码异常、收尾超时或文件未完成，均不计成功、不占成功编号。
  停止并回收写入程序后，检查原采集目录至少有 1 GiB 可用空间，并实际写入、
  fsync、改名和读回一个小文件。检查通过才按种子序列补采；连续 3 次录包异常停止。
  普通任务失败和已识别的数据质量拒收仍沿用原规则。
- 收尾异常及其他录包上下文异常的诊断保存在
  `.competition/recording-failures/taskN/<时间戳>.json`，包含 seed、进程 PID、
  退出码、任务起止时间、临时文件状态及该轮日志末尾（最多 64 KiB）。
  异常临时 BAG/`.active` 保留原位置用于排查，不加入 `bag_seeds.json`。
  正常任务失败、质量拒收和用户中断的临时文件仍按原规则清理。
- 无法回收写入进程、存储检查失败、诊断保存失败或检查程序未知异常时停止，
  不在不安全的状态下补采。此修复无需重新编译 C++ 或重建镜像。

本轮验证：218 项自动测试通过（含 11 项收尾/重试回归）；在独立 ROS master 上
强制终止第一次录包进程，实际确认保留异常文件后补录两包，成功编号 001/002、
seed 48/49 均正确，BAG 可读取。原中断 seed=235 的 Task2 独立 collect
得到 100 分、29.83 秒，14 个话题齐全，完整性检查通过，5,376 次 TF 查询通过。
测试数据位于采集挂载根目录下的 `.recording-shutdown-validation/`，未混入正式任务目录。
这验证了修复后的收尾链路，不代表已完成新的 200 包长时间采集验证。
