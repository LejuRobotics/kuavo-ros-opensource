# control / OpenLET 的 5W 与 4Pro 使用说明

本适配基于 kuavo-ros-control 的 openlet_embodied_ai_challenge_2026 分支 9356d5fa990b270939186517176f9df1fa2622c0，4Pro 任务及专用控制逻辑来自 codex/4pro-simulation 的 0ef7b16f492618d0b9c3aef1e6520b1fe45660aa。

两套环境在同一个 control 仓库、同一个 openlet 分支中保留，交替运行。5W 默认源码和模型保留；4Pro 使用 src/openlet_4pro_overlay 中的必要差异，自动组合到 .competition/src。不要手动编辑这个生成目录里的链接文件。4Pro 修改写入对应覆盖源；共享修改需要分别回归两套环境。

## 正式目录与首次准备

```bash
cd /home/zhangyutao/kuavo-workspace/kuavo-ros-control
git branch --show-current
# 应为 openlet_embodied_ai_challenge_2026
export SCENE1_CONTAINER=control-openlet-5w
export COMPETITION_CONTAINER=control-openlet-4pro
```

镜像沿用 kuavo_opensource_mpc_wbc_img:0.6.1-gpu，需要 Docker、NVIDIA 容器支持和 ROS 相关的镜像内依赖。两套容器都挂载上述 control 目录到 /root/kuavo_ws；旧容器若挂载其他工作区，不可直接混用，入口会拒绝。

```bash
# 5W
./run-scene1.sh setup
./run-scene1.sh build -j6
# 4Pro：setup 不隐式编译；提示需要构建后执行 build
./run_sim_competition.sh setup
./run_sim_competition.sh build -j6
```

5W 使用 default 配置及 build/devel；4Pro 使用 competition 配置及 .competition/build、.competition/devel。完整 control 仓库从对应源码构建，ROS underlay 为 /opt/ros/noetic。裁剪闭源源码后的发布仓库统一携带 installed/：5W 沿用根目录依赖，4Pro 使用 installed/4pro/ 的对应依赖，互不混用。详见 src/robot_competition/RELEASE.md。

4Pro build 有可信成功记录且输入、环境和产物未变时直接复用；源码变化时增量构建，不删除 build/devel。没有可信记录的中断构建可能含有不匹配旧对象，会重新编译目标依赖。不能复制其他分支的 devel 后绕过检查。

## 启动和切换

每个新终端都先设置上述两个容器变量。以下为有桌面窗口的 5W 启动示例；DISPLAY / XAUTHORITY 使用所在机器的真实桌面会话值，39 本次为 :1 和 /run/user/1001/gdm/Xauthority。

```bash
export DISPLAY=:1
export XAUTHORITY=/run/user/1001/gdm/Xauthority
./run-scene1.sh task 1
# 任务 2、3 用 run-scene2.sh、run-scene3.sh
./run-scene1.sh collect 1
./run-scene1.sh model model-name
./run-scene1.sh stop
```

```bash
# 4Pro：--headless 关闭原生窗口，保留物理、相机及录包
./run_sim_competition.sh task 1 --action --seed 47 --headless
./run_sim_competition.sh task 2 --collect 1 --seed 47 --headless
./run_sim_competition.sh task 3 --eval --seed 47 --headless
./run_sim_competition.sh stop
```

先停止前一套仿真及其模型客户端，再启动另一套。入口共用宿主机互斥锁，发现已有仿真会拒绝启动，不会自动杀掉另一套。显式 stop 只用于选定容器。不要手动同时 source 两套 devel，也不要通过手工 roslaunch 绕过互斥。

## 数据和 SDK

5W 保留原 BAG、scores、model_scores 目录规则。4Pro 默认 BAG 在 src/robot_competition/outputs/bags/task1、task2、task3；可在 setup 时用 --mount-collect-path 指定独立采集根目录。评分和 seed 映射保持原任务规则。历史数据不迁移、不改写，不与验证数据混用。

4Pro build 会把 SDK 及生成消息准备到 .competition/sdk，不覆盖 5W 的 SDK 消息。进入对应模型 Python 环境安装：

```bash
KUAVO_HUMANOID_SDK_VERSION=0.0.0+4pro.0ef7b16f \
  python -m pip install /home/zhangyutao/kuavo-workspace/kuavo-ros-control/.competition/sdk
```

该环境仍需原有 ROS Python 依赖。5W 模型环境继续使用对应 SDK；不要在同一个 Python 环境里来回覆盖两套 SDK。

## 验收与回滚

以本次针对 control 目标分支重新生成的测试报告为准。旧 opensource 适配报告仅作对照；标准动作/ROS 客户端驱动 eval 不等于真实模型权重推理。

本次不改变既有轨迹、控制策略、评分及任务时限，不保证所有 seed 成功。原分支 codex/4pro-simulation 保留。回滚前先停止新环境，再切换到保留的原分支或基线提交；构建记录不匹配时按提示重新 build。不要删除历史 BAG、评分、缓存或原容器来回滚代码。
