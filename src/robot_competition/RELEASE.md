# OpenLET 5W / 4Pro 发版与使用

本页针对 x86_64 Linux、ROS Noetic 和 `kuavo_opensource_mpc_wbc_img:0.6.1-gpu`。
两套环境可以同时安装，运行时仍按原入口互斥，不同时运行。
5W 的无窗口模式仍使用 X/GLX 相机渲染，容器应保留 setup 配置的 X11 映射；
不能仅靠设置 `MUJOCO_GL=egl` 代替。4Pro 使用其现有 EGL 渲染路径。

## 安装目录

- `installed/`：唯一的顶层发版产物目录，根层原有依赖继续供 5W 使用。
- `installed/4pro/`：4Pro 对应版本的闭源依赖；独立 underlay，避免覆盖 5W 的同名库。
- `.competition/devel/`：使用者执行 4Pro build 后生成的公开包编译产物。
- `.competition/sdk/`：4Pro build 后的完整 SDK，包括生成的 ROS 消息。
- `installed/4pro/sdk/`：发版时预先准备的完整 SDK，可在目标 Python 环境执行
  `KUAVO_HUMANOID_SDK_VERSION=1.3.3 python -m pip install ./installed/4pro/sdk`。ROS Python 运行依赖仍须按 SDK 要求安装。

完整 control 源码仍从源码编译，忽略预编译库作为 underlay。裁剪后的开源仓库自动使用
`installed/4pro/`，验证架构、文件完整性与可执行权限。缺包或损坏时停止并明确提示，
不会退回另一种机器人的库。首次使用仍需 build 公开包；后续 setup/build 保留原增量复用规则。
没有 Git 元数据的压缩包或 Debian 包，从发版记录读取诊断版本号，不因此中断初始化。

## 使用者操作

先加载规定镜像，进入下载的完整发布仓库。不要只复制 `src/`。

5W：按原手册执行 `./run-scene1.sh setup`、`./run-scene1.sh build`，
然后使用 `run-scene1.sh`、`run-scene2.sh`、`run-scene3.sh` 的 task/collect/model。

4Pro：执行 `./run_sim_competition.sh setup --mount-collect-path /你的采集目录`。
首次 setup 若提示未编译，再执行 `./run_sim_competition.sh build -j4`。
之后使用 `./run_sim_competition.sh task 1 --action --headless`，任务编号可换成 2、3，
采集使用 `--collect N --real`，外部模型评测使用 `--eval`。

镜像内 5W SDK 的 editable 安装路径为 `/root/kuavo_ws/src/kuavo_humanoid_sdk`；
原入口继续使用这一容器挂载位置。若自行改变容器内工作区路径，需要重新安装对应 SDK，
不能沿用镜像中指向旧路径的安装记录。此要求不影响宿主机仓库目录的移动。

## 发版维护者

只在 `openlet_embodied_ai_challenge_2026` 开发，提交后合入
`opensource/openlet_embodied_ai_challenge_2026`；后者只合并、不直接开发。
推送发版分支后由原 CI 执行发布，本文的本地验证脚本不执行推送。

本分支从 5W 基线 `9356d5fa99` 整理为一笔适配提交。`.gitlab-ci.yml`、所有
`.gitignore` 和整个 `ci_scripts/` 均保持基线内容，不携带修改这些文件的历史提交。

原 `ci_scripts/build.sh` 安装 `kuavo_common` 时，由该包的标准 CMake 安装规则自动
导出 4Pro 依赖。仅在 x86_64、完整 control 源码、安装前缀为仓库根 `installed` 时触发；
日常不安装的 build 不触发。子构建位于父构建目录内，配置和源码副本独立，显式关闭
再次导出，完成或失败后清理，不改写用户的 competition/default 配置。
不支持对这个完整源码生产安装直接设置 DESTDIR；需要打包时先生成 installed，
再按原流水线复制整个安装目录。ARM 继续原流程，不生成 x86_64 的 4Pro 包。

导出先构建依赖，再在临时目录安装必要的库、头文件、配置和 SDK 消息。
校验完成后替换 `installed/4pro`，替换失败则恢复旧包；不会覆盖 5W 根层依赖。
现有产物完整且源码、安装资源、编译参数及环境未变时直接复用，并刷新源提交记录。
失败时保留上一份产物，但本次安装命令明确失败，不把旧包当成本次成功结果。

覆盖源位于 `src/openlet_4pro_overlay`，通过 CATKIN_IGNORE 避免默认 Catkin 扫描。
4Pro 源码组合器排除该容器目录，再应用其中的覆盖文件。
原 `del_close_source_packs.sh` 递归扫描 src 时会同时删除基础源和覆盖源里的私有包，
无需修改删除脚本。临时构建源码位于 build 下，随原流程清理。

原缓存仍复制整个 installed，因而同时带走 `installed/4pro`。
公开的 5W 包在 CMake 配置时补充根 installed 的依赖查找路径，兼容 Catkin 配置
固定 extend 到 ROS 的原发版流程；只在私有源码已删除时生效，不改用户配置。
裁剪源码后，原流水线编译 humanoid_controllers 时会校验 4Pro 包的架构、文件内容、
权限和 CI 源提交。缺包、损坏或 CI 版本不匹配立即失败，不能继续发布。
旧流水线缓存若只有 5W，需要清除该流水线缓存并从完整源重建。
普通开源使用端不以其 Git HEAD 判断 control 源版本，也不会尝试重建已删除的私有库。

SDK 导出副本移除会屏蔽生成消息的 .gitignore，库剥离调试信息，生成 release.json。
超过默认发布 80 MiB 单文件限制会报错。原仓库忽略规则不变，普通 git add 即可纳入
完整产物；不依赖强制添加。`installed/4pro/CATKIN_IGNORE` 防止 5W 扫描到同名包，
4Pro 则显式加载这个 underlay。

开发者可把 `.competition/`、`reports/local/`、`src/robot_competition/outputs/` 加入本地
`.git/info/exclude`。本地真实构建、裁剪、公开端构建和运行验证在独立副本完成；
这些验证不等同于远端 GitLab Runner 验证，也不保证所有远端权限检查均通过。
不要合并曾修改受保护文件的旧历史。旧 installed_4pro 不能直接改名代替重建，
因为 CMake 导出可能包含旧前缀；本方案不自动删除日常工作区的旧目录或数据。
