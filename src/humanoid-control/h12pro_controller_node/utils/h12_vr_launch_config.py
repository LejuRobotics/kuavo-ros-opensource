"""H12/G12 启动 VR 遥操的 yaml 配置加载、校验与 launch 参数拼装。

加载顺序：包内 config/h12_vr_launch.yaml 为默认基底，用户目录
~/.config/lejuconfig/h12_vr_launch.yaml 覆盖同名字段。校验失败直接抛
H12VrLaunchConfigError，不做回退，由调用方输出异常日志。
"""

import os

import yaml

# 包内默认配置：<pkg>/config/h12_vr_launch.yaml（本文件在 <pkg>/utils/ 下）
_PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_CONFIG_PATH = os.path.join(_PKG_DIR, "config", "h12_vr_launch.yaml")
USER_CONFIG_PATH = os.path.expanduser("~/.config/lejuconfig/h12_vr_launch.yaml")

# 注入到 launch 的布尔字段，顺序即拼装顺序。
# use_cpp_incremental_ik / use_incremental_hand_orientation 只拼进 Drake IK。
# 全身速度 IK 在 use_cpp_incremental_ik=true 时不会启动 pinocchio 速度节点。
BOOL_FIELDS = (
    "use_cpp_incremental_ik",
    "use_incremental_hand_orientation",
    "control_torso",
    "enable_vr_stop_robot",
)

IK_BACKEND_DRAKE = "drake"
IK_BACKEND_VELOCITY = "velocity"
IK_BACKENDS = (IK_BACKEND_DRAKE, IK_BACKEND_VELOCITY)

TELEOP_MODE_ABSOLUTE = "absolute"
TELEOP_MODE_INCREMENTAL = "incremental"
TELEOP_MODES = (TELEOP_MODE_ABSOLUTE, TELEOP_MODE_INCREMENTAL)

DRAKE_VR_LAUNCH = "roslaunch noitom_hi5_hand_udp_python launch_quest3_ik.launch"
DRAKE_VR_VIDEO_LAUNCH = (
    "roslaunch noitom_hi5_hand_udp_python launch_quest3_ik_videostream_orbbec.launch"
)
VELOCITY_VR_LAUNCH_FILE = "quest_velocity_ik.launch"
VELOCITY_CONTROLLER_LAUNCH_FILE = "load_kuavo_real_velocity_ik.launch"
# 速度 IK 控制器默认 use_joystick=false。G12 自启动要沿用轮臂 H12 的
# start_way=auto，否则遥控器状态机和控制器摇杆通道对不上。
VELOCITY_CONTROLLER_ARGS = "use_joystick:=true joystick_type:=h12 start_way:=auto"
WHEEL_CONTROLLER_LAUNCH = "load_kuavo_real_wheel.launch"


class H12VrLaunchConfigError(Exception):
    """yaml 字段缺失、类型错误或组合非法时抛出。"""


def _load_yaml(path):
    with open(path, "r") as f:
        return yaml.safe_load(f) or {}


def load_config(user_path=USER_CONFIG_PATH, default_path=DEFAULT_CONFIG_PATH):
    """以包内默认为基底，用户目录配置覆盖，返回校验通过的配置 dict。"""
    config = _load_yaml(default_path)
    if os.path.exists(user_path):
        user_config = _load_yaml(user_path)
        if user_config:
            config.update(user_config)
    validate_config(config)
    return config


def validate_config(config):
    """校验字段类型与组合，非法直接抛 H12VrLaunchConfigError。"""
    backend = config.get("ik_backend", IK_BACKEND_DRAKE)
    if backend not in IK_BACKENDS:
        raise H12VrLaunchConfigError(
            f"ik_backend 必须为 {' 或 '.join(IK_BACKENDS)}，当前为 {backend!r}"
        )
    config["ik_backend"] = backend
    teleop_mode = config.get("teleop_mode", TELEOP_MODE_ABSOLUTE)
    if teleop_mode not in TELEOP_MODES:
        raise H12VrLaunchConfigError(
            f"teleop_mode 必须为 {' 或 '.join(TELEOP_MODES)}，当前为 {teleop_mode!r}"
        )
    config["teleop_mode"] = teleop_mode
    if not isinstance(config.get("ip_address", ""), str):
        raise H12VrLaunchConfigError("ip_address 必须为字符串")
    for field in BOOL_FIELDS:
        if not isinstance(config.get(field), bool):
            raise H12VrLaunchConfigError(f"{field} 必须为布尔值 (true/false)")
    # 位置非增量 + 姿态增量 为无效组合（仅 Drake 会用到这组开关）
    if not config["use_cpp_incremental_ik"] and config["use_incremental_hand_orientation"]:
        raise H12VrLaunchConfigError(
            "无效组合: use_cpp_incremental_ik=false 时 "
            "use_incremental_hand_orientation 不能为 true"
        )


def build_launch_args(config, fields=None):
    """把配置拼成 roslaunch 的 key:=value 串；ip_address 为空则不注入。

    fields 限定时只拼装指定的字段名（例如 videostream 变体只接受 ip_address，
    传入 fields=("ip_address",) 以避免 roslaunch unused args 报错）。
    """
    args = []
    if fields is None or "ip_address" in fields:
        ip_address = config.get("ip_address", "")
        if ip_address:
            args.append(f"ip_address:={ip_address}")
    for field in BOOL_FIELDS:
        if fields is None or field in fields:
            args.append(f"{field}:={'true' if config[field] else 'false'}")
    return " ".join(args)

def build_vr_launch_args(fields=None):
    """加载并校验配置后返回 launch 参数串，供 VR 启动回调直接拼接。"""
    return build_launch_args(load_config(), fields=fields)


def _drake_launch_args(launch_cmd, config):
    """Drake 命令注入哪些字段。非 quest3_ik 命令返回空串。"""
    if not launch_cmd or "launch_quest3_ik" not in launch_cmd:
        return ""
    if "launch_quest3_ik.launch" in launch_cmd or "videostream_orbbec" in launch_cmd:
        return build_launch_args(config)
    return build_launch_args(config, fields=("ip_address", "control_torso", "enable_vr_stop_robot"))


def build_vr_launch_args_for_command(launch_cmd):
    """按拉起命令决定注入哪些字段并返回参数串。

    标准 launch_quest3_ik.launch 与 videostream_orbbec 变体（deploy 视频回传
    实际使用的 variant）注入全部参数，使双足/轮臂平台都能按配置启用增量 IK；
    其余 videostream 变体（手动拉起）只注入其已声明字段，避免 roslaunch
    unused args 报错。非 quest3_ik 命令返回空串。
    """
    return _drake_launch_args(launch_cmd, load_config())


def _wants_videostream(launch_cmd):
    if not launch_cmd:
        return False
    return "videostream" in launch_cmd or "enable_videostream:=true" in launch_cmd


def _drake_base_command(launch_cmd):
    """yaml 选了 drake 时，环境变量里的速度 IK 命令不能继续拿来启动。"""
    if launch_cmd and "launch_quest3_ik" in launch_cmd:
        return launch_cmd.strip()
    if _wants_videostream(launch_cmd):
        return DRAKE_VR_VIDEO_LAUNCH
    return DRAKE_VR_LAUNCH


def velocity_platform_launch(ws_path, launch_file, args=""):
    """优先走 platform_roslaunch.sh，它会补 Drake 库路径和 CPU 分区后再 exec roslaunch。

    脚本不在源码树里时退回 roslaunch，方便单测和不完整工作区。
    """
    script = ""
    if ws_path:
        candidate = os.path.join(
            ws_path, "src", "wheel_arm_abs_vel", "scripts", "platform_roslaunch.sh"
        )
        if os.path.isfile(candidate):
            script = candidate
    if script:
        cmd = f"bash {script} wheel_arm_abs_vel {launch_file}"
    else:
        cmd = f"roslaunch wheel_arm_abs_vel {launch_file}"
    if args:
        cmd = f"{cmd} {args}"
    return cmd


def resolve_vr_remote_launch_command(base_cmd, ws_path, config=None):
    """按 ik_backend 得到进入 VR 时真正执行的命令。

    drake 沿用部署写进环境变量的 quest3 launch，并附上 yaml 里的增量/控腰参数。
    velocity 改为 quest_velocity_ik.launch，并传入 teleop_mode。
    不传入 use_cpp_incremental_ik，该开关会关掉速度 IK 节点。
    """
    if config is None:
        config = load_config()
    else:
        validate_config(config)
    if config["ik_backend"] == IK_BACKEND_VELOCITY:
        extra = [f"teleop_mode:={config['teleop_mode']}"]
        if _wants_videostream(base_cmd):
            extra.append("enable_videostream:=true")
        ip_address = config.get("ip_address", "")
        if ip_address:
            extra.append(f"ip_address:={ip_address}")
        for field in ("control_torso", "enable_vr_stop_robot"):
            extra.append(f"{field}:={'true' if config[field] else 'false'}")
        return velocity_platform_launch(ws_path, VELOCITY_VR_LAUNCH_FILE, " ".join(extra))
    drake_cmd = _drake_base_command(base_cmd)
    drake_args = _drake_launch_args(drake_cmd, config)
    if drake_args:
        return f"{drake_cmd} {drake_args}"
    return drake_cmd


def apply_ik_backend_controller_launch(launch_cmd, real_robot, ws_path, config=None):
    """轮臂实机且 ik_backend=velocity 时，把控制器换成全身速度 IK。

    人型控制器和仿真不切换。选了 velocity 却不是轮臂实机，直接失败，
    避免 VR 侧已是速度 IK、控制器仍是另一套。
    """
    if config is None:
        config = load_config()
    else:
        validate_config(config)
    if config["ik_backend"] != IK_BACKEND_VELOCITY:
        return launch_cmd
    if not real_robot or WHEEL_CONTROLLER_LAUNCH not in (launch_cmd or ""):
        raise H12VrLaunchConfigError(
            "ik_backend=velocity 只适用于轮臂实机。"
            "当前控制器不是 load_kuavo_real_wheel.launch，已拒绝启动。"
            "请把 ik_backend 改回 drake，或确认机器人是轮臂实机。"
        )
    return velocity_platform_launch(
        ws_path, VELOCITY_CONTROLLER_LAUNCH_FILE, VELOCITY_CONTROLLER_ARGS
    )


def ensure_scheme_supports_ik_backend(scheme, config=None):
    """rl 方案没有全身速度 IK 控制器，选了 velocity 就拒绝启动。"""
    if config is None:
        config = load_config()
    else:
        validate_config(config)
    if config["ik_backend"] == IK_BACKEND_VELOCITY and scheme == "rl":
        raise H12VrLaunchConfigError(
            "ik_backend=velocity 不能用于 rl 控制方案。"
            "请改回 drake，或重新部署并选择 ocs2/multi。"
        )
