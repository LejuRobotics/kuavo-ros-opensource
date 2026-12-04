#! /bin/bash
set -e

if systemctl is-active --quiet roban_joy_monitor.service; then
    echo "服务 roban_joy_monitor.service 已开启，正在停止..."
    sudo systemctl stop roban_joy_monitor.service
    sudo systemctl disable roban_joy_monitor.service
    echo "服务 roban_joy_monitor.service 已停止。"
else
    echo "服务 roban_joy_monitor.service 未开启。"
fi

if systemctl is-active --quiet h12pro_monitor.service; then
    echo "服务 h12pro_monitor.service 已开启，正在停止..."
    sudo systemctl stop h12pro_monitor.service
    sudo systemctl disable h12pro_monitor.service
    echo "服务 h12pro_monitor.service 已停止。"
else
    echo "服务 h12pro_monitor.service 未开启。"
fi

if systemctl is-active --quiet lejulab_joy_monitor.service; then
    echo "服务 lejulab_joy_monitor.service 已开启，正在停止..."
    sudo systemctl stop lejulab_joy_monitor.service
    sudo systemctl disable lejulab_joy_monitor.service
    echo "服务 lejulab_joy_monitor.service 已停止。"
else
    echo "服务 lejulab_joy_monitor.service 未开启。"
fi

if systemctl is-active --quiet ocs2_h12pro_monitor.service; then
    echo "服务 ocs2_h12pro_monitor.service 已开启，正在停止..."
    sudo systemctl stop ocs2_h12pro_monitor.service
    sudo systemctl disable ocs2_h12pro_monitor.service
    echo "服务 ocs2_h12pro_monitor.service 已停止。"
else
    echo "服务 ocs2_h12pro_monitor.service 未开启。"
fi

# 询问遥控器类型 (写入 REMOTE_CONTROLLER_TYPE, 供节点运行时区分 G11 / H12)
while true; do
    echo "请问遥控器类型："
    echo "1. G11"
    echo "2. H12/G12"
    echo -n "请选择 (默认为 H12/G12，直接回车选择默认): "
    read -r remote_type_input
    if [ -z "$remote_type_input" ] || [ "$remote_type_input" = "2" ]; then
        REMOTE_CONTROLLER_TYPE=h12
        echo "已选择: H12/G12 遥控器"
        break
    elif [ "$remote_type_input" = "1" ]; then
        REMOTE_CONTROLLER_TYPE=g11
        echo "已选择: G11 遥控器"
        break
    else
        echo "输入无效，请输入 1 (G11) 或 2 (H12/G12)，直接回车默认 H12/G12。"
    fi
done

while true; do
    echo "请选择控制方案 (1: ocs2, 2: rl, 3: multi)。若为 rl，请先修改 ROBOT_VERSION=46，并将正确的仓库路径修改在脚本中，再运行该脚本:"
    read -r user_input
    if [ "$user_input" = "1" ]; then
        KUAVO_CONTROL_SCHEME=ocs2
        echo "已选择: ocs2"
        break
    elif [ "$user_input" = "2" ]; then
        KUAVO_CONTROL_SCHEME=rl
        echo "已选择: rl"
        break
    elif [ "$user_input" = "3" ]; then
        KUAVO_CONTROL_SCHEME=multi
        echo "已选择: multi"
        break
    else
        echo "输入无效，请输入1、2或3。"
    fi
done

# G11 遥控器目前只提供了 g11_multi_* 映射表: ocs2/rl 方案下按键表(产生
# SW1_LEFT/H_PRESS/B1_PRESS)与状态转换表(只认 E_LEFT/F_RIGHT/C_PRESS)永不相交,
# 现场表现为"实体键全部没反应、屏幕能用", 易被误判成硬件故障。此处直接拦截。
if [ "$REMOTE_CONTROLLER_TYPE" = "g11" ] && [ "$KUAVO_CONTROL_SCHEME" != "multi" ]; then
    echo ""
    echo "[错误] G11 遥控器目前仅支持 multi 控制方案。"
    echo "       已选控制方案: $KUAVO_CONTROL_SCHEME —— 该方案下 G11 实体按键将全部失效。"
    echo "       请重新运行本脚本, 遥控器类型选 1 (G11), 控制方案选 3 (multi)。"
    exit 1
fi

KUAVO_RL_WS_PATH="/home/lab/kuavo-RL/kuavo-robot-deploy" # 在没合并到 kuavo-ros-control 的之前，先固定路径或手动修改
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"
H12PRO_CONTROLLER_NODE_DIR=$(dirname $SCRIPT_DIR)
SERVICE_DIR=$(dirname $SCRIPT_DIR)/services
OCS2_H12PRO_MONITOR_SERVICE=$SERVICE_DIR/ocs2_h12pro_monitor.service
START_OCS2_H12PRO_NODE=$SCRIPT_DIR/start_ocs2_h12pro_node.sh
MONITOR_OCS2_H12PRO=$SCRIPT_DIR/monitor_ocs2_h12pro.sh
KUAVO_ROS_CONTROL_WS_PATH=$(dirname $(dirname $(dirname $(dirname $SCRIPT_DIR))))
NOITOM_HI5_HAND_UDP_PYTHON=$KUAVO_ROS_CONTROL_WS_PATH/src/manipulation_nodes/noitom_hi5_hand_udp_python
KUAVO_REMOTE_PATH=$(dirname $SCRIPT_DIR)/lib/kuavo_remote
ROBOT_VERSION=$ROBOT_VERSION
INSTALLED_DIR=$KUAVO_ROS_CONTROL_WS_PATH/installed
RL_INSTALLED_DIR=$KUAVO_RL_WS_PATH/installed

# 系统版本：Ubuntu >= 24.04 使用 requirements.noble.txt + PEP 668 兼容安装
UBUNTU_VERSION_ID=""
if [ -r /etc/os-release ]; then
    # shellcheck disable=SC1091
    . /etc/os-release
    UBUNTU_VERSION_ID="${VERSION_ID:-}"
fi
IS_UBUNTU_24_04_OR_NEWER=0
if [ -n "$UBUNTU_VERSION_ID" ]; then
    if dpkg --compare-versions "$UBUNTU_VERSION_ID" ge "24.04"; then
        IS_UBUNTU_24_04_OR_NEWER=1
    fi
fi
echo "Current architecture: $ARCH"
echo "Ubuntu VERSION_ID: ${UBUNTU_VERSION_ID:-unknown} (IS_UBUNTU_24_04_OR_NEWER=$IS_UBUNTU_24_04_OR_NEWER)"

# 解析要安装的 requirements 文件：
# - Ubuntu 24.04+：优先同目录 requirements.noble.txt
# - 其他系统（含传统 x86/20.04）：使用传入的原 requirements.txt
resolve_requirements_file() {
    local req_file="$1"
    local req_dir
    local noble_file

    if [ "$IS_UBUNTU_24_04_OR_NEWER" -eq 1 ]; then
        req_dir="$(dirname "$req_file")"
        if [ "$req_dir" = "." ]; then
            noble_file="requirements.noble.txt"
        else
            noble_file="${req_dir}/requirements.noble.txt"
        fi
        if [ -f "$noble_file" ]; then
            echo "$noble_file"
            return 0
        fi
        echo "warning: Ubuntu ${UBUNTU_VERSION_ID} 未找到 $noble_file，回退到 $req_file" >&2
    fi
    echo "$req_file"
}

pip_install_requirements() {
    local req_file="$1"
    local resolved_req

    resolved_req="$(resolve_requirements_file "$req_file")"
    if [ ! -f "$resolved_req" ]; then
        echo "requirements 文件不存在，跳过: $resolved_req"
        return 0
    fi

    echo "Installing Python deps from: $resolved_req"
    if [ "$IS_UBUNTU_24_04_OR_NEWER" -eq 1 ]; then
        # PEP 668: 系统 Python 需显式允许（部署脚本场景）
        python3 -m pip install -r "$resolved_req" --break-system-packages
    else
        # 传统环境（如 x86 + Ubuntu 20.04）保持原行为
        pip3 install -r "$resolved_req"
    fi
}

cd $H12PRO_CONTROLLER_NODE_DIR
pip_install_requirements "requirements.txt"
pip_install_requirements "$NOITOM_HI5_HAND_UDP_PYTHON/requirements.txt"

echo "KUAVO_ROS_CONTROL_WS_PATH: $KUAVO_ROS_CONTROL_WS_PATH"
echo "SERVICE_DIR: $SERVICE_DIR"
echo "MONITOR_OCS2_H12PRO: $MONITOR_OCS2_H12PRO"
echo "KUAVO_REMOTE_PATH: $KUAVO_REMOTE_PATH"

if [ "$KUAVO_CONTROL_SCHEME" = "rl" ]; then
    cd $KUAVO_RL_WS_PATH
    catkin config -DCMAKE_ASM_COMPILER=/usr/bin/as -DCMAKE_BUILD_TYPE=Release
    if [ -d "$RL_INSTALLED_DIR" ] && [ -f "$RL_INSTALLED_DIR/setup.bash" ]; then
        echo "Sourcing existing installation..."
        source $RL_INSTALLED_DIR/setup.bash
    fi
    catkin build humanoid_controllers

fi

cd $KUAVO_ROS_CONTROL_WS_PATH
catkin config -DCMAKE_ASM_COMPILER=/usr/bin/as -DCMAKE_BUILD_TYPE=Release
if [ -d "$INSTALLED_DIR" ] && [ -f "$INSTALLED_DIR/setup.bash" ]; then
    echo "Sourcing existing installation..."
    source $INSTALLED_DIR/setup.bash
fi
catkin build humanoid_controllers
catkin build h12pro_controller_node
# G11 遥控器需编译 g11_controller_node：其 g11_screen_protocol 协议库由
# ocs2_h12pro_node.py 运行时 import（屏幕端指令），不编译则屏幕端指令降级禁用。
if [ "$REMOTE_CONTROLLER_TYPE" = "g11" ]; then
    echo "已选择 G11 遥控器, 编译 g11_controller_node (屏幕指令协议层)..."
    catkin build g11_controller_node
    G11_SCREEN_PROTOCOL_SRC="$KUAVO_ROS_CONTROL_WS_PATH/src/humanoid-control/g11_controller_node/scripts/g11_screen_protocol.py"
    G11_DIST_DIR="$KUAVO_ROS_CONTROL_WS_PATH/devel/lib/python3/dist-packages"
    if [ -f "$G11_SCREEN_PROTOCOL_SRC" ]; then
        mkdir -p "$G11_DIST_DIR"
        ln -sf "$G11_SCREEN_PROTOCOL_SRC" "$G11_DIST_DIR/g11_screen_protocol.py"
        echo "g11_screen_protocol 已挂载到 devel python 路径: $G11_DIST_DIR/g11_screen_protocol.py"
    else
        echo "警告: 未找到 $G11_SCREEN_PROTOCOL_SRC, 屏幕端指令将不可用"
    fi
fi
catkin build humanoid_plan_arm_trajectory
catkin build kuavo_ros_interfaces

if ls /dev | grep usb_remote; then
  echo "Device file exists."
else
  echo "Device file does not exist."
  cd $KUAVO_REMOTE_PATH
  sudo chmod +x creat_remote_udev_rule.sh
  sudo ./creat_remote_udev_rule.sh
fi

cleanup_h12_log_rule() {
    local rule_target="/etc/udev/rules.d/99-H12_log_serial.rules"
    local log_link="/dev/H12_log_channel"
    local old_target=""

    echo "清理旧 H12 日志串口规则和链接..."
    if [ -f "$rule_target" ]; then
        sudo rm -f "$rule_target"
        echo "已删除旧规则：$rule_target"
    else
        echo "旧规则不存在，无需删除。"
    fi

    # 只删除旧规则创建的软链接，绝不删除底层 ttyUSB 设备。
    if [ -L "$log_link" ]; then
        old_target="$(readlink -f "$log_link" 2>/dev/null || true)"
        sudo rm -f "$log_link"
        echo "已删除旧链接：$log_link -> $old_target"
    else
        echo "旧 H12 日志链接不存在，无需删除。"
    fi

    # 只 reload，不做全局 udev trigger。
    sudo udevadm control --reload-rules
}

while true; do
    echo "是否启用 H12 日志串口？(y=检测并安装规则，n=禁用并删除旧规则) (y/n): "
    read -r load_h12_log_channel
    if [[ "$load_h12_log_channel" == "y" || "$load_h12_log_channel" == "Y" ]]; then
        # 先清理旧规则，确保检测失败时也不会留下可误匹配 IMU 的历史规则。
        cleanup_h12_log_rule
        echo "正在检测并安装 H12 日志串口规则..."
        cd "$SCRIPT_DIR"
        sudo chmod +x load_h12_log_serial_rule.sh
        if sudo ./load_h12_log_serial_rule.sh; then
            echo "H12 日志串口规则安装完成。"
        else
            echo "未检测到有效的独立 H12 日志串口，不安装规则。"
            echo "系统保持无 H12 日志规则状态，不影响 IMU。"
        fi
        break
    elif [[ "$load_h12_log_channel" == "n" || "$load_h12_log_channel" == "N" ]]; then
        echo "不启用 H12 日志串口，清理旧规则。"
        cleanup_h12_log_rule
        break
    else
        echo "输入无效，请输入 y 或 n。"
    fi
done

echo "Current robot version: $ROBOT_VERSION"

if [ -z "$ROS_MASTER_URI" ]; then
    ROS_MASTER_URI="http://localhost:11311"
    echo "ROS_MASTER_URI is empty, using default: $ROS_MASTER_URI"
fi

if [ -z "$ROS_IP" ]; then
    ROS_IP="127.0.0.1"
    echo "ROS_IP is empty, using default: $ROS_IP"
fi

if [ -z "$ROS_HOSTNAME" ]; then
    if [ "$ROS_MASTER_URI" == "http://kuavo_master:11311" ]; then
        ROS_HOSTNAME=kuavo_master  
        echo "ROS_MASTER_URI is http://kuavo_master:11311, using ROS_HOSTNAME: $ROS_HOSTNAME"
    fi
fi

echo "Current ROS_MASTER_URI: $ROS_MASTER_URI"
echo "Current ROS_IP: $ROS_IP"
echo "Current ROS_HOSTNAME:$ROS_HOSTNAME"

# 询问用户选择楼梯建图相机类型
echo "请问机器人楼梯建图的相机类型为："
echo "1. 奥比中光"
echo "2. D435"
echo -n "请选择 (默认为奥比中光，直接回车选择默认): "
read -r camera_choice

case $camera_choice in
    2)
        STAIR_DETECTION_CAMERA="d435"
        echo "已选择: D435"
        ;;
    1|""|*)
        STAIR_DETECTION_CAMERA="orbbec"
        echo "已选择: 奥比中光"
        ;;
esac

echo "楼梯建图相机类型: $STAIR_DETECTION_CAMERA"

# ik_backend 写到用户覆盖文件。启动控制器和进入 VR 时都读它，
# 不把后端选择只烘焙进 systemd，避免改 yaml 后必须重新部署。
USER_VR_CONFIG="$HOME/.config/lejuconfig/h12_vr_launch.yaml"
write_user_vr_field() {
    local key="$1"
    local value="$2"
    local comment="$3"
    mkdir -p "$(dirname "$USER_VR_CONFIG")"
    if [ -f "$USER_VR_CONFIG" ] && grep -q "^${key}:" "$USER_VR_CONFIG"; then
        sed -i "s|^${key}:.*|${key}: ${value}|" "$USER_VR_CONFIG"
    elif [ -f "$USER_VR_CONFIG" ]; then
        printf '\n# %s\n%s: %s\n' "$comment" "$key" "$value" >> "$USER_VR_CONFIG"
    else
        cat > "$USER_VR_CONFIG" <<EOF
# 由 deploy_autostart.sh 写入。缺省字段沿用包内 config/h12_vr_launch.yaml。
# ${comment}
${key}: ${value}
EOF
    fi
    echo "已写入 ${key}: ${value} -> $USER_VR_CONFIG"
}

while true; do
    echo "请选择 VR 遥操 IK 后端（写入 h12_vr_launch.yaml 的 ik_backend）："
    echo "1. Drake IK（launch_quest3_ik，默认绝对式）"
    echo "2. 全身速度 IK（quest_velocity_ik；轮臂控制器改为 load_kuavo_real_velocity_ik）"
    echo -n "请选择 (默认为 Drake IK，直接回车选择默认): "
    read -r ik_backend_choice
    case "$ik_backend_choice" in
        2)
            IK_BACKEND=velocity
            echo "已选择: 全身速度 IK"
            break
            ;;
        1|"")
            IK_BACKEND=drake
            echo "已选择: Drake IK"
            break
            ;;
        *)
            echo "输入无效，请输入 1 或 2，直接回车默认 Drake IK。"
            ;;
    esac
done

if [ "$IK_BACKEND" = "velocity" ] && [ "$KUAVO_CONTROL_SCHEME" = "rl" ]; then
    echo ""
    echo "[错误] 全身速度 IK 不能与 rl 控制方案同时使用。"
    echo "       rl 没有 load_kuavo_real_velocity_ik 这条控制器。"
    echo "       请重新运行本脚本，控制方案选 1 (ocs2) 或 3 (multi)，或 IK 后端选 1 (Drake)。"
    exit 1
fi

write_user_vr_field "ik_backend" "$IK_BACKEND" "遥操 IK 后端: drake 或 velocity"

if [ "$IK_BACKEND" = "velocity" ]; then
    while true; do
        echo "全身速度 IK 是否使用增量模式（写入 teleop_mode，传给 quest_velocity_ik.launch）："
        echo "1. 绝对式（teleop_mode:=absolute）"
        echo "2. 增量式（teleop_mode:=incremental）"
        echo -n "请选择 (默认为绝对式，直接回车选择默认): "
        read -r teleop_mode_choice
        case "$teleop_mode_choice" in
            2)
                TELEOP_MODE=incremental
                echo "已选择: 增量式"
                break
                ;;
            1|"")
                TELEOP_MODE=absolute
                echo "已选择: 绝对式"
                break
                ;;
            *)
                echo "输入无效，请输入 1 或 2，直接回车默认绝对式。"
                ;;
        esac
    done
    write_user_vr_field "teleop_mode" "$TELEOP_MODE" "全身速度 IK 遥操模式: absolute 或 incremental"
fi

if [ "$IK_BACKEND" = "velocity" ]; then
    echo "全身速度 IK：编译 wheel_arm_abs_vel"
    cd "$KUAVO_ROS_CONTROL_WS_PATH"
    if [ -d "$INSTALLED_DIR" ] && [ -f "$INSTALLED_DIR/setup.bash" ]; then
        # shellcheck disable=SC1090
        source "$INSTALLED_DIR/setup.bash"
    fi
    catkin build wheel_arm_abs_vel
fi

# 询问用户选择 VR 拉起方式
echo "请选择 VR 拉起方式："
echo "1. 仅 VR 控制"
echo "2. VR 控制 + Orbbec 视频回传"
echo -n "请选择 (默认为仅 VR 控制，直接回车选择默认): "
read -r vr_launch_choice

case $vr_launch_choice in
    2)
        if [ "$IK_BACKEND" = "velocity" ]; then
            LAUNCH_VR_REMOTE_CONTROL_CMD="roslaunch wheel_arm_abs_vel quest_velocity_ik.launch enable_videostream:=true"
        else
            LAUNCH_VR_REMOTE_CONTROL_CMD="roslaunch noitom_hi5_hand_udp_python launch_quest3_ik_videostream_orbbec.launch"
        fi
        echo -n "请输入 Quest3 IP (可选，直接回车不指定): "
        read -r quest3_ip_address
        if [ -n "$quest3_ip_address" ]; then
            # 写入用户配置 yaml，运行时统一读取该文件，避免硬编码进 systemd 环境变量
            if [ -f "$USER_VR_CONFIG" ]; then
                if grep -q '^ip_address:' "$USER_VR_CONFIG"; then
                    sed -i "s|^ip_address:.*|ip_address: \"$quest3_ip_address\"|" "$USER_VR_CONFIG"
                else
                    echo "ip_address: \"$quest3_ip_address\"" >> "$USER_VR_CONFIG"
                fi
            else
                mkdir -p "$HOME/.config/lejuconfig"
                echo "ip_address: \"$quest3_ip_address\"" > "$USER_VR_CONFIG"
            fi
            echo "已写入 $USER_VR_CONFIG"
        fi
        echo "已选择: VR 控制 + Orbbec 视频回传"
        ;;
    1|""|*)
        if [ "$IK_BACKEND" = "velocity" ]; then
            LAUNCH_VR_REMOTE_CONTROL_CMD="roslaunch wheel_arm_abs_vel quest_velocity_ik.launch"
        else
            LAUNCH_VR_REMOTE_CONTROL_CMD="roslaunch noitom_hi5_hand_udp_python launch_quest3_ik.launch"
        fi
        echo "已选择: 仅 VR 控制"
        ;;
esac

echo "VR 拉起命令: $LAUNCH_VR_REMOTE_CONTROL_CMD"
echo "实际启动时以 $USER_VR_CONFIG 的 ik_backend 为准；velocity 会改用 platform_roslaunch.sh 拉起上述 launch。"

sed -i "s|^Environment=ROS_MASTER_URI=.*|Environment=ROS_MASTER_URI=$ROS_MASTER_URI|" $OCS2_H12PRO_MONITOR_SERVICE
sed -i "s|^Environment=ROS_IP=.*|Environment=ROS_IP=$ROS_IP|" $OCS2_H12PRO_MONITOR_SERVICE
sed -i "s|^Environment=KUAVO_CONTROL_SCHEME=.*|Environment=KUAVO_CONTROL_SCHEME=$KUAVO_CONTROL_SCHEME|" $OCS2_H12PRO_MONITOR_SERVICE
sed -i "s|^Environment=ROS_HOSTNAME=.*|Environment=ROS_HOSTNAME=$ROS_HOSTNAME|" $OCS2_H12PRO_MONITOR_SERVICE
sed -i "s|^Environment=KUAVO_ROS_CONTROL_WS_PATH=.*|Environment=KUAVO_ROS_CONTROL_WS_PATH=$KUAVO_ROS_CONTROL_WS_PATH|" $OCS2_H12PRO_MONITOR_SERVICE
sed -i "s|^Environment=KUAVO_RL_WS_PATH=.*|Environment=KUAVO_RL_WS_PATH=$KUAVO_RL_WS_PATH|" $OCS2_H12PRO_MONITOR_SERVICE
sed -i "s|^Environment=ROBOT_VERSION=.*|Environment=ROBOT_VERSION=$ROBOT_VERSION|" $OCS2_H12PRO_MONITOR_SERVICE
sed -i "s|^Environment=NODE_SCRIPT=.*|Environment=NODE_SCRIPT=$START_OCS2_H12PRO_NODE|" $OCS2_H12PRO_MONITOR_SERVICE
sed -i "s|^Environment=STAIR_DETECTION_CAMERA=.*|Environment=STAIR_DETECTION_CAMERA=$STAIR_DETECTION_CAMERA|" $OCS2_H12PRO_MONITOR_SERVICE
if grep -q '^Environment="*LAUNCH_VR_REMOTE_CONTROL_CMD=' $OCS2_H12PRO_MONITOR_SERVICE; then
    sed -i "s|^Environment=\"*LAUNCH_VR_REMOTE_CONTROL_CMD=.*|Environment=\"LAUNCH_VR_REMOTE_CONTROL_CMD=$LAUNCH_VR_REMOTE_CONTROL_CMD\"|" $OCS2_H12PRO_MONITOR_SERVICE
else
    sed -i "/^Environment=STAIR_DETECTION_CAMERA=.*/a Environment=\"LAUNCH_VR_REMOTE_CONTROL_CMD=$LAUNCH_VR_REMOTE_CONTROL_CMD\"" $OCS2_H12PRO_MONITOR_SERVICE
fi
sed -i "s|^ExecStart=.*|ExecStart=$MONITOR_OCS2_H12PRO|" $OCS2_H12PRO_MONITOR_SERVICE

# 写入遥控器类型到 systemd 服务 (REMOTE_CONTROLLER_TYPE 环境变量)
# 供 monitor -> start 脚本 -> roslaunch -> ocs2_h12pro_node 链路读取
if grep -q "^Environment=REMOTE_CONTROLLER_TYPE=" $OCS2_H12PRO_MONITOR_SERVICE; then
    sed -i "s|^Environment=REMOTE_CONTROLLER_TYPE=.*|Environment=REMOTE_CONTROLLER_TYPE=$REMOTE_CONTROLLER_TYPE|" $OCS2_H12PRO_MONITOR_SERVICE
else
    sed -i "/^Environment=STAIR_DETECTION_CAMERA=.*/a Environment=REMOTE_CONTROLLER_TYPE=$REMOTE_CONTROLLER_TYPE" $OCS2_H12PRO_MONITOR_SERVICE
fi

sudo cp $OCS2_H12PRO_MONITOR_SERVICE /etc/systemd/system/
sudo systemctl daemon-reload

# 同步写入 bashrc，确保终端 roslaunch 也能读取 KUAVO_CONTROL_SCHEME
if grep -q "^export KUAVO_CONTROL_SCHEME=" ~/.bashrc; then
    sed -i "s|^export KUAVO_CONTROL_SCHEME=.*|export KUAVO_CONTROL_SCHEME=$KUAVO_CONTROL_SCHEME|" ~/.bashrc
else
    echo "export KUAVO_CONTROL_SCHEME=$KUAVO_CONTROL_SCHEME" >> ~/.bashrc
fi
echo "已将 KUAVO_CONTROL_SCHEME=$KUAVO_CONTROL_SCHEME 写入 ~/.bashrc"

# 同步写入 bashrc，确保终端 roslaunch 也能读取 REMOTE_CONTROLLER_TYPE
if grep -q "^export REMOTE_CONTROLLER_TYPE=" ~/.bashrc; then
    sed -i "s|^export REMOTE_CONTROLLER_TYPE=.*|export REMOTE_CONTROLLER_TYPE=$REMOTE_CONTROLLER_TYPE|" ~/.bashrc
else
    echo "export REMOTE_CONTROLLER_TYPE=$REMOTE_CONTROLLER_TYPE" >> ~/.bashrc
fi
echo "已将 REMOTE_CONTROLLER_TYPE=$REMOTE_CONTROLLER_TYPE 写入 ~/.bashrc"

sudo apt-get install tmux

if [ ! -f ~/.tmux.conf ]; then
    touch ~/.tmux.conf
fi

if ! grep -q "set-option -g default-shell /bin/bash" ~/.tmux.conf; then
    echo "set-option -g default-shell /bin/bash" >> ~/.tmux.conf
    echo "set-option -g mouse on" >> ~/.tmux.conf
fi


echo "stop all ros node"
sudo pkill ros -f || true
sudo pkill -f h12pro_channel_publisher || true
echo "stop all ros node successfully"

sudo systemctl start ocs2_h12pro_monitor.service
sudo systemctl enable ocs2_h12pro_monitor.service

echo "h12pro monitor service deploy successfully"
