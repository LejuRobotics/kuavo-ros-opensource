#include "dexhand_mujoco_node.h"
#include "motion_capture_ik/SG100HandBridge.h"
#include "dexhand/mujoco_dexhand.hpp"
#include "dexhand/linkerl6_hand.hpp"
#include "dexhand/linkero6_hand.hpp"
#include "dexhand/heiman_hand.hpp"
#include "sensor_msgs/JointState.h"
#include "std_msgs/Bool.h"
#include <tuple>
#include <string>
#include <array>
#include <iostream>
#include "kuavo_assets/include/package_path.h"


namespace mujoco_node {
using namespace eef_controller;



DexHandMujocoRosNode::DexHandMujocoRosNode() = default;

DexHandMujocoRosNode::~DexHandMujocoRosNode() {
    stop();
}

bool DexHandMujocoRosNode::init(ros::NodeHandle& nh,
    const mjModel* model,
    const JointGroupAddress &r_hand_address,
    const JointGroupAddress &l_hand_address,
    HandType hand_type,
    double frequency) {

    nh_ = nh;
    frequency_ = frequency;
    hand_type_ = hand_type;

    finger_count_ = std::tuple_size<UnsignedFingerArray>::value;
    hand_count_ = std::tuple_size<UnsignedDualHandsArray>::value;

    /* ROS */
    auto right_hand_callback = [this](const kuavo_msgs::dexhandCommand::ConstPtr& msg) {
        this->controlSingleHand(HandSide::RIGHT, msg);
    };

    auto left_hand_callback = [this](const kuavo_msgs::dexhandCommand::ConstPtr& msg) {
        this->controlSingleHand(HandSide::LEFT, msg);
    };
    if (hand_type_ == HandType::LINKER_L6) {
        // Linker L6手：订阅新的标准控制话题，发布手部状态话题
        linker_l_hand_command_sub_ = nh_.subscribe<sensor_msgs::JointState>("/cb_left_hand_control_cmd", 10, &DexHandMujocoRosNode::linkerLeftHandCommandCallback, this);
        linker_r_hand_command_sub_ = nh_.subscribe<sensor_msgs::JointState>("/cb_right_hand_control_cmd", 10, &DexHandMujocoRosNode::linkerRightHandCommandCallback, this);
        l_hand_state_pub_ = nh_.advertise<sensor_msgs::JointState>("/cb_left_hand_state", 10);
        r_hand_state_pub_ = nh_.advertise<sensor_msgs::JointState>("/cb_right_hand_state", 10);
        ROS_INFO("[DexHandMujoco] ✅ LinkerL6 hand control topics subscribed! Listening to /cb_left_hand_control_cmd and /cb_right_hand_control_cmd");
        ROS_INFO("[DexHandMujoco] ✅ LinkerL6 hand state topics advertised! Publishing to /cb_left_hand_state and /cb_right_hand_state");
    } else if (hand_type_ == HandType::LINKER_O6) {
        // Linker O6手：仅订阅旧接口control_robot_hand_position，发布旧状态话题dexhand/state
        status_pub_ = nh_.advertise<sensor_msgs::JointState>("dexhand/state", 10);
        hand_sub_ = nh_.subscribe("control_robot_hand_position", 10, &DexHandMujocoRosNode::controlHandCallback, this);
        ROS_INFO("[DexHandMujoco] ✅ LinkerO6 hand compatible topics subscribed! Listening to control_robot_hand_position");
        ROS_INFO("[DexHandMujoco] ✅ LinkerO6 hand compatible state topic advertised! Publishing to dexhand/state");
    } else if (hand_type_ == HandType::HEIMAN) {
        // heiman SG100手：订阅 11 维弧度命令话题，发布 11 维状态话题
        heiman_command_sub_ = nh_.subscribe("/sg100_hand_command", 10, &DexHandMujocoRosNode::heimanCommandCallback, this);
        heiman_state_pub_ = nh_.advertise<kuavo_msgs::SG100HandState>("/sg100_hand_state", 10);
        ROS_INFO("[DexHandMujoco] ✅ Heiman hand subscribed to /sg100_hand_command");
        ROS_INFO("[DexHandMujoco] ✅ Heiman hand publishes /sg100_hand_state");
    } else {
        // 强脑手：兼容旧的所有控制话题和状态发布
        status_pub_ = nh_.advertise<sensor_msgs::JointState>("dexhand/state", 10);
        command_sub_ = nh_.subscribe("dexhand/command", 10, &DexHandMujocoRosNode::dualHandCommandCallback, this);
        r_hand_command_sub_ = nh_.subscribe<kuavo_msgs::dexhandCommand>("dexhand/right/command", 10, right_hand_callback);
        l_hand_command_sub_ = nh_.subscribe<kuavo_msgs::dexhandCommand>("dexhand/left/command", 10, left_hand_callback);
        hand_sub_ = nh_.subscribe("control_robot_hand_position", 10, &DexHandMujocoRosNode::controlHandCallback, this);
        gesture_execute_srv_ = nh_.advertiseService("gesture/execute", &DexHandMujocoRosNode::gestureExecuteCallback, this);
        gesture_list_srv_ = nh_.advertiseService("gesture/list", &DexHandMujocoRosNode::gestureListCallback, this);
        gesture_exec_state_srv_ = nh_.advertiseService("gesture/execute_state", &DexHandMujocoRosNode::gestureExecuteStateCallback, this);
    }
    
    /* Initialize controller */
    if (hand_type_ == HandType::QIANGNAO) {
        l_dexhand_ = std::make_shared<MujocoDexHand>(model, l_hand_address);
        r_dexhand_ = std::make_shared<MujocoDexHand>(model, r_hand_address);
    } else if (hand_type_ == HandType::LINKER_L6) {
        l_dexhand_ = std::make_shared<LinkerL6Hand>(model, l_hand_address);
        r_dexhand_ = std::make_shared<LinkerL6Hand>(model, r_hand_address);
    } else if (hand_type_ == HandType::LINKER_O6) {
        l_dexhand_ = std::make_shared<LinkerO6Hand>(model, l_hand_address);
        r_dexhand_ = std::make_shared<LinkerO6Hand>(model, r_hand_address);
    } else if (hand_type_ == HandType::HEIMAN) {
        l_dexhand_ = std::make_shared<HeimanHand>(model, l_hand_address, HeimanHand::kLeftRestPose);
        r_dexhand_ = std::make_shared<HeimanHand>(model, r_hand_address, HeimanHand::kRightRestPose);
    }

    auto kuavo_assets_path = ocs2::kuavo_assets::getPath();
    std::string gesture_filepath = kuavo_assets_path + "/config/gesture/preset_gestures.json";
    controller_ = DexhandController::Create(gesture_filepath);
    if(!controller_->init(l_dexhand_, r_dexhand_)) {
        std::cerr << "[DexHandMujocoRosNode] Failed to initialize." << std::endl;
        return false;
    }
    
    /* create publish thread */
    running_ = true;
    publish_thread_ = std::thread(&DexHandMujocoRosNode::publish_loop, this);

    if (hand_type_ == HandType::QIANGNAO || hand_type_ == HandType::LINKER_O6) {
    vr_hand_sub_ = nh_.subscribe("/quest3/hand_command", 10, &DexHandMujocoRosNode::vrHandCallback, this);
    vr_hand_session_srv_ = nh_.advertiseService("/dexhand/set_vr_hand_session", &DexHandMujocoRosNode::setVrHandSession, this);
    }

    /* subscribe to enable control state (latched topic) */
    enable_control_state_sub_ = nh_.subscribe<std_msgs::Bool>("/enable_control_state", 1, &DexHandMujocoRosNode::enableControlCallback, this);

    if (hand_type_ == HandType::HEIMAN) {
        sg100_gesture_ = std::make_unique<HighlyDynamic::SG100HandBridge>(nh_);
        sg100_gesture_->setCommandHandler(
            [this](const kuavo_msgs::SG100HandCommand& cmd) {
                heimanCommandCallback(
                    boost::make_shared<kuavo_msgs::SG100HandCommand>(cmd));
            });
        sg100_gesture_->start();
    }

    return true;
}

void DexHandMujocoRosNode::stop() {
    sg100_gesture_.reset();
    running_ = false;
    if (publish_thread_.joinable()) {
        publish_thread_.join();
    }
}

void DexHandMujocoRosNode::enableControlCallback(const std_msgs::Bool::ConstPtr& msg) {
    bool prev = enable_control_.load(std::memory_order_acquire);
    if (prev && !msg->data) {
        // Disable: abort gesture + hold current position
        enable_control_.store(false, std::memory_order_release);
        controller_->abort_gesture();
        auto status = controller_->get_finger_status();
        UnsignedDualHandsArray cur;
        for (int i = 0; i < 6; i++) {
            cur[0][i] = status[0]->positions[i];
            cur[1][i] = status[1]->positions[i];
        }
        // Linker L6: getFingerStatus returns internal convention (0=open, 255=closed),
        // but setFingerPositions expects external convention (255=open, 0=closed).
        // Reverse so the hold position doesn't invert the hand.
        if (hand_type_ == HandType::LINKER_L6) {
            for (int i = 0; i < 6; i++) {
                cur[0][i] = 255 - cur[0][i];
                cur[1][i] = 255 - cur[1][i];
            }
        }
        controller_->send_position(cur);
    } else if (!prev && msg->data) {
        enable_control_.store(true, std::memory_order_release);
    }
}

void DexHandMujocoRosNode::readCallback(const mjData *d)
{
    if(l_dexhand_) l_dexhand_->readCallback(d);
    if(r_dexhand_) r_dexhand_->readCallback(d);
}

void DexHandMujocoRosNode::writeCallback(mjData *d)
{
    if(l_dexhand_) l_dexhand_->writeCallback(d);
    if(r_dexhand_) r_dexhand_->writeCallback(d);
}

void DexHandMujocoRosNode::publish_loop()
{
    while (running_)  {
        // heiman：发布 11 维弧度状态到 /sg100_hand_state
        if (hand_type_ == HandType::HEIMAN) {
            auto l_heiman = std::static_pointer_cast<HeimanHand>(l_dexhand_);
            auto r_heiman = std::static_pointer_cast<HeimanHand>(r_dexhand_);
            if (l_heiman && r_heiman) {
                kuavo_msgs::SG100HandState state;
                state.header.stamp = ros::Time::now();
                state.left_hand_connected = true;
                state.right_hand_connected = true;
                auto lp = l_heiman->getJointPositions();
                auto rp = r_heiman->getJointPositions();
                for (int i = 0; i < HeimanHand::JOINT_COUNT; ++i) {
                    state.left_hand_positions.push_back(lp[i]);
                    state.right_hand_positions.push_back(rp[i]);
                }
                heiman_state_pub_.publish(state);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(1000.0/frequency_)));
            continue;
        }
        auto finger_status = controller_->get_finger_status();

        // 强脑手发布旧状态话题dexhand/state
        if (hand_type_ == HandType::QIANGNAO) {
            // Publish finger status
            sensor_msgs::JointState joint_state;
            joint_state.header.stamp = ros::Time::now();
            joint_state.name = {"l_thumb", "l_thumb_aux", "l_index", "l_middle", "l_ring", "l_pinky",
                               "r_thumb", "r_thumb_aux", "r_index", "r_middle", "r_ring", "r_pinky"};

            // Add joint names and positions for both hands
            for (int hand = 0; hand < 2; hand++) {
                for (int finger = 0; finger < 6; finger++) {
                    joint_state.position.push_back(finger_status[hand]->positions[finger]);
                    joint_state.velocity.push_back(finger_status[hand]->speeds[finger]);
                    joint_state.effort.push_back(finger_status[hand]->currents[finger]);
                }
            }

            status_pub_.publish(joint_state);
        }
        // Linker O6手发布旧状态话题dexhand/state
        else if (hand_type_ == HandType::LINKER_O6) {
            // Publish finger status
            sensor_msgs::JointState joint_state;
            joint_state.header.stamp = ros::Time::now();
            joint_state.name = {"l_thumb_flex", "l_thumb_roll", "l_index_flex", "l_middle_flex", "l_ring_flex", "l_pinky_flex",
                               "r_thumb_flex", "r_thumb_roll", "r_index_flex", "r_middle_flex", "r_ring_flex", "r_pinky_flex"};

            // Add joint names and positions for both hands
            for (int hand = 0; hand < 2; hand++) {
                for (int finger = 0; finger < 6; finger++) {
                    joint_state.position.push_back(finger_status[hand]->positions[finger]);
                    joint_state.velocity.push_back(finger_status[hand]->speeds[finger]);
                    joint_state.effort.push_back(finger_status[hand]->currents[finger]);
                }
            }

            status_pub_.publish(joint_state);
        }
        // Linker L6手发布左右手独立状态话题
        else if (hand_type_ == HandType::LINKER_L6) {
            // 发布左手状态
            sensor_msgs::JointState l_hand_state;
            l_hand_state.header.stamp = ros::Time::now();
            l_hand_state.name = {"l_thumb_flex", "l_thumb_roll", "l_index_flex", "l_middle_flex", "l_ring_flex", "l_pinky_flex"};

            for (int finger = 0; finger < 6; finger++) {
                l_hand_state.position.push_back(255 - finger_status[0]->positions[finger]); // 反转：内部0=张开→对外255=张开，内部255=闭合→对外0=闭合
                l_hand_state.velocity.push_back(finger_status[0]->speeds[finger]);     // 速度阈值，无实际作用
                l_hand_state.effort.push_back(finger_status[0]->currents[finger]);     // 电流
            }

            l_hand_state_pub_.publish(l_hand_state);

            // 发布右手状态
            sensor_msgs::JointState r_hand_state;
            r_hand_state.header.stamp = ros::Time::now();
            r_hand_state.name = {"r_thumb_flex", "r_thumb_roll", "r_index_flex", "r_middle_flex", "r_ring_flex", "r_pinky_flex"};

            for (int finger = 0; finger < 6; finger++) {
                r_hand_state.position.push_back(255 - finger_status[1]->positions[finger]); // 反转：内部0=张开→对外255=张开，内部255=闭合→对外0=闭合
                r_hand_state.velocity.push_back(finger_status[1]->speeds[finger]);     // 速度阈值，无实际作用
                r_hand_state.effort.push_back(finger_status[1]->currents[finger]);     // 电流
            }

            r_hand_state_pub_.publish(r_hand_state);
        }

        // Sleep to maintain publish frequency
        std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(1000.0/frequency_)));
    }
}

int DexHandMujocoRosNode::get_hand_joints_num() {
    return finger_count_ * hand_count_;
}

void DexHandMujocoRosNode::heimanCommandCallback(const kuavo_msgs::SG100HandCommand::ConstPtr& msg) {
    if (!enable_control_.load(std::memory_order_acquire)) return;

    // 11 维弧度命令：left_hand_positions / right_hand_positions
    auto l = std::static_pointer_cast<HeimanHand>(l_dexhand_);
    auto r = std::static_pointer_cast<HeimanHand>(r_dexhand_);

    if (l && static_cast<int>(msg->left_hand_positions.size()) >= HeimanHand::JOINT_COUNT) {
        std::array<double, HeimanHand::JOINT_COUNT> lp{};
        for (int i = 0; i < HeimanHand::JOINT_COUNT; ++i) {
            lp[i] = msg->left_hand_positions[i];
        }
        l->setJointPositionsRadians(lp);
    }
    if (r && static_cast<int>(msg->right_hand_positions.size()) >= HeimanHand::JOINT_COUNT) {
        std::array<double, HeimanHand::JOINT_COUNT> rp{};
        for (int i = 0; i < HeimanHand::JOINT_COUNT; ++i) {
            rp[i] = msg->right_hand_positions[i];
        }
        r->setJointPositionsRadians(rp);
    }
}

void DexHandMujocoRosNode::dualHandCommandCallback(const kuavo_msgs::dexhandCommand::ConstPtr& msg) {
    if (!enable_control_.load(std::memory_order_acquire)) return;
    if(!running_) {
        return ;
    }

    /* check control mode*/
    if(msg->control_mode != kuavo_msgs::dexhandCommand::POSITION_CONTROL 
        && msg->control_mode != kuavo_msgs::dexhandCommand::VELOCITY_CONTROL) {
            std::cerr << "[DexHandMujocoRosNode] Unsupported control mode:" << static_cast<int>(msg->control_mode) << std::endl;
            return ;
    }

    constexpr int finger_count = std::tuple_size<UnsignedFingerArray>::value;
    constexpr int hand_count = std::tuple_size<UnsignedDualHandsArray>::value;

    if (msg->data.size() != finger_count*hand_count) {
        std::cerr << "[DexHandMujocoRosNode] Invalid data size:" << msg->data.size() << "!= " << finger_count*hand_count << std::endl;
    }

    if(msg->control_mode == kuavo_msgs::dexhandCommand::POSITION_CONTROL) {
        UnsignedDualHandsArray positions;
        // Assign values to left and right hands
        for(int i = 0; i < finger_count; i++) {
            positions[0][i] = std::min<uint16_t>(100, std::max<uint16_t>(0, msg->data[i]));
            positions[1][i] = std::min<uint16_t>(100, std::max<uint16_t>(0, msg->data[i + finger_count]));
        }
        controller_->send_position(positions);
    } else if(msg->control_mode == kuavo_msgs::dexhandCommand::VELOCITY_CONTROL) {
        DualHandsArray vels;
        // Assign values to left and right hands
        for(int i = 0; i < finger_count; i++) {
            vels[0][i] = std::min<int16_t>(100, std::max<int16_t>(-100, msg->data[i]));
            vels[1][i] = std::min<int16_t>(100, std::max<int16_t>(-100, msg->data[i + finger_count]));
        }
        controller_->send_speed(vels);
    }
}

void DexHandMujocoRosNode::controlSingleHand(HandSide side, const kuavo_msgs::dexhandCommand::ConstPtr& msg) {
    if (!enable_control_.load(std::memory_order_acquire)) return;
    if(!running_) {
        return ;
    }

    /* check control mode*/
    if(msg->control_mode != kuavo_msgs::dexhandCommand::POSITION_CONTROL 
        && msg->control_mode != kuavo_msgs::dexhandCommand::VELOCITY_CONTROL) {
            std::cerr << "[DexHandMujocoRosNode] Unsupported control mode:" << static_cast<int>(msg->control_mode) << std::endl;
            return ;
    }

    constexpr int finger_count = std::tuple_size<UnsignedFingerArray>::value; // 获取大小
    if (msg->data.size() != finger_count) {
        std::cerr << "[DexHandMujocoRosNode] Invalid data size:" << msg->data.size() << "!= " << finger_count << std::endl;
    }

    if(msg->control_mode == kuavo_msgs::dexhandCommand::POSITION_CONTROL) {
        UnsignedFingerArray positions;
        for(int i = 0; i < finger_count; i++) {
            positions[i] = std::min<uint16_t>(100, std::max<uint16_t>(0, msg->data[i]));
        }
        
       if (side == HandSide::LEFT) {
            controller_->send_left_position(positions);
        }
        else if (side == HandSide::RIGHT) {
            controller_->send_right_position(positions);
        }
    } else if(msg->control_mode == kuavo_msgs::dexhandCommand::VELOCITY_CONTROL) {
        FingerArray vels;
        for(int i = 0; i < finger_count; i++) {
            vels[i] = std::min<int16_t>(100, std::max<int16_t>(-100, msg->data[i]));
        }
        if (side == HandSide::LEFT) {
            controller_->send_left_speed(vels);
        }
        else if (side == HandSide::RIGHT) {
            controller_->send_right_speed(vels);
        }
    }
}



void DexHandMujocoRosNode::controlHandCallback(const kuavo_msgs::robotHandPosition::ConstPtr& msg) {
    if (!vr_hand_gate_.submit("", [this, &msg] { applyHandCommand(msg); }))
        ROS_DEBUG_THROTTLE(1.0, "Rejected ordinary hand command during VR session");
}

void DexHandMujocoRosNode::vrHandCallback(const kuavo_msgs::VrHandCommand::ConstPtr& msg) {
    if (msg->session_id.empty()) return;
    auto command = boost::make_shared<kuavo_msgs::robotHandPosition>(msg->command);
    if (!vr_hand_gate_.submit(msg->session_id, [this, &command] { applyHandCommand(command); }))
        ROS_DEBUG_THROTTLE(1.0, "Rejected inactive VR hand session");
}

bool DexHandMujocoRosNode::setVrHandSession(kuavo_msgs::SetVrHandSession::Request& req,
                             kuavo_msgs::SetVrHandSession::Response& res) {
    if (req.enabled && (!running_ || !controller_)) {
        res.success = false;
        res.message = "hand controller not ready";
    } else {
        res.success = vr_hand_gate_.set(req.session_id, req.enabled, res.message);
    }
    ROS_INFO_STREAM("VR hand session " << req.session_id << " enabled=" << req.enabled
                    << " success=" << res.success);
    return true;
}

void DexHandMujocoRosNode::applyHandCommand(const kuavo_msgs::robotHandPosition::ConstPtr& msg) {
    if (!enable_control_.load(std::memory_order_acquire)) return;
    if(!running_) {
        return ;
    }

    constexpr int finger_count = std::tuple_size<UnsignedFingerArray>::value;
    // constexpr int hand_count = std::tuple_size<UnsignedDualHandsArray>::value;

    if (msg->left_hand_position.size() != finger_count || msg->right_hand_position.size() != finger_count) 
    {
        ROS_WARN("Received desired positions vector of incorrect size");
        return;
    }

    UnsignedDualHandsArray positions;
    // Assign values to left and right hands
    for(int i = 0; i < finger_count; i++) {
        positions[0][i] = std::min<uint16_t>(100, std::max<uint16_t>(0, msg->left_hand_position[i]));
        positions[1][i] = std::min<uint16_t>(100, std::max<uint16_t>(0, msg->right_hand_position[i]));
    }
    
    controller_->send_position(positions);
    ROS_DEBUG_STREAM("Accepted hand target left0=" << positions[0][0]
                     << " right0=" << positions[1][0]);
}

/* gesture execute service. */
bool DexHandMujocoRosNode::gestureExecuteCallback(kuavo_msgs::gestureExecuteRequest &req,
                        kuavo_msgs::gestureExecuteResponse &res)
{
    if (!controller_) {
        res.success = false;
        res.message = "hand controller not initialized.";
        return false;
    }

    if (!enable_control_.load(std::memory_order_acquire)) {
        res.success = false;
        res.message = "Control is disabled.";
        return false;
    }

    std::string err_msg;
    GestureExecuteInfoVec gesture_tasks;
    for(const auto & gs : req.gestures) {
        gesture_tasks.push_back(GestureExecuteInfo{static_cast<HandSide>(gs.hand_side), gs.gesture_name});
    }
    
    if(gesture_tasks.size() == 0) {
        res.success = false;
        res.message = "No gesture to execute.";
        return false;
    }

    /* execute gestures */
    bool exec_ret = controller_->execute_gestures(gesture_tasks, err_msg);
    if(exec_ret) {
        res.message = "success.";
        res.success = true;
    }    
    else {
        res.message = err_msg;
        res.success = false;
    }
    return true;
}

/* gesture list service. */
bool DexHandMujocoRosNode::gestureListCallback(kuavo_msgs::gestureListRequest &req,
                        kuavo_msgs::gestureListResponse &res)
{
    if (!controller_) {
        res.gesture_infos.clear();
        res.gesture_count  = 0;
        res.success = false;
        res.message = "hand controller not initialized.";
        return false;
    }

    /* convert gesture info to kuavo_msgs::gestureInfo */
    for(const auto &gesture_info : controller_->list_gestures()) {
        kuavo_msgs::gestureInfo msg;
        msg.gesture_name = gesture_info->gesture_name;
        msg.alias = gesture_info->alias;
        msg.description = gesture_info->description;
        res.gesture_infos.push_back(msg);
    }

    res.success = true;
    res.message = "success";
    res.gesture_count = res.gesture_infos.size();
    return true;
}

/* gesture execute state service. */
bool DexHandMujocoRosNode::gestureExecuteStateCallback(kuavo_msgs::gestureExecuteStateRequest &req,
                        kuavo_msgs::gestureExecuteStateResponse &res)
{
    if (!controller_) {
        res.is_executing = false;
        res.message = "hand controller not initialized.";
        return false;
    }

    res.is_executing = controller_->is_gesture_executing();        
    res.message = "success";
    
    return true;
}

// Linker系列灵巧手左手控制指令回调
void DexHandMujocoRosNode::linkerLeftHandCommandCallback(const sensor_msgs::JointState::ConstPtr& msg) {
    if (!enable_control_.load(std::memory_order_acquire)) return;
    if (!running_ || (hand_type_ != HandType::LINKER_L6 && hand_type_ != HandType::LINKER_O6)) {
        return;
    }

    // 消息格式：name数组为["大拇指弯曲", "大拇指横摆", "食指弯曲", "中指弯曲", "无名指弯曲", "小拇指弯曲"]
    // position数组为对应的目标位置，范围0-255
    if (msg->position.size() < 6) {
        std::string hand_name = (hand_type_ == HandType::LINKER_L6) ? "LinkerL6" : "LinkerO6";
        ROS_ERROR("Invalid %s left hand command size: %zu, expected 6", hand_name.c_str(), msg->position.size());
        return;
    }

    UnsignedFingerArray positions;
    for (int i = 0; i < 6; i++) {
        // 截断到0-255范围
        positions[i] = static_cast<uint16_t>(std::clamp(msg->position[i], 0.0, 255.0));
    }


    controller_->send_left_position(positions);
}

// Linker系列灵巧手右手控制指令回调
void DexHandMujocoRosNode::linkerRightHandCommandCallback(const sensor_msgs::JointState::ConstPtr& msg) {
    if (!enable_control_.load(std::memory_order_acquire)) return;
    if (!running_ || (hand_type_ != HandType::LINKER_L6 && hand_type_ != HandType::LINKER_O6)) {
        return;
    }

    // 消息格式：name数组为["大拇指弯曲", "大拇指横摆", "食指弯曲", "中指弯曲", "无名指弯曲", "小拇指弯曲"]
    // position数组为对应的目标位置，范围0-255
    if (msg->position.size() < 6) {
        std::string hand_name = (hand_type_ == HandType::LINKER_L6) ? "LinkerL6" : "LinkerO6";
        ROS_ERROR("Invalid %s right hand command size: %zu, expected 6", hand_name.c_str(), msg->position.size());
        return;
    }

    UnsignedFingerArray positions;
    for (int i = 0; i < 6; i++) {
        // 截断到0-255范围
        positions[i] = static_cast<uint16_t>(std::clamp(msg->position[i], 0.0, 255.0));
    }

    controller_->send_right_position(positions);
}


} // namespace
