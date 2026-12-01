/******************************************************************************
Copyright (c) 2021, Farbod Farshidian. All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

 * Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

 * Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

 * Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
******************************************************************************/

#pragma once

#include <robot_state_publisher/robot_state_publisher.h>
#include <ros/node_handle.h>
#include <tf/transform_broadcaster.h>

#include <ocs2_centroidal_model/CentroidalModelInfo.h>
#include <ocs2_core/Types.h>
#include <humanoid_interface/common/Types.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematics.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorSpatialKinematics.h>
#include <ocs2_ros_interfaces/mrt/DummyObserver.h>
#include <ocs2_ros_interfaces/visualization/VisualizationColors.h>

#include "humanoid_interface/common/ModelSettings.h"
#include <urdf/model.h>
#include <kuavo_msgs/lejuClawCommand.h>
#include <kuavo_msgs/SG100HandState.h>
#include <sensor_msgs/JointState.h>
#include <mutex>


namespace ocs2
{
  namespace humanoid
  {

    class HumanoidVisualizer : public DummyObserver
    {
    public:
      /** Hand type definition */
      enum HandType {
        HAND_NONE = 0,      // 无灵巧手
        HAND_QIANGNAO = 1,  // 强脑灵巧手
        HAND_LINKER_L6 = 2, // Linker L6灵巧手
        HAND_LINKER_O6 = 3  // Linker O6灵巧手
      };

      /** Visualization settings (publicly available) */
      std::string frameId_ = "odom";             // Frame name all messages are published in
      scalar_t footMarkerDiameter_ = 0.03;       // Size of the spheres at the feet
      scalar_t footAlphaWhenLifted_ = 0.3;       // Alpha value when a foot is lifted.
      scalar_t forceScale_ = 1000.0;             // Vector scale in N/m
      scalar_t velScale_ = 5.0;                  // Vector scale in m/s
      scalar_t copMarkerDiameter_ = 0.03;        // Size of the sphere at the center of pressure
      scalar_t supportPolygonLineWidth_ = 0.005; // LineThickness for the support polygon
      scalar_t trajectoryLineWidth_ = 0.01;      // LineThickness for trajectories
      std::vector<Color> feetColorMap_ = {Color::blue, Color::orange, Color::green, Color::red,
                                          Color::blue, Color::orange, Color::green, Color::red}; // Colors for markers per feet
      std::vector<Color> handColorMap_ = {Color::red, Color::blue};  // Colors for markers per hand
      /**
       *
       * @param pinocchioInterface
       * @param n
       * @param maxUpdateFrequency : maximum publish frequency measured in MPC time.
       */
      HumanoidVisualizer(PinocchioInterface pinocchioInterface, CentroidalModelInfo centroidalModelInfo,
                         const PinocchioEndEffectorKinematics &endEffectorKinematics,
                         const PinocchioEndEffectorSpatialKinematics &endEffectorSpatialKinematics,
                         ros::NodeHandle &nodeHandle, std::string fileName, 
                         scalar_t maxUpdateFrequency = 100.0);

      ~HumanoidVisualizer() override = default;

      void update(const SystemObservation &observation, const PrimalSolution &primalSolution, const CommandData &command) override;

      void launchVisualizerNode(ros::NodeHandle &nodeHandle);

      void publishTrajectory(const std::vector<SystemObservation> &system_observation_array, scalar_t speed = 1.0);

      void publishObservation(ros::Time timeStamp, const SystemObservation &observation);

      void publishDesiredTrajectory(ros::Time timeStamp, const TargetTrajectories &targetTrajectories);

      void publishOptimizedStateTrajectory(ros::Time timeStamp, const scalar_array_t &mpcTimeTrajectory,
                                           const vector_array_t &mpcStateTrajectory, const ModeSchedule &modeSchedule);
      
      void publishArmEeStateTrajectory(const vector_t& EeState);

      void publishPlanedFootPositions(const feet_array_t<vector3_t> &footPositions);

      void updateHeadJointPositions(const vector_t &positions);
      
      // qiangnao手专用关节更新接口，输入12维控制量（范围0~100，左右手各6个）
      void updateHandJointPositions(const vector_t &positions);

      // Linker L6手专用关节更新接口，输入12维控制量（范围0~255，左右手各6个）
      void updateLinkerL6HandJointPositions(const vector_t &positions);
      // Linker O6手专用关节更新接口，输入12维控制量（范围0~100，左右手各6个）
      void updateLinkerO6HandJointPositions(const vector_t &positions);

      void updateClawJointPositions(const vector_t &positions);


      void updateSimplifiedArmPositions(const vector_t &positions);
      
      bool getJointLimits(const std::string &joint_name, std::pair<double, double> &limits) const;

      urdf::Model getURDFmodel(urdf::Model &model) const
      {
        return urdfModel_;
      }
    private:
      HumanoidVisualizer(const HumanoidVisualizer &) = delete;
      void updateDexhandJointPositions();
      void updateHeimanJointPositions();
      void publishJointTransforms(ros::Time timeStamp, const vector_t &jointAngles) const;
      void publishBaseTransform(ros::Time timeStamp, const vector_t &basePose);
      void publishCartesianMarkers(ros::Time timeStamp, const contact_flag_t &contactFlags, const std::vector<vector3_t> &feetPositions,
                                   const std::vector<vector3_t> &feetForces) const;

      PinocchioInterface pinocchioInterface_;
      const CentroidalModelInfo centroidalModelInfo_;
      std::unique_ptr<PinocchioEndEffectorKinematics> endEffectorKinematicsPtr_;
      std::unique_ptr<PinocchioEndEffectorSpatialKinematics> endEffectorSpatialKinematicsPtr_;

      tf::TransformBroadcaster tfBroadcaster_;
      std::unique_ptr<robot_state_publisher::RobotStatePublisher> robotStatePublisherPtr_;
      bool competitionJointTfFromFeedback_ = false;
      ros::Subscriber competitionJointStatesSub_;

      ros::Publisher costDesiredBasePositionPublisher_;
      std::vector<ros::Publisher> costDesiredFeetPositionPublishers_;

      ros::Publisher stateOptimizedPublisher_;
      ros::Subscriber planedFootPositionsSubscriber_;
      ros::Publisher planedFootPositionsPublisher_;

      ros::Publisher currentStatePublisher_;
      std::vector<std::string> head_joint_names_;
      bool updateHeadJointPositions_ = false;
      std::vector<double> head_joint_positions_;
      std::vector<double> simplifiedJointPositions_;

      // 灵巧手相关成员
      HandType handType_ = HAND_NONE;
      std::vector<std::string> dexhand_joint_names_;
      bool updateDexhandJointPositions_ = false;
      std::vector<double> dexhand_joint_positions_;
      std::vector<std::string> linker_hand_joint_names_;
      std::vector<double> linker_hand_joint_positions_;
      // heiman (黑漫 SG100) 专用关节与状态（关节名表/注入副本）
      std::vector<std::string> heiman_joint_names_;
      std::vector<double> heiman_joint_positions_;


      bool updateClawJointPositions_ = false;
      std::vector<double> claw_joint_positions_ = {0.0, 0.0};
      ros::Subscriber clawCmdSubscriber_;
      void lejuClawCmdCallback(const kuavo_msgs::lejuClawCommand::ConstPtr &msg);

      // 灵巧手状态订阅者
      ros::Subscriber dexhandStateSub_;
      ros::Subscriber linkerLeftHandStateSub_;
      ros::Subscriber linkerRightHandStateSub_;
      ros::Subscriber heimanStateSubscriber_;

      // 灵巧手回调函数
      void dexhandStateCallback(const sensor_msgs::JointState::ConstPtr &msg);
      void linkerLeftHandStateCallback(const sensor_msgs::JointState::ConstPtr &msg);
      void linkerRightHandStateCallback(const sensor_msgs::JointState::ConstPtr &msg);
      void linkerO6HandStateCallback(const sensor_msgs::JointState::ConstPtr &msg);
      void heimanStateCallback(const kuavo_msgs::SG100HandState::ConstPtr &msg);

      // 灵巧手关节位置存储
      vector_t dexhandJointPositions_ = vector_t::Zero(12);      // qiangnao手
      vector_t linkerL6HandJointPositions_ = vector_t::Zero(12); // Linker L6手
      vector_t linkerO6HandJointPositions_ = vector_t::Zero(12); // Linker O6手
      vector_t heimanHandJointPositions_ = vector_t::Zero(22);   // heiman 手 (SG100, 左右各 11 维)，受 dexhand_mutex_ 保护
      bool updateHeimanHand_ = false;
      std::mutex dexhand_mutex_; // 保护上述灵巧手关节位置变量的互斥锁


      scalar_t lastTime_;
      scalar_t minPublishTimeDifference_;

      ModelSettings visualModeSettings_;

      ros::Publisher eePosePub_;
      ros::Publisher lejuClawStatePub_;
      urdf::Model urdfModel_;

      // 是否为真机环境。真机下由 hardware_node 发布真实的 /leju_claw_state，
      // visualizer 不再补发假 state，避免与真实反馈冲突（仿真/回放路径仍补发以供 bag 录制）。
      bool isReal_ = false;

    };

  } // namespace humanoid
} // namespace ocs2
