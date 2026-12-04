/******************************************************************************
Copyright (c) 2020, Farbod Farshidian. All rights reserved.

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

#include "ocs2_ros_interfaces/mrt/MRT_ROS_Interface.h"

#include <ocs2_core/control/FeedforwardController.h>
#include <ocs2_core/control/LinearController.h>

namespace ocs2 {

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
MRT_ROS_Interface::MRT_ROS_Interface(std::string topicPrefix, ros::TransportHints mrtTransportHints)
    : topicPrefix_(std::move(topicPrefix)), mrtTransportHints_(mrtTransportHints) {
// Start thread for publishing
#ifdef PUBLISH_THREAD
  // Close old thread if it is already running
  shutdownPublisher();
  terminateThread_ = false;
  readyToPublish_ = false;
  publisherWorker_ = std::thread(&MRT_ROS_Interface::publisherWorkerThread, this);
#endif
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
MRT_ROS_Interface::~MRT_ROS_Interface() {
  shutdownNodes();
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void MRT_ROS_Interface::resetMpcNode(const TargetTrajectories& initTargetTrajectories) {
  auto initCopy = initTargetTrajectories;
  uint64_t generation = 0;
  {
    // 先记下这一次重置。回调线程可能在服务返回前就收到策略，不能靠计数瞬间变成 0 来判断。
    std::lock_guard<std::mutex> lock(policyCountMutex_);
    generation = ++resetRequestedGeneration_;
  }
  std::thread([this, initCopy, generation]() mutable {
    this->reset();

    ocs2_msgs::reset resetSrv;
    resetSrv.request.reset = static_cast<uint8_t>(true);
    resetSrv.request.targetTrajectories = ros_msg_conversions::createTargetTrajectoriesMsg(initCopy);

    while (!mpcResetServiceClient_.waitForExistence(ros::Duration(5.0)) && ::ros::ok() && ::ros::master::check()) {
      ROS_ERROR_STREAM("Failed to call service to reset MPC, retrying...");
    }

    bool reset_done = false;
    for (int attempt = 1; attempt <= 3 && ::ros::ok(); ++attempt) {
      {
        std::lock_guard<std::mutex> lock(policyCountMutex_);
        if (generation != resetRequestedGeneration_)
          return;
      }
      if (attempt > 1)
        ROS_ERROR_STREAM("MPC reset service failed, retry " << attempt << "/3.");
      const bool called = mpcResetServiceClient_.call(resetSrv);
      reset_done = called && static_cast<bool>(resetSrv.response.done);
      if (reset_done)
        break;
      ROS_ERROR_STREAM("MPC reset service did not complete (call=" << (called ? "true" : "false")
                       << " done=" << (static_cast<bool>(resetSrv.response.done) ? "true" : "false") << ").");
    }
    {
      std::lock_guard<std::mutex> lock(policyCountMutex_);
      // 更新的重置已经发出时，这一轮不能再宣布完成，也不能清掉新一轮的计数。
      // 服务失败时不推进完成代号，后续策略不能代替重置成功。
      if (generation != resetRequestedGeneration_ || !reset_done)
      {
        if (generation == resetRequestedGeneration_ && !reset_done)
          ROS_ERROR_STREAM("MPC reset failed, this generation stays incomplete.");
        return;
      }
      policyReceiveCount_ = 0;
      policiesSinceReset_ = 0;
      resetCompletedGeneration_ = generation;
    }
    ROS_INFO_STREAM("MPC node has been reset.");
  }).detach();
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void MRT_ROS_Interface::pauseResumeMpcNode(bool pause) {
  std::thread([this, pause]() {
    pause_flag_ = pause;
    ocs2_msgs::pause_resume pauseResumeSrv;
    pauseResumeSrv.request.pause = static_cast<uint8_t>(pause);

    while (!mpcPauseResumeServiceClient_.waitForExistence(ros::Duration(5.0)) && ::ros::ok() && ::ros::master::check()) {
      ROS_ERROR_STREAM("Failed to call service to pause/resume MPC, retrying...");
    }

    mpcPauseResumeServiceClient_.call(pauseResumeSrv);
    if (pause) {
      ROS_INFO_STREAM("MPC node has been paused.");
    } else {
      ROS_INFO_STREAM("MPC node has been resumed.");
    }
    this->reset();
    std::lock_guard<std::mutex> lock(policyCountMutex_);
    policyReceiveCount_ = 0;
    policiesSinceReset_ = 0;
  }).detach();
}

size_t MRT_ROS_Interface::getPolicyReceiveCount() const {
  std::lock_guard<std::mutex> lock(policyCountMutex_);
  return policyReceiveCount_;
}

MRT_ROS_Interface::ResetObservation MRT_ROS_Interface::getResetObservation() const {
  std::lock_guard<std::mutex> lock(policyCountMutex_);
  ResetObservation observation;
  observation.requested = resetRequestedGeneration_;
  observation.completed = resetCompletedGeneration_;
  observation.policies_since_reset = policiesSinceReset_;
  return observation;
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void MRT_ROS_Interface::setCurrentObservation(const SystemObservation& currentObservation) {
#ifdef PUBLISH_THREAD
  std::unique_lock<std::mutex> lk(publisherMutex_);
#endif

  // create the message
  mpcObservationMsg_ = ros_msg_conversions::createObservationMsg(currentObservation);

  // publish the current observation
#ifdef PUBLISH_THREAD
  readyToPublish_ = true;
  lk.unlock();
  msgReady_.notify_one();
#else
  mpcObservationPublisher_.publish(mpcObservationMsg_);
#endif
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void MRT_ROS_Interface::setCurrentObservation_directPub(const SystemObservation& currentObservation, const double dtDesired) {
  static double lastPublishTime = currentObservation.time;
    // 限制发布频率
  if (currentObservation.time - lastPublishTime < dtDesired) {  // 自设周期
    return;
  }
  lastPublishTime = currentObservation.time;
  mpcObservationMsg_ = ros_msg_conversions::createObservationMsg(currentObservation);
  mpcObservationPublisher_.publish(mpcObservationMsg_);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void MRT_ROS_Interface::publisherWorkerThread() {
  while (!terminateThread_) {
    std::unique_lock<std::mutex> lk(publisherMutex_);

    msgReady_.wait(lk, [&] { return (readyToPublish_ || terminateThread_); });

    if (terminateThread_) {
      break;
    }

    mpcObservationMsgBuffer_ = std::move(mpcObservationMsg_);

    readyToPublish_ = false;

    lk.unlock();
    msgReady_.notify_one();

    mpcObservationPublisher_.publish(mpcObservationMsgBuffer_);
  }
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void MRT_ROS_Interface::readPolicyMsg(const ocs2_msgs::mpc_flattened_controller& msg, CommandData& commandData,
                                      PrimalSolution& primalSolution, PerformanceIndex& performanceIndices) {
  commandData.mpcInitObservation_ = ros_msg_conversions::readObservationMsg(msg.initObservation);
  commandData.mpcTargetTrajectories_ = ros_msg_conversions::readTargetTrajectoriesMsg(msg.planTargetTrajectories);
  performanceIndices = ros_msg_conversions::readPerformanceIndicesMsg(msg.performanceIndices);

  const size_t N = msg.timeTrajectory.size();
  if (N == 0) {
    throw std::runtime_error("[MRT_ROS_Interface::readPolicyMsg] controller message is empty!");
  }
  if (msg.stateTrajectory.size() != N && msg.inputTrajectory.size() != N) {
    throw std::runtime_error("[MRT_ROS_Interface::readPolicyMsg] state and input trajectories must have same length!");
  }
  if (msg.data.size() != N) {
    throw std::runtime_error("[MRT_ROS_Interface::readPolicyMsg] Data has the wrong length!");
  }

  primalSolution.clear();

  primalSolution.modeSchedule_ = ros_msg_conversions::readModeScheduleMsg(msg.modeSchedule);

  size_array_t stateDim(N);
  size_array_t inputDim(N);
  primalSolution.timeTrajectory_.reserve(N);
  primalSolution.stateTrajectory_.reserve(N);
  primalSolution.inputTrajectory_.reserve(N);
  for (size_t i = 0; i < N; i++) {
    stateDim[i] = msg.stateTrajectory[i].value.size();
    inputDim[i] = msg.inputTrajectory[i].value.size();
    primalSolution.timeTrajectory_.emplace_back(msg.timeTrajectory[i]);
    primalSolution.stateTrajectory_.emplace_back(
        Eigen::Map<const Eigen::VectorXf>(msg.stateTrajectory[i].value.data(), stateDim[i]).cast<scalar_t>());
    primalSolution.inputTrajectory_.emplace_back(
        Eigen::Map<const Eigen::VectorXf>(msg.inputTrajectory[i].value.data(), inputDim[i]).cast<scalar_t>());
  }

  primalSolution.postEventIndices_.reserve(msg.postEventIndices.size());
  for (auto ind : msg.postEventIndices) {
    primalSolution.postEventIndices_.emplace_back(static_cast<size_t>(ind));
  }

  std::vector<std::vector<float> const*> controllerDataPtrArray(N, nullptr);
  for (int i = 0; i < N; i++) {
    controllerDataPtrArray[i] = &(msg.data[i].data);
  }

  // instantiate the correct controller
  switch (msg.controllerType) {
    case ocs2_msgs::mpc_flattened_controller::CONTROLLER_FEEDFORWARD: {
      auto controller = FeedforwardController::unFlatten(primalSolution.timeTrajectory_, controllerDataPtrArray);
      primalSolution.controllerPtr_.reset(new FeedforwardController(std::move(controller)));
      break;
    }
    case ocs2_msgs::mpc_flattened_controller::CONTROLLER_LINEAR: {
      auto controller = LinearController::unFlatten(stateDim, inputDim, primalSolution.timeTrajectory_, controllerDataPtrArray);
      primalSolution.controllerPtr_.reset(new LinearController(std::move(controller)));
      break;
    }
    default:
      throw std::runtime_error("[MRT_ROS_Interface::readPolicyMsg] Unknown controllerType!");
  }
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void MRT_ROS_Interface::mpcPolicyCallback(const ocs2_msgs::mpc_flattened_controller::ConstPtr& msg) {
  if (pause_flag_)
  {
    ROS_INFO_STREAM("[MRT_ROS_Interface] MPC is paused, skipping policy callback");
    std::lock_guard<std::mutex> lock(policyCountMutex_);
    policyReceiveCount_ = 0;
    policiesSinceReset_ = 0;
    return;
  }
  // read new policy and command from msg
  auto commandPtr = std::make_unique<CommandData>();
  auto primalSolutionPtr = std::make_unique<PrimalSolution>();
  auto performanceIndicesPtr = std::make_unique<PerformanceIndex>();
  readPolicyMsg(*msg, *commandPtr, *primalSolutionPtr, *performanceIndicesPtr);

  this->moveToBuffer(std::move(commandPtr), std::move(primalSolutionPtr), std::move(performanceIndicesPtr));
  std::lock_guard<std::mutex> lock(policyCountMutex_);
  ++policyReceiveCount_;
  if (resetCompletedGeneration_ != 0 && resetCompletedGeneration_ == resetRequestedGeneration_)
    ++policiesSinceReset_;
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void MRT_ROS_Interface::shutdownNodes() {
#ifdef PUBLISH_THREAD
  ROS_INFO_STREAM("Shutting down workers ...");

  shutdownPublisher();

  ROS_INFO_STREAM("All workers are shut down.");
#endif

  // clean up callback queue
  mrtCallbackQueue_.clear();
  mpcPolicySubscriber_.shutdown();

  // shutdown publishers
  mpcObservationPublisher_.shutdown();
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void MRT_ROS_Interface::shutdownPublisher() {
  std::unique_lock<std::mutex> lk(publisherMutex_);
  terminateThread_ = true;
  lk.unlock();

  msgReady_.notify_all();

  if (publisherWorker_.joinable()) {
    publisherWorker_.join();
  }
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void MRT_ROS_Interface::spinMRT() {
  mrtCallbackQueue_.callOne();
};

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void MRT_ROS_Interface::launchNodes(ros::NodeHandle& nodeHandle) {
  this->reset();

  // display
  ROS_INFO_STREAM("MRT node is setting up ...");

  // observation publisher
  mpcObservationPublisher_ = nodeHandle.advertise<ocs2_msgs::mpc_observation>(topicPrefix_ + "_mpc_observation", 1);

  // policy subscriber
  auto ops = ros::SubscribeOptions::create<ocs2_msgs::mpc_flattened_controller>(
      topicPrefix_ + "_mpc_policy",                                                       // topic name
      1,                                                                                  // queue length
      boost::bind(&MRT_ROS_Interface::mpcPolicyCallback, this, boost::placeholders::_1),  // callback
      ros::VoidConstPtr(),                                                                // tracked object
      &mrtCallbackQueue_                                                                  // pointer to callback queue object
  );
  ops.transport_hints = mrtTransportHints_;
  mpcPolicySubscriber_ = nodeHandle.subscribe(ops);

  // MPC reset service client
  mpcResetServiceClient_ = nodeHandle.serviceClient<ocs2_msgs::reset>(topicPrefix_ + "_mpc_reset");

  // MPC pause/resume service client
  mpcPauseResumeServiceClient_ = nodeHandle.serviceClient<ocs2_msgs::pause_resume>(topicPrefix_ + "_mpc_pause_resume");

  // display
#ifdef PUBLISH_THREAD
  ROS_INFO_STREAM("Publishing MRT messages on a separate thread.");
#endif

  ROS_INFO_STREAM("MRT node is ready.");

  spinMRT();
}

}  // namespace ocs2
