#!/usr/bin/env python3
"""Generate a private MuJoCo translation unit; never edit the shared source.

Exact anchors deliberately fail on upstream lifecycle changes requiring review.
The private ROS actuator adapter restores the joint-side position servo.
Shared sources, model assets and hardware executables remain untouched.
"""
import pathlib
import sys


def prepare(source):
    changes = [
        ("  ros::Publisher pubOdom;",
         "  ros::Publisher pubOdom;\n  ros::Publisher pubPickupTargetPose;"),
        ("""    for (int i = 0; i < m->nq; i++)
    {
      d->qpos[i] = qpos_init[i];
    }""",
         """    for (int i = 0; i < m->nq; i++)
    {
      d->qpos[i] = qpos_init[i];
    }
    {
      const int pickup_jid = mj_name2id(m, mjOBJ_JOINT, "pickup_target_joint");
      if (pickup_jid >= 0) {
        const int adr = m->jnt_qposadr[pickup_jid];
        for (int k = 0; k < 7 && adr + k < m->nq; ++k) d->qpos[adr + k] = m->qpos0[adr + k];
      }
    }"""),
        ('  pubOdom = g_nh_ptr->advertise<nav_msgs::Odometry>("/odom", 10);',
         '  pubOdom = g_nh_ptr->advertise<nav_msgs::Odometry>("/odom", 10);\n'
         '  pubPickupTargetPose = g_nh_ptr->advertise<geometry_msgs::PoseStamped>("/mujoco/pickup_target_pose", 10);'),
        ('    pubOdom.publish(bodyOdom);         // 发布到/odom',
         """    pubOdom.publish(bodyOdom);         // 发布到/odom
    {
      const int target_body_id = mj_name2id(m, mjOBJ_BODY, "pickup_target");
      if (target_body_id >= 0 && pubPickupTargetPose.getNumSubscribers() > 0) {
        geometry_msgs::PoseStamped target_pose;
        target_pose.header.stamp = sim_time;
        target_pose.header.frame_id = "odom";
        target_pose.pose.position.x = d->xpos[3 * target_body_id + 0];
        target_pose.pose.position.y = d->xpos[3 * target_body_id + 1];
        target_pose.pose.position.z = d->xpos[3 * target_body_id + 2];
        target_pose.pose.orientation.w = d->xquat[4 * target_body_id + 0];
        target_pose.pose.orientation.x = d->xquat[4 * target_body_id + 1];
        target_pose.pose.orientation.y = d->xquat[4 * target_body_id + 2];
        target_pose.pose.orientation.z = d->xquat[4 * target_body_id + 3];
        pubPickupTargetPose.publish(target_pose);
      }
    }"""),
        ('  ros::Subscriber jointCmdSub = g_nh_ptr->subscribe("/joint_cmd", 10, jointCmdCallback);',
         """  ros::Subscriber jointCmdSub = g_nh_ptr->subscribe("/joint_cmd", 1, jointCmdCallback, ros::TransportHints().tcpNoDelay());
  ros::Subscriber absoluteStopSub = g_nh_ptr->subscribe<std_msgs::Bool>(
      "/stop_robot", 1, [sim](const std_msgs::Bool::ConstPtr& stop) {
        if (stop->data && sim) {
          std::unique_lock<std::recursive_mutex> lock(sim->mtx);
          sim->run = false;
          ROS_ERROR("[AbsoluteSimulation] stop_robot: physics paused; explicit restart required");
        }
      });"""),
        ('#include "joint_address.hpp"', '#include "joint_address.hpp"\n#include "wheel_arm_abs_vel/SimulationServo.h"\n#include <geometry_msgs/PoseStamped.h>'),
        ('  std::vector<double> joint_tau_cmd;', '  std::vector<double> joint_tau_cmd;\n  AbsoluteSimulationServo absolute_servo;'),
        ('  // controlCommands.push(tau);', '  if (!absolute_servo.encode(*msg, tau)) { ROS_ERROR_THROTTLE(1.0, "Invalid absolute simulation servo command"); return; }\n  // controlCommands.push(tau);'),
        ('  InitRobotState(d);\n  sim->Load(m, d, filename);',
         """  InitRobotState(d);
  std::vector<int> absolute_actuators;
  for (const auto* group : {&LegJointsAddr, &LArmJointsAddr, &RArmJointsAddr, &HeadJointsAddr})
    for (int a : group->ctrladr()) absolute_actuators.push_back(a);
  { std::lock_guard<std::mutex> lock(queueMutex);
    absolute_servo.configure(m, d, *g_nh_ptr, absolute_actuators); }
  sim->Load(m, d, filename);"""),
        ('#include <chrono>', '#include <chrono>\nvoid absolute_stop_callbacks();'),
        ("    MujocoLcm mujocolcm;\n    mujocolcm.startLCMThread();",
         "    // ROS-only absolute simulation: no unused LCM receive worker."),
        ("  mj_deleteData(d);\n  mj_deleteModel(m);",
         "  // Model/data remain live until rendering and all workers finish."),
        ("  signal(SIGINT, signalHandler);",
         "  signal(SIGINT, signalHandler);\n  signal(SIGTERM, signalHandler);"),
        ("""    if (signum == SIGINT) // 捕获Ctrl+C信号
    {
      sim->exitrequest.store(1);
      if(g_dexhand_node) {
        g_dexhand_node->stop();
      }
\x20\x20\x20\x20\x20\x20
      std::cout << "Ctrl+C pressed, exit request sent." << std::endl;
    }""",
         """    // No joins, ROS calls, allocation or stream I/O in a signal handler.
    if (signum == SIGINT || signum == SIGTERM)
      sim->exitrequest.store(1);"""),
        ("  physicsthreadhandle.join();\n\n  return 0;",
         """  physicsthreadhandle.join();
  signal(SIGINT, SIG_IGN);
  signal(SIGTERM, SIG_IGN);
  absolute_stop_callbacks();
  if (g_dexhand_node) g_dexhand_node->stop();
  // Own process: stop callback workers before freeing model-backed resources.
  ros::shutdown();
  sim.reset();
  mj_deleteData(d); d = nullptr;
  mj_deleteModel(m); m = nullptr;
  std::cout << "[AbsoluteSimulation] workers joined, resources released" << std::endl;
  return 0;"""),
    ]
    if "std::atomic<bool> simulation_exit_requested" in source:
        # TEST already delivers terminal stop and drains the physics subscribers.
        # Move only the final model deletion behind the render-thread join.
        changes = [pair for pair in changes if pair[0] not in (
            '  ros::Subscriber jointCmdSub = g_nh_ptr->subscribe("/joint_cmd", 10, jointCmdCallback);',
            "  mj_deleteData(d);\n  mj_deleteModel(m);") and
            not pair[0].startswith("    if (signum == SIGINT)")]
        legacy_join = "  physicsthreadhandle.join();\n\n  return 0;"
        finish = next(new for old, new in changes if old == legacy_join)
        changes = [(old, new) for old, new in changes if old != legacy_join]
        changes.extend([
            ('  ros::Subscriber jointCmdSub = g_nh_ptr->subscribe("/joint_cmd", 10, jointCmdCallback);',
             '  ros::Subscriber jointCmdSub = g_nh_ptr->subscribe("/joint_cmd", 1, jointCmdCallback, ros::TransportHints().tcpNoDelay());'),
            ('  ros::Subscriber cmdVelSub = g_nh_ptr->subscribe("/move_base/base_cmd_vel", 10, cmdVelCallback);',
             '  ros::Subscriber cmdVelSub = g_nh_ptr->subscribe("/move_base/base_cmd_vel", 1, cmdVelCallback, ros::TransportHints().tcpNoDelay());'),
            ("if (signum == SIGINT) // 捕获Ctrl+C信号", "if (signum == SIGINT || signum == SIGTERM)"),
            ("""  g_dexhand_node.reset();
  {
    std::unique_lock<std::recursive_mutex> lock(sim->mtx);
    mj_deleteData(d);
    mj_deleteModel(m);
    d = nullptr;
    m = nullptr;
  }""", "  // Render thread owns final dexhand, model and data cleanup."),
            ("""  physicsthreadhandle.join();
  // Destroy the window on its render thread before GLFW atexit termination.
  // The process-global unique_ptr otherwise outlives GLFW thread-local state.
  sim.reset();

  return 0;""", finish),
        ])
    for old, new in changes:
        if source.count(old) != 1:
            raise ValueError("MuJoCo lifecycle anchor changed; review required: " + old[:80])
        source = source.replace(old, new)
    return source


if __name__ == "__main__":
    pathlib.Path(sys.argv[2]).write_text(prepare(pathlib.Path(sys.argv[1]).read_text()))
