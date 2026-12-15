/*
 * UOS-ROS packages - Robot Operating System code by the University of Osnabrück
 * Copyright (C) 2010  University of Osnabrück
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * Original ROS 1 author: Martin Günther <mguenthe@uos.de>
 * ROS 2 (Humble) port: 2026
 */

/*
 * katana node: provides all publishers/services/actions relating to the Katana arm.
 *
 *   publishes  joint_states                                     sensor_msgs/msg/JointState
 *              katana_arm_controller/state                      control_msgs/msg/JointTrajectoryControllerState
 *   actions    katana_arm_controller/joint_movement_action      katana_msgs/action/JointMovement
 *              katana_arm_controller/follow_joint_trajectory    control_msgs/action/FollowJointTrajectory
 *              gripper_grasp_posture_controller                 control_msgs/action/GripperCommand
 *   services   switch_motors_on, switch_motors_off, test_speed  std_srvs/srv/Empty
 *              katana_arm_controller/query_state, gripper_grasp_status   control_msgs/srv/QueryTrajectoryState
 */

#include <chrono>
#include <cstdlib>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include <katana/JointStatePublisher.h>
#include <katana/joint_trajectory_action_controller.h>
#include <katana/joint_movement_action_controller.h>
#include <katana/katana_gripper_grasp_controller.h>
#include <katana/AbstractKatana.h>
#include <katana/Katana.h>
#include <katana/SimulatedKatana.h>

using namespace katana;

static std::shared_ptr<AbstractKatana> createKatana(rclcpp::Node::SharedPtr node)
{
  const bool simulation = node->get_parameter("simulation").as_bool();
  if (simulation)
  {
    RCLCPP_INFO(logger(), "simulation:=true, no hardware is used");
    return std::make_shared<SimulatedKatana>(node);
  }

  const std::string katana_type = node->get_parameter("katana_type").as_string();
  if (katana_type.empty())
    throw std::runtime_error("Parameter katana_type was not set! (export KATANA_TYPE=katana_400_6m90G)");

  if (katana_type == "katana_400_6m90G" ||
      katana_type == "katana_400_6m180" || katana_type == "katana_450_6m90a" ||
      katana_type == "katana_450_6m90b")
    return std::make_shared<Katana>(node);

  throw std::runtime_error("Parameter katana_type was set to an unsupported value: " + katana_type +
      "; use one of katana_400_6m90G, katana_400_6m180, katana_450_6m90a, katana_450_6m90b"
      " (katana_300_6m180 is not supported by the ROS 2 port)");
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("katana");

  // parameters that were global in ROS 1
  const char* env_type = std::getenv("KATANA_TYPE");
  node->declare_parameter<std::string>("katana_type", env_type ? env_type : "");
  node->declare_parameter<std::string>("robot_description", "");
  node->declare_parameter<bool>("simulation", false);
  node->declare_parameter<std::vector<std::string>>("katana_joints", {
      "katana_motor1_pan_joint", "katana_motor2_lift_joint", "katana_motor3_lift_joint",
      "katana_motor4_lift_joint", "katana_motor5_wrist_roll_joint"});
  node->declare_parameter<std::vector<std::string>>("katana_gripper_joints", {
      "katana_r_finger_joint", "katana_l_finger_joint"});

  std::shared_ptr<AbstractKatana> katana;
  try
  {
    katana = createKatana(node);
  }
  catch (const std::exception &e)
  {
    RCLCPP_FATAL(logger(), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  // Action goals run in their own threads (see single_goal_action_server.h); services and
  // action bookkeeping may run in parallel with the 25 Hz encoder loop.
  auto action_group = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  auto loop_group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  JointStatePublisher jointStatePublisher(node, katana);
  JointMovementActionController jointMovementActionController(node, katana, action_group);
  JointTrajectoryActionController jointTrajectoryActionController(node, katana, action_group);
  KatanaGripperGraspController katanaGripperGraspController(node, katana, action_group);

  // same as the ROS 1 main loop: ros::Rate loop_rate(25)
  auto timer = node->create_wall_timer(std::chrono::milliseconds(40), [&]() {
    katana->refreshEncoders();
    jointStatePublisher.update();
    jointTrajectoryActionController.update();
  }, loop_group);

  RCLCPP_INFO(logger(), "katana node ready");
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
