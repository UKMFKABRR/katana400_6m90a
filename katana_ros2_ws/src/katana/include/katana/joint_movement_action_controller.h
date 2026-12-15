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

#ifndef JOINT_MOVEMENT_ACTION_CONTROLLER_H__
#define JOINT_MOVEMENT_ACTION_CONTROLLER_H__

#include <vector>

#include <sensor_msgs/msg/joint_state.hpp>
#include <katana_msgs/action/joint_movement.hpp>

#include <katana/AbstractKatana.h>
#include <katana/single_goal_action_server.h>

namespace katana
{

/// Action server "katana_arm_controller/joint_movement_action" (katana_msgs/action/JointMovement):
/// moves the named joints (and/or the gripper) to absolute positions.
class JointMovementActionController
{
  using JointMovement = katana_msgs::action::JointMovement;
  using JMAS = SingleGoalActionServer<JointMovement>;

public:
  JointMovementActionController(rclcpp::Node::SharedPtr node, std::shared_ptr<AbstractKatana> katana,
                                rclcpp::CallbackGroup::SharedPtr group);
  virtual ~JointMovementActionController();

private:
  std::vector<std::string> joints_; // controlled joints, same order as expected by the KNI (index 0 = first motor, ...)
  std::vector<std::string> gripper_joints_;
  std::shared_ptr<AbstractKatana> katana_;

  void executeCB(const std::shared_ptr<JMAS::GoalHandle> goal_handle, JMAS::PreemptFn isPreemptRequested);
  std::unique_ptr<JMAS> action_server_;

  bool suitableJointGoal(const std::vector<std::string>& jointGoalNames);
  sensor_msgs::msg::JointState adjustJointGoalPositionsToMotorLimits(const sensor_msgs::msg::JointState &jointGoal);
};

}

#endif /* JOINT_MOVEMENT_ACTION_CONTROLLER_H_ */
