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

#include "katana/joint_movement_action_controller.h"
#include <fstream>
#include <iostream>
#include <cstdio>

namespace katana
{

JointMovementActionController::JointMovementActionController(rclcpp::Node::SharedPtr node,
                                                           std::shared_ptr<AbstractKatana> katana,
                                                           rclcpp::CallbackGroup::SharedPtr group) :
  katana_(katana)
{
  joints_ = katana_->getJointNames();
  gripper_joints_ = katana_->getGripperJointNames();
  action_server_ = std::make_unique<JMAS>(
      node, "katana_arm_controller/joint_movement_action",
      [this](const std::shared_ptr<JMAS::GoalHandle> gh, JMAS::PreemptFn preempt) { executeCB(gh, preempt); },
      group);
}

JointMovementActionController::~JointMovementActionController()
{
}

/**
 * Checks if all joints in the joint goal match a among joints of the katana
 */
bool JointMovementActionController::suitableJointGoal(const std::vector<std::string> &jointGoalNames)
{
  for (size_t i = 0; i < jointGoalNames.size(); i++)
  {
    bool exists = false;

    for (size_t j = 0; j < joints_.size(); j++)
    {
      if (jointGoalNames[i] == joints_[j])
        exists = true;
    }

    for (size_t k = 0; k < gripper_joints_.size(); k++)
    {
      if (jointGoalNames[i] == gripper_joints_[k])
        exists = true;
    }
    if (!exists)
    {
      RCLCPP_ERROR(logger(), "joint name %s is not one of our controlled joints", jointGoalNames[i].c_str());
      return false;
    }
  }

  return true;
}

sensor_msgs::msg::JointState JointMovementActionController::adjustJointGoalPositionsToMotorLimits(
                                                                                             const sensor_msgs::msg::JointState &jointGoal)
{
  sensor_msgs::msg::JointState adjustedJointGoal;

  adjustedJointGoal.name = jointGoal.name;
  adjustedJointGoal.position = jointGoal.position;

  for (size_t i = 0; i < jointGoal.name.size(); i++)
  {
    RCLCPP_DEBUG(logger(), "%s - min: %f - max: %f - curr: % f - req: %f", jointGoal.name[i].c_str(), katana_->getMotorLimitMin(jointGoal.name[i]), katana_->getMotorLimitMax(jointGoal.name[i]), katana_->getMotorAngles()[katana_->getJointIndex(jointGoal.name[i])], jointGoal.position[i]);
  }

  for (size_t i = 0; i < jointGoal.name.size(); i++)
  {

    if (jointGoal.position[i] < katana_->getMotorLimitMin(jointGoal.name[i]))
    {
      adjustedJointGoal.position[i] = katana_->getMotorLimitMin(jointGoal.name[i]);

      RCLCPP_INFO(logger(), "%s - requested JointGoalPosition: %f exceeded MotorLimit: %f  - adjusted JointGoalPosition to MotorLimit", jointGoal.name[i].c_str(), jointGoal.position[i], katana_->getMotorLimitMin(jointGoal.name[i]));
    }

    if (jointGoal.position[i] > katana_->getMotorLimitMax(jointGoal.name[i]))
    {
      adjustedJointGoal.position[i] = katana_->getMotorLimitMax(jointGoal.name[i]);
      RCLCPP_INFO(logger(), "%s - requested JointGoalPosition: %f exceeded MotorLimit: %f  - adjusted JointGoalPosition to MotorLimit", jointGoal.name[i].c_str(), jointGoal.position[i], katana_->getMotorLimitMax(jointGoal.name[i]));
    }
  }

  return adjustedJointGoal;
}

void JointMovementActionController::executeCB(const std::shared_ptr<JMAS::GoalHandle> goal_handle,
                                              JMAS::PreemptFn isPreemptRequested)
{
  const auto goal = goal_handle->get_goal();
  auto result = std::make_shared<JointMovement::Result>();

  // note: the SimpleActionServer guarantees that we enter this function only when
  // there is no other active goal. in other words, only one instance of executeCB()
  // is ever running at the same time.

  if (!suitableJointGoal(goal->joint_goal.name))
  {
    RCLCPP_ERROR(logger(), "Joints on incoming goal don't match our joints/gripper_joints");

    for (size_t i = 0; i < goal->joint_goal.name.size(); i++)
    {
      RCLCPP_INFO(logger(), "  incoming joint %d: %s", (int)i, goal->joint_goal.name[i].c_str());
    }

    for (size_t i = 0; i < joints_.size(); i++)
    {
      RCLCPP_INFO(logger(), "  our joint      %d: %s", (int)i, joints_[i].c_str());
    }

    for (size_t i = 0; i < gripper_joints_.size(); i++)
    {
      RCLCPP_INFO(logger(), "  our gripper_joint      %d: %s", (int)i, gripper_joints_[i].c_str());
    }
    goal_handle->abort(result);
    return;
  }

  if (isPreemptRequested())
  {
    RCLCPP_WARN(logger(), "New action goal already seems to have been cancelled!");
    JMAS::finishPreempted(goal_handle, result);
    return;
  }

  // adjust all goal positions to match the given motor limits
  sensor_msgs::msg::JointState adjustedJointGoal = adjustJointGoalPositionsToMotorLimits(goal->joint_goal);

  RCLCPP_INFO(logger(), "Sending movement to Katana arm...");

  for (size_t i = 0; i < adjustedJointGoal.name.size(); i++)
  {
    if (!katana_->moveJoint(katana_->getJointIndex(adjustedJointGoal.name[i]), adjustedJointGoal.position[i]))
    {
      RCLCPP_ERROR(logger(), "Problem while transferring movement to Katana arm. Aborting...");
      goal_handle->abort(result);
      return;
    }
  }

  rclcpp::WallRate goalWait(10.0);

  while (true)
  {
    // always have to call this before calling someMotorCrashed() or allJointsReady()
    katana_->refreshMotorStatus();

    if (katana_->someMotorCrashed())
    {
      RCLCPP_ERROR(logger(), "Some motor has crashed! Aborting...");
      goal_handle->abort(result);
      return;
    }

    if (katana_->allJointsReady())
    {
      RCLCPP_INFO(logger(), "...movement successfully executed.");
      goal_handle->succeed(result);
      return;
    }

    if (isPreemptRequested())
    {
      RCLCPP_WARN(logger(), "Goal canceled by client while waiting for movement to finish, aborting!");
      JMAS::finishPreempted(goal_handle, result);
      return;
    }

    goalWait.sleep();
  }
}

}

