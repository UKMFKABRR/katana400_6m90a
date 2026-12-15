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

#include <cmath>

#include <katana/katana_gripper_grasp_controller.h>

namespace katana
{

KatanaGripperGraspController::KatanaGripperGraspController(rclcpp::Node::SharedPtr node,
                                                           std::shared_ptr<AbstractKatana> katana,
                                                           rclcpp::CallbackGroup::SharedPtr group) :
  katana_(katana)
{
  goal_threshold_ = node->declare_parameter<double>("goal_threshold", 0.01);

  using std::placeholders::_1;
  using std::placeholders::_2;
  query_srv_ = node->create_service<QueryTrajectoryState>(
      "gripper_grasp_status", std::bind(&KatanaGripperGraspController::serviceCallback, this, _1, _2),
      rmw_qos_profile_services_default, group);
  RCLCPP_INFO(logger(), "katana gripper grasp query service started on gripper_grasp_status");

  action_server_ = std::make_unique<GCAS>(
      node, "gripper_grasp_posture_controller",
      [this](const std::shared_ptr<GCAS::GoalHandle> gh, GCAS::PreemptFn preempt) { executeCB(gh, preempt); },
      group);
  RCLCPP_INFO(logger(), "katana gripper grasp hand posture action server started on gripper_grasp_posture_controller");
}

KatanaGripperGraspController::~KatanaGripperGraspController()
{
}

void KatanaGripperGraspController::executeCB(const std::shared_ptr<GCAS::GoalHandle> goal_handle,
                                             GCAS::PreemptFn isPreemptRequested)
{
  const auto goal = goal_handle->get_goal();
  RCLCPP_INFO(logger(), "Moving gripper to position: %f", goal->command.position);
  bool moveJointSuccess = katana_->moveJoint(GRIPPER_INDEX, goal->command.position);

  // wait for gripper to open/close (the KNI gives no "gripper done" signal)
  const double end = nowSec() + GRIPPER_OPENING_CLOSING_DURATION;
  while (nowSec() < end)
  {
    if (isPreemptRequested())
    {
      GCAS::finishPreempted(goal_handle);
      return;
    }
    sleepSec(0.05);
  }

  auto result = std::make_shared<GripperCommand::Result>();
  result->position = katana_->getMotorAngles()[GRIPPER_INDEX];
  result->reached_goal = false;
  result->stalled = false;

  if (moveJointSuccess && std::fabs(result->position - goal->command.position) < goal_threshold_)
  {
    RCLCPP_INFO(logger(), "Gripper goal reached");
    result->reached_goal = true;
    goal_handle->succeed(result);
  }
  else if (moveJointSuccess && std::fabs(result->position - goal->command.position) > goal_threshold_)
  {
    RCLCPP_INFO(logger(), "Gripper stalled.");
    result->stalled = true;
    goal_handle->succeed(result);
  }
  else
  {
    RCLCPP_WARN(logger(), "Goal position (%f) outside gripper range. Or some other stuff happened.", goal->command.position);
    goal_handle->abort(result);
  }
}

void KatanaGripperGraspController::serviceCallback(const std::shared_ptr<QueryTrajectoryState::Request>,
                                                   std::shared_ptr<QueryTrajectoryState::Response> response)
{
  response->position.resize(1);
  response->position[0] = katana_->getMotorAngles()[GRIPPER_INDEX];
  response->success = true;
}

}
