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

#ifndef KATANA_GRIPPER_GRASP_CONTROLLER_H_
#define KATANA_GRIPPER_GRASP_CONTROLLER_H_

#include <control_msgs/action/gripper_command.hpp>
#include <control_msgs/srv/query_trajectory_state.hpp>

#include <katana/AbstractKatana.h>
#include <katana/single_goal_action_server.h>

namespace katana
{

/// Action server "gripper_grasp_posture_controller" (control_msgs/action/GripperCommand)
/// and service "gripper_grasp_status" (control_msgs/srv/QueryTrajectoryState).
class KatanaGripperGraspController
{
  using GripperCommand = control_msgs::action::GripperCommand;
  using QueryTrajectoryState = control_msgs::srv::QueryTrajectoryState;
  using GCAS = SingleGoalActionServer<GripperCommand>;

public:
  KatanaGripperGraspController(rclcpp::Node::SharedPtr node, std::shared_ptr<AbstractKatana> katana,
                               rclcpp::CallbackGroup::SharedPtr group);
  virtual ~KatanaGripperGraspController();

private:
  //! Action server for the grasp posture action
  std::unique_ptr<GCAS> action_server_;

  //! Server for the posture query service
  rclcpp::Service<QueryTrajectoryState>::SharedPtr query_srv_;

  std::shared_ptr<AbstractKatana> katana_;

  //! A difference in desired goal angle and actual goal angle above this value indicates that the goal was not reached
  double goal_threshold_;

  void executeCB(const std::shared_ptr<GCAS::GoalHandle> goal_handle, GCAS::PreemptFn isPreemptRequested);

  void serviceCallback(const std::shared_ptr<QueryTrajectoryState::Request> request,
                       std::shared_ptr<QueryTrajectoryState::Response> response);
};

}

#endif /* KATANA_GRIPPER_GRASP_CONTROLLER_H_ */
