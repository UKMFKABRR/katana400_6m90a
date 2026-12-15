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

#ifndef JOINT_TRAJECTORY_ACTION_CONTROLLER_H_
#define JOINT_TRAJECTORY_ACTION_CONTROLLER_H_

#include <vector>

#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <control_msgs/srv/query_trajectory_state.hpp>
#include <control_msgs/msg/joint_trajectory_controller_state.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>

#include <katana/AbstractKatana.h>
#include <katana/SpecifiedTrajectory.h>
#include <katana/spline_functions.h>
#include <katana/single_goal_action_server.h>

namespace katana
{

/**
 * Action server "katana_arm_controller/follow_joint_trajectory"
 * (control_msgs/action/FollowJointTrajectory, the interface MoveIt 2 uses),
 * plus "katana_arm_controller/state" and "katana_arm_controller/query_state".
 *
 * ROS 2 port note: the PR2-style "joint_trajectory_action" and the untested
 * "command" topic of the ROS 1 driver were dropped.
 */
class JointTrajectoryActionController
{
  using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
  using FJTAS = SingleGoalActionServer<FollowJointTrajectory>;
  using QueryTrajectoryState = control_msgs::srv::QueryTrajectoryState;

public:
  JointTrajectoryActionController(rclcpp::Node::SharedPtr node, std::shared_ptr<AbstractKatana> katana,
                                  rclcpp::CallbackGroup::SharedPtr group);
  virtual ~JointTrajectoryActionController();

  void reset_trajectory_and_stop();
  void update();

private:
  // additional FollowJointTrajectory::Result error code
  enum { PREEMPT_REQUESTED = -1000 };

  rclcpp::Node::SharedPtr node_;

  // robot and joint state
  std::vector<std::string> joints_; // controlled joints, same order as expected by the KNI (index 0 = first motor, ...)
  std::shared_ptr<AbstractKatana> katana_;

  // parameters
  double stopped_velocity_tolerance_;
  std::vector<double> goal_constraints_;

  // "query_state" service
  void queryStateService(const std::shared_ptr<QueryTrajectoryState::Request> req,
                         std::shared_ptr<QueryTrajectoryState::Response> resp);
  rclcpp::Service<QueryTrajectoryState>::SharedPtr serve_query_state_;

  // publisher to "state" topic
  rclcpp::Publisher<control_msgs::msg::JointTrajectoryControllerState>::SharedPtr controller_state_publisher_;

  // action server
  std::unique_ptr<FJTAS> action_server_follow_;
  void executeCBFollow(const std::shared_ptr<FJTAS::GoalHandle> goal_handle, FJTAS::PreemptFn isPreemptRequested);
  int executeCommon(const trajectory_msgs::msg::JointTrajectory &trajectory, std::function<bool ()> isPreemptRequested);

  std::shared_ptr<SpecifiedTrajectory> current_trajectory_;

  std::shared_ptr<SpecifiedTrajectory> calculateTrajectory(const trajectory_msgs::msg::JointTrajectory &msg);

  std::vector<int> makeJointsLookup(const trajectory_msgs::msg::JointTrajectory &msg);

  bool validTrajectory(const SpecifiedTrajectory &traj);

  bool goalReached();

  bool allJointsStopped();
};
}

#endif /* JOINT_TRAJECTORY_ACTION_CONTROLLER_H_ */
