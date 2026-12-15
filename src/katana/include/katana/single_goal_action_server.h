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

#ifndef KATANA_SINGLE_GOAL_ACTION_SERVER_H_
#define KATANA_SINGLE_GOAL_ACTION_SERVER_H_

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

namespace katana
{

/**
 * Gives an rclcpp_action server the behaviour of ROS 1's actionlib::SimpleActionServer,
 * which the original driver relied on:
 *  - only one goal executes at a time (each in its own thread, so it may block),
 *  - a new goal preempts the running one,
 *  - the execute function polls isPreemptRequested().
 */
template<typename ActionT>
class SingleGoalActionServer
{
public:
  using GoalHandle = rclcpp_action::ServerGoalHandle<ActionT>;
  using PreemptFn = std::function<bool()>;
  using ExecuteFn = std::function<void(const std::shared_ptr<GoalHandle>, PreemptFn)>;

  SingleGoalActionServer(rclcpp::Node::SharedPtr node, const std::string &name, ExecuteFn execute,
                         rclcpp::CallbackGroup::SharedPtr group = nullptr) :
    execute_(execute)
  {
    server_ = rclcpp_action::create_server<ActionT>(
        node, name,
        [](const rclcpp_action::GoalUUID &, std::shared_ptr<const typename ActionT::Goal>) {
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](const std::shared_ptr<GoalHandle>) { return rclcpp_action::CancelResponse::ACCEPT; },
        [this](const std::shared_ptr<GoalHandle> goal_handle) { accepted(goal_handle); },
        rcl_action_server_get_default_options(), group);
  }

  /// End a goal that was preempted: "canceled" if the client asked for it, otherwise "aborted"
  /// (ROS 2 only allows the canceled state after a cancel request).
  static void finishPreempted(const std::shared_ptr<GoalHandle> &goal_handle,
                              std::shared_ptr<typename ActionT::Result> result =
                                  std::make_shared<typename ActionT::Result>())
  {
    if (goal_handle->is_canceling())
      goal_handle->canceled(result);
    else
      goal_handle->abort(result);
  }

private:
  void accepted(const std::shared_ptr<GoalHandle> goal_handle)
  {
    auto preempt = std::make_shared<std::atomic<bool>>(false);
    {
      std::lock_guard<std::mutex> lock(active_mutex_);
      if (active_preempt_)
        *active_preempt_ = true;  // the newest goal wins
      active_preempt_ = preempt;
    }

    std::thread([this, goal_handle, preempt]() {
      std::lock_guard<std::mutex> exec_lock(execute_mutex_);
      if (*preempt)
      {
        finishPreempted(goal_handle);
        return;
      }
      execute_(goal_handle, [goal_handle, preempt]() {
        return preempt->load() || goal_handle->is_canceling() || !rclcpp::ok();
      });
    }).detach();
  }

  ExecuteFn execute_;
  typename rclcpp_action::Server<ActionT>::SharedPtr server_;
  std::mutex active_mutex_;
  std::mutex execute_mutex_;
  std::shared_ptr<std::atomic<bool>> active_preempt_;
};

}  // namespace katana

#endif  // KATANA_SINGLE_GOAL_ACTION_SERVER_H_
