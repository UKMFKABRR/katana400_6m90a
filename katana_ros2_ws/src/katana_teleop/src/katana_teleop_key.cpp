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
 * katana_teleop_key: move the Katana joint by joint from the keyboard (ROS 2 port).
 *
 *   W/S  increase/decrease the selected joint by one increment
 *   A/D  previous/next joint          0-9  select joint by number
 *   O/C  open/close gripper           R    return to initial pose
 *   +/#  change increment             ,/.  change increment step scaling
 *   I    show help and joint state    Q    quit
 */

#include <termios.h>
#include <unistd.h>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <control_msgs/action/gripper_command.hpp>
#include <katana_msgs/action/joint_movement.hpp>

namespace
{
struct termios cooked, raw;
const int kfd = 0;

void restoreTerminal(int)
{
  tcsetattr(kfd, TCSANOW, &cooked);
  rclcpp::shutdown();
  _exit(0);
}
}

namespace katana
{

using JointMovement = katana_msgs::action::JointMovement;
using GripperCommand = control_msgs::action::GripperCommand;

class KatanaTeleopKey : public rclcpp::Node
{
public:
  KatanaTeleopKey() : Node("katana_teleop_key")
  {
    RCLCPP_INFO(get_logger(), "KatanaTeleopKey starting...");

    increment_ = declare_parameter<double>("increment", 0.017453293);                  // default increment = 1°
    increment_step_ = declare_parameter<double>("increment_step", 0.017453293);        // default step_increment = 1°
    increment_step_scaling_ = declare_parameter<double>("increment_step_scaling", 1.0); // default scaling = 1
    joint_names_ = declare_parameter<std::vector<std::string>>("katana_joints", {
        "katana_motor1_pan_joint", "katana_motor2_lift_joint", "katana_motor3_lift_joint",
        "katana_motor4_lift_joint", "katana_motor5_wrist_roll_joint"});
    gripper_joint_names_ = declare_parameter<std::vector<std::string>>("katana_gripper_joints", {
        "katana_r_finger_joint", "katana_l_finger_joint"});

    combined_joints_ = joint_names_;
    combined_joints_.insert(combined_joints_.end(), gripper_joint_names_.begin(), gripper_joint_names_.end());

    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "joint_states", 10, [this](sensor_msgs::msg::JointState::ConstSharedPtr js) { jointStateCallback(js); });

    action_client_ = rclcpp_action::create_client<JointMovement>(this, "katana_arm_controller/joint_movement_action");
    gripper_ = rclcpp_action::create_client<GripperCommand>(this, "gripper_grasp_posture_controller");
  }

  bool waitForServers()
  {
    RCLCPP_INFO(get_logger(), "Waiting for the katana node's action servers...");
    return action_client_->wait_for_action_server(std::chrono::seconds(30)) &&
           gripper_->wait_for_action_server(std::chrono::seconds(30));
  }

  void keyboardLoop();

private:
  void jointStateCallback(sensor_msgs::msg::JointState::ConstSharedPtr js)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    current_pose_ = *js;
    if (!got_joint_states_)
    {
      initial_pose_ = *js;
      got_joint_states_ = true;
    }
  }

  bool matchJointGoalRequest(double increment, sensor_msgs::msg::JointState &goal)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (size_t i = 0; i < current_pose_.name.size(); i++)
    {
      if (current_pose_.name[i] == combined_joints_[joint_index_])
      {
        goal.name.push_back(combined_joints_[joint_index_]);
        goal.position.push_back(current_pose_.position[i] + increment);
        return true;
      }
    }
    return false;
  }

  void giveInfo();
  bool sendJointGoal(const sensor_msgs::msg::JointState &joint_goal);
  bool sendGripperGoal(double position);

  template<typename ActionT>
  bool waitForResult(typename rclcpp_action::Client<ActionT>::SharedPtr client,
                     const typename ActionT::Goal &goal, const char *what);

  std::mutex mutex_;
  bool got_joint_states_ = false;
  size_t joint_index_ = 0;
  double increment_, increment_step_, increment_step_scaling_;

  std::vector<std::string> joint_names_;
  std::vector<std::string> gripper_joint_names_;
  std::vector<std::string> combined_joints_;

  sensor_msgs::msg::JointState current_pose_;
  sensor_msgs::msg::JointState initial_pose_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;
  rclcpp_action::Client<JointMovement>::SharedPtr action_client_;
  rclcpp_action::Client<GripperCommand>::SharedPtr gripper_;
};

void KatanaTeleopKey::giveInfo()
{
  RCLCPP_INFO(get_logger(), "---------------------------");
  RCLCPP_INFO(get_logger(), "Use 'WS' to increase/decrease the joint position about one increment");
  RCLCPP_INFO(get_logger(), "Current increment is set to: %f", increment_);
  RCLCPP_INFO(get_logger(), "Use '+#' to alter the increment by a increment/decrement of: %f", increment_step_);
  RCLCPP_INFO(get_logger(), "Use ',.' to alter the increment_step_size altering the scaling factor by -/+ 1.0");
  RCLCPP_INFO(get_logger(), "Current scaling is set to: %f", increment_step_scaling_);
  RCLCPP_INFO(get_logger(), "---------------------------");
  RCLCPP_INFO(get_logger(), "Use 'R' to return to the arm's initial pose");
  RCLCPP_INFO(get_logger(), "Use 'I' to display this manual and the current joint state");
  RCLCPP_INFO(get_logger(), "Use 'Q' to quit");
  RCLCPP_INFO(get_logger(), "---------------------------");
  RCLCPP_INFO(get_logger(), "Use 'AD' to switch to the next/previous joint");
  RCLCPP_INFO(get_logger(), "Use '0-9' to select a joint by number");
  RCLCPP_INFO(get_logger(), "---------------------------");
  RCLCPP_INFO(get_logger(), "Use 'OC' to open/close gripper");

  for (size_t i = 0; i < joint_names_.size(); i++)
    RCLCPP_INFO(get_logger(), "Use '%zu' to switch to Joint: '%s'", i, joint_names_[i].c_str());
  for (size_t i = 0; i < gripper_joint_names_.size(); i++)
    RCLCPP_INFO(get_logger(), "Use '%zu' to switch to Gripper Joint: '%s'", i + joint_names_.size(),
                gripper_joint_names_[i].c_str());

  RCLCPP_INFO(get_logger(), "Selected joint: %zu (%s)", joint_index_, combined_joints_[joint_index_].c_str());

  std::lock_guard<std::mutex> lock(mutex_);
  if (!current_pose_.name.empty())
  {
    RCLCPP_INFO(get_logger(), "---------------------------");
    RCLCPP_INFO(get_logger(), "Current Joint Positions:");
    for (size_t i = 0; i < current_pose_.position.size(); i++)
      RCLCPP_INFO(get_logger(), "Joint %zu - %s: %f", i, current_pose_.name[i].c_str(), current_pose_.position[i]);
  }
}

template<typename ActionT>
bool KatanaTeleopKey::waitForResult(typename rclcpp_action::Client<ActionT>::SharedPtr client,
                                    const typename ActionT::Goal &goal, const char *what)
{
  auto goal_future = client->async_send_goal(goal);
  if (goal_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready || !goal_future.get())
  {
    RCLCPP_WARN(get_logger(), "%s goal was rejected or the server did not answer", what);
    return false;
  }
  auto goal_handle = goal_future.get();
  auto result_future = client->async_get_result(goal_handle);
  if (result_future.wait_for(std::chrono::seconds(10)) != std::future_status::ready)
  {
    client->async_cancel_goal(goal_handle);
    RCLCPP_INFO(get_logger(), "Timed out achieving goal!");
    return false;
  }
  const auto code = result_future.get().code;
  const bool success = (code == rclcpp_action::ResultCode::SUCCEEDED);
  if (success)
    RCLCPP_INFO(get_logger(), "%s action finished: SUCCEEDED", what);
  else
    RCLCPP_WARN(get_logger(), "%s action failed (%s)", what,
                code == rclcpp_action::ResultCode::CANCELED ? "CANCELED" : "ABORTED");
  return success;
}

bool KatanaTeleopKey::sendJointGoal(const sensor_msgs::msg::JointState &joint_goal)
{
  RCLCPP_INFO(get_logger(), "Sending new JointMovement goal..");
  JointMovement::Goal goal;
  goal.joint_goal = joint_goal;
  return waitForResult<JointMovement>(action_client_, goal, "JointMovement");
}

bool KatanaTeleopKey::sendGripperGoal(double position)
{
  GripperCommand::Goal goal;
  goal.command.position = position; // leave velocity and effort empty
  return waitForResult<GripperCommand>(gripper_, goal, "Gripper");
}

void KatanaTeleopKey::keyboardLoop()
{
  // get the console in raw mode
  tcgetattr(kfd, &cooked);
  memcpy(&raw, &cooked, sizeof(struct termios));
  raw.c_lflag &= ~(ICANON | ECHO);
  // Setting a new line, then end of file
  raw.c_cc[VEOL] = 1;
  raw.c_cc[VEOF] = 2;
  tcsetattr(kfd, TCSANOW, &raw);

  RCLCPP_INFO(get_logger(), "Waiting for joint_states...");
  while (rclcpp::ok())
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (got_joint_states_)
        break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  giveInfo();

  const size_t num_selectable = joint_names_.size() + 1; // the 5 joints + "the gripper"
  bool shutdown = false;
  while (rclcpp::ok() && !shutdown)
  {
    char c;
    // get the next event from the keyboard
    if (read(kfd, &c, 1) < 0)
    {
      perror("read():");
      break;
    }

    sensor_msgs::msg::JointState movement_goal;
    bool dirty = false;

    switch (c)
    {
      // Increasing/Decreasing JointPosition
      case 'w':
      case 's':
        if (matchJointGoalRequest(c == 'w' ? increment_ : -increment_, movement_goal))
          dirty = true;
        else
          RCLCPP_WARN(get_logger(), "movement with the desired joint: %s failed due to a mismatch with the current joint state",
                      combined_joints_[joint_index_].c_str());
        break;

      // Switching active Joint ("the gripper" counts as one joint here)
      case 'd':
        joint_index_ = (joint_index_ + 1) % num_selectable;
        RCLCPP_INFO(get_logger(), "Selected joint %zu: %s", joint_index_, combined_joints_[joint_index_].c_str());
        break;

      case 'a':
        joint_index_ = (joint_index_ + num_selectable - 1) % num_selectable;
        RCLCPP_INFO(get_logger(), "Selected joint %zu: %s", joint_index_, combined_joints_[joint_index_].c_str());
        break;

      case 'r':
      {
        RCLCPP_INFO(get_logger(), "Resetting arm to its initial pose..");
        std::lock_guard<std::mutex> lock(mutex_);
        movement_goal.name = initial_pose_.name;
        movement_goal.position = initial_pose_.position;
        dirty = true;
        break;
      }

      case 'q':
        RCLCPP_INFO(get_logger(), "Shutting down the Katana Teleoperation node...");
        shutdown = true;
        break;

      case 'i':
        giveInfo();
        break;

      case '0': case '1': case '2': case '3': case '4':
      case '5': case '6': case '7': case '8': case '9':
      {
        size_t selected = c - '0';
        if (selected < combined_joints_.size())
        {
          joint_index_ = selected;
          RCLCPP_INFO(get_logger(), "Selected joint %zu: %s", joint_index_, combined_joints_[joint_index_].c_str());
        }
        else
        {
          RCLCPP_WARN(get_logger(), "Joint Index No. %zu can not be adressed!", selected);
        }
        break;
      }

      case '+':
        increment_ += (increment_step_ * increment_step_scaling_);
        RCLCPP_INFO(get_logger(), "Increment increased to: %f", increment_);
        break;

      case '#':
        increment_ -= (increment_step_ * increment_step_scaling_);
        if (increment_ < 0)
          increment_ = 0.0;
        RCLCPP_INFO(get_logger(), "Increment decreased to: %f", increment_);
        break;

      case '.':
        increment_step_scaling_ += 1.0;
        RCLCPP_INFO(get_logger(), "Increment_Scaling increased to: %f", increment_step_scaling_);
        break;

      case ',':
        increment_step_scaling_ -= 1.0;
        RCLCPP_INFO(get_logger(), "Increment_Scaling decreased to: %f", increment_step_scaling_);
        break;

      case 'c':
        sendGripperGoal(-0.44); // GRASP
        break;

      case 'o':
        sendGripperGoal(0.30);  // RELEASE
        break;
    }

    if (dirty)
      sendJointGoal(movement_goal);
  }

  tcsetattr(kfd, TCSANOW, &cooked);
}

}  // namespace katana

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<katana::KatanaTeleopKey>();

  // spin the node in the background; the keyboard loop blocks on read()
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });

  signal(SIGINT, restoreTerminal);

  if (node->waitForServers())
    node->keyboardLoop();
  else
    RCLCPP_ERROR(node->get_logger(), "katana node not found. Start it first: ros2 launch katana katana.launch.py");

  executor.cancel();
  spinner.join();
  rclcpp::shutdown();
  return 0;
}
