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

#include <stdexcept>

#include <urdf/model.h>

#include <katana/AbstractKatana.h>

namespace katana
{

AbstractKatana::AbstractKatana(rclcpp::Node::SharedPtr node) :
  node_(node)
{
  // names and types for the 5 "real" joints
  joint_names_.resize(NUM_JOINTS);
  joint_types_.resize(NUM_JOINTS);

  // names and types for the 2 "finger" joints
  gripper_joint_names_.resize(NUM_GRIPPER_JOINTS);
  gripper_joint_types_.resize(NUM_GRIPPER_JOINTS);

  // angles and velocities and limits: the 5 "real" joints + gripper
  motor_angles_.resize(NUM_MOTORS);
  motor_velocities_.resize(NUM_MOTORS);
  motor_limits_.resize(NUM_MOTORS + 1);

  /* ********* get parameters ********* */
  // In ROS 1 these were global parameters; in ROS 2 they are parameters of the katana node
  // (the launch file passes robot_description and config/katana_arm_controllers.yaml).
  const std::string robot_desc_string = node_->get_parameter("robot_description").as_string();
  if (robot_desc_string.empty())
    throw std::runtime_error("Parameter robot_description is empty (the launch file must pass the URDF)");

  urdf::Model model;
  if (!model.initString(robot_desc_string))
    throw std::runtime_error("Could not parse robot_description");

  const std::vector<std::string> joint_names = node_->get_parameter("katana_joints").as_string_array();
  if (joint_names.size() != NUM_JOINTS)
    throw std::runtime_error("Parameter katana_joints must list exactly 5 joints");

  const std::vector<std::string> gripper_joint_names =
      node_->get_parameter("katana_gripper_joints").as_string_array();
  if (gripper_joint_names.size() != NUM_GRIPPER_JOINTS)
    throw std::runtime_error("Parameter katana_gripper_joints must list exactly 2 joints");

  auto limitsOf = [&model](const std::string &name) {
    auto joint = model.getJoint(name);
    if (!joint || !joint->limits)
      throw std::runtime_error("Joint " + name + " (with limits) not found in robot_description");
    return joint->limits;
  };

  for (size_t i = 0; i < NUM_JOINTS; ++i)
  {
    joint_names_[i] = joint_names[i];
    joint_types_[i] = urdf::Joint::REVOLUTE; // all of our joints are of type revolute

    auto limits = limitsOf(joint_names_[i]);
    motor_limits_[i].joint_name = joint_names_[i];
    motor_limits_[i].min_position = limits->lower;
    motor_limits_[i].max_position = limits->upper;
  }

  for (size_t i = 0; i < NUM_GRIPPER_JOINTS; ++i)
  {
    gripper_joint_names_[i] = gripper_joint_names[i];
    gripper_joint_types_[i] = urdf::Joint::REVOLUTE; // all of our joints are of type revolute

    auto limits = limitsOf(gripper_joint_names_[i]);
    motor_limits_[NUM_JOINTS + i].joint_name = gripper_joint_names_[i];
    motor_limits_[NUM_JOINTS + i].min_position = limits->lower;
    motor_limits_[NUM_JOINTS + i].max_position = limits->upper;
  }
}

AbstractKatana::~AbstractKatana()
{
}

void AbstractKatana::freezeRobot()
{
  // do nothing (can be overridden)
}

void AbstractKatana::refreshMotorStatus()
{
  // do nothing (can be overridden)
}

/* ******************************** joints + motors ******************************** */

int AbstractKatana::getJointIndex(std::string joint_name)
{
  for (int i = 0; i < (int)joint_names_.size(); i++)
  {
    if (joint_names_[i] == joint_name)
      return i;
  }

  for (int i = 0; i < (int)gripper_joint_names_.size(); i++)
  {
    if (gripper_joint_names_[i] == joint_name)
      return GRIPPER_INDEX;
  }

  RCLCPP_ERROR(logger(), "Joint not found: %s.", joint_name.c_str());
  return -1;
}

std::vector<std::string> AbstractKatana::getJointNames()
{
  return joint_names_;
}

std::vector<int> AbstractKatana::getJointTypes()
{
  return joint_types_;
}

std::vector<std::string> AbstractKatana::getGripperJointNames()
{
  return gripper_joint_names_;
}

std::vector<int> AbstractKatana::getGripperJointTypes()
{
  return gripper_joint_types_;
}

std::vector<double> AbstractKatana::getMotorAngles()
{
  return motor_angles_;
}

std::vector<double> AbstractKatana::getMotorVelocities()
{
  return motor_velocities_;
}

std::vector<JointLimits> AbstractKatana::getMotorLimits()
{
  return motor_limits_;
}

double AbstractKatana::getMotorLimitMax(std::string joint_name)
{
  for (size_t i = 0; i < motor_limits_.size(); i++)
  {
    if (motor_limits_[i].joint_name == joint_name)
      return motor_limits_[i].max_position;
  }
  return -1;
}

double AbstractKatana::getMotorLimitMin(std::string joint_name)
{
  for (size_t i = 0; i < motor_limits_.size(); i++)
  {
    if (motor_limits_[i].joint_name == joint_name)
      return motor_limits_[i].min_position;
  }
  return -1;
}

}
