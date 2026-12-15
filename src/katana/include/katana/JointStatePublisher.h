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

#ifndef JOINTSTATEPUBLISHER_H_
#define JOINTSTATEPUBLISHER_H_

#include <vector>

#include <sensor_msgs/msg/joint_state.hpp>

#include <katana/AbstractKatana.h>

namespace katana
{

/// Publishes "joint_states" (5 arm joints + both finger joints, which share motor 6).
class JointStatePublisher
{
public:
  JointStatePublisher(rclcpp::Node::SharedPtr node, std::shared_ptr<AbstractKatana> katana);
  virtual ~JointStatePublisher();
  void update();

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<AbstractKatana> katana;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub;
};

}

#endif /* JOINTSTATEPUBLISHER_H_ */
