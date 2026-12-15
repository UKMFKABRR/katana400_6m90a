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

#ifndef KATANA_ROS2_COMMON_H_
#define KATANA_ROS2_COMMON_H_

#include <chrono>
#include <thread>

#include <rclcpp/rclcpp.hpp>

namespace katana
{

/// Logger used by all driver classes (shows up as [katana] in the console).
inline rclcpp::Logger logger()
{
  return rclcpp::get_logger("katana");
}

/// Current time in seconds. The KNI trajectory timing uses wall-clock (system) time,
/// exactly like ros::Time::now() did in ROS 1 without simulated time.
inline double nowSec()
{
  static rclcpp::Clock clock(RCL_SYSTEM_TIME);
  return clock.now().seconds();
}

inline void sleepSec(double seconds)
{
  if (seconds > 0.0)
    std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
}

inline void sleepUntilSec(double t)
{
  sleepSec(t - nowSec());
}

}  // namespace katana

#endif  // KATANA_ROS2_COMMON_H_
