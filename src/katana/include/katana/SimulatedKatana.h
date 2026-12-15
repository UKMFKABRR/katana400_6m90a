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

#ifndef SIMULATEDKATANA_H_
#define SIMULATEDKATANA_H_

#include <mutex>

#include "AbstractKatana.h"
#include "spline_functions.h"

namespace katana
{

/**
 * A Katana without hardware: joint angles follow the commanded splines in time.
 * Lets you run the whole ROS 2 stack (RViz, teleop, auto_try1 scripts) on a laptop.
 *
 * ROS 2 port note: unlike the ROS 1 version, moveJoint() is implemented here,
 * so the joint_movement_action and the gripper action also work in simulation.
 */
class SimulatedKatana : public katana::AbstractKatana
{
public:
  explicit SimulatedKatana(rclcpp::Node::SharedPtr node);
  virtual ~SimulatedKatana();

  virtual void refreshEncoders();
  virtual bool executeTrajectory(std::shared_ptr<SpecifiedTrajectory> traj,
                                 std::function<bool()> isPreemptRequested);
  virtual void moveGripper(double openingAngle);
  virtual bool moveJoint(int jointIndex, double turningAngle);
  virtual bool someMotorCrashed();
  virtual bool allJointsReady();
  virtual bool allMotorsReady();

private:
  std::mutex mutex_;
  /// one independent spline per motor (index 0-4 = joints, 5 = gripper)
  std::vector<Segment> motor_segments_;
  /// set while a FollowJointTrajectory trajectory drives joints 0-4
  std::shared_ptr<SpecifiedTrajectory> current_trajectory_;

  void sampleMotor(size_t motor, double t, double &pos, double &vel);
  double motorEndTime(size_t motor);
};

}

#endif /* SIMULATEDKATANA_H_ */
