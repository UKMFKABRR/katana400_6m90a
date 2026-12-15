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

#include <algorithm>
#include <cmath>

#include "katana/SimulatedKatana.h"

namespace katana
{

namespace
{
// maximum motor speeds of the real arm [rad/s] (see Katana::testSpeed()); we use a fraction of them
const double SIM_MAX_VELOCITY[NUM_MOTORS] = {2.208932, 1.190799, 1.190799, 2.208932, 2.208932, 0.718834};
const double SIM_SPEED_FACTOR = 0.5;
}

SimulatedKatana::SimulatedKatana(rclcpp::Node::SharedPtr node) :
  AbstractKatana(node)
{
  // start in the "home" pose of the real arm, gripper open
  const double start[NUM_MOTORS] = {-3.022, 2.163, -2.207, -2.026, -2.990, GRIPPER_OPEN_ANGLE};

  motor_segments_.resize(NUM_MOTORS);
  for (size_t i = 0; i < NUM_MOTORS; i++)
  {
    motor_segments_[i].start_time = nowSec() - 0.001;
    motor_segments_[i].duration = 0.0;
    motor_segments_[i].splines.resize(1);
    motor_segments_[i].splines[0].coef[0] = start[i];
    motor_segments_[i].splines[0].target_position = start[i];
    motor_angles_[i] = start[i];
  }
}

SimulatedKatana::~SimulatedKatana()
{
}

void SimulatedKatana::sampleMotor(size_t motor, double t, double &pos, double &vel)
{
  double acc;
  const Segment &seg = motor_segments_[motor];
  sampleSplineWithTimeBounds(seg.splines[0].coef, seg.duration, t - seg.start_time, pos, vel, acc);
}

double SimulatedKatana::motorEndTime(size_t motor)
{
  return motor_segments_[motor].start_time + motor_segments_[motor].duration;
}

void SimulatedKatana::refreshEncoders()
{
  std::lock_guard<std::mutex> lock(mutex_);
  const double now = nowSec();

  for (size_t j = 0; j < NUM_MOTORS; j++)
    sampleMotor(j, now, motor_angles_[j], motor_velocities_[j]);

  if (current_trajectory_)
  {
    const SpecifiedTrajectory &traj = *current_trajectory_;

    // Determines which segment of the trajectory to use
    size_t seg = 0;
    while (seg + 1 < traj.size() && traj[seg + 1].start_time <= now)
      seg++;

    for (size_t j = 0; j < traj[seg].splines.size() && j < NUM_JOINTS; j++)
    {
      double acc_t;
      sampleSplineWithTimeBounds(traj[seg].splines[j].coef, traj[seg].duration, now - traj[seg].start_time,
                                 motor_angles_[j], motor_velocities_[j], acc_t);
    }
  }
}

bool SimulatedKatana::executeTrajectory(std::shared_ptr<SpecifiedTrajectory> traj_ptr,
                                        std::function<bool ()> /*isPreemptRequested*/)
{
  // ------- wait until start time
  sleepUntilSec(traj_ptr->at(0).start_time);

  std::lock_guard<std::mutex> lock(mutex_);

  // same as the real Katana: the trajectory starts now
  double delay = nowSec() - traj_ptr->at(0).start_time;
  for (auto &seg : *traj_ptr)
    seg.start_time += delay;

  // after the trajectory, the joints hold its final position
  const Segment &last = traj_ptr->back();
  for (size_t j = 0; j < NUM_JOINTS && j < last.splines.size(); j++)
  {
    Segment hold;
    hold.start_time = last.start_time + last.duration;
    hold.duration = 0.0;
    hold.splines.resize(1);
    hold.splines[0].coef[0] = last.splines[j].target_position;
    hold.splines[0].target_position = last.splines[j].target_position;
    motor_segments_[j] = hold;
  }

  current_trajectory_ = traj_ptr;
  return true;
}

void SimulatedKatana::moveGripper(double openingAngle)
{
  moveJoint(GRIPPER_INDEX, openingAngle);
}

bool SimulatedKatana::moveJoint(int motorIndex, double desiredAngle)
{
  if (motorIndex < 0 || motorIndex >= (int)NUM_MOTORS)
    return false;

  if (desiredAngle < motor_limits_[motorIndex].min_position || motor_limits_[motorIndex].max_position < desiredAngle)
  {
    RCLCPP_ERROR(logger(), "Desired angle %f is out of range [%f, %f]", desiredAngle,
                 motor_limits_[motorIndex].min_position, motor_limits_[motorIndex].max_position);
    return false;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  const double now = nowSec();

  // a joint command ends any running trajectory: continue from where the joints are now
  if (current_trajectory_ && motorIndex < (int)NUM_JOINTS)
  {
    for (size_t j = 0; j < NUM_JOINTS; j++)
    {
      Segment hold;
      hold.start_time = now;
      hold.duration = 0.0;
      hold.splines.resize(1);
      hold.splines[0].coef[0] = motor_angles_[j];
      hold.splines[0].target_position = motor_angles_[j];
      motor_segments_[j] = hold;
    }
    current_trajectory_.reset();
  }

  double pos, vel;
  sampleMotor(motorIndex, now, pos, vel);

  const double distance = std::fabs(desiredAngle - pos);
  // a cubic spline with zero start/end velocity peaks at 1.5x the mean velocity
  const double duration = std::max(0.1, 1.5 * distance / (SIM_SPEED_FACTOR * SIM_MAX_VELOCITY[motorIndex]));

  Segment seg;
  seg.start_time = now;
  seg.duration = duration;
  seg.splines.resize(1);
  seg.splines[0].target_position = desiredAngle;
  getCubicSplineCoefficients(pos, 0.0, desiredAngle, 0.0, duration, seg.splines[0].coef);
  motor_segments_[motorIndex] = seg;
  return true;
}

bool SimulatedKatana::someMotorCrashed()
{
  return false;
}

bool SimulatedKatana::allJointsReady()
{
  std::lock_guard<std::mutex> lock(mutex_);
  const double now = nowSec();
  if (current_trajectory_ && current_trajectory_->back().start_time + current_trajectory_->back().duration > now)
    return false;
  for (size_t j = 0; j < NUM_JOINTS; j++)
    if (motorEndTime(j) > now)
      return false;
  return true;
}

bool SimulatedKatana::allMotorsReady()
{
  if (!allJointsReady())
    return false;
  std::lock_guard<std::mutex> lock(mutex_);
  return motorEndTime(GRIPPER_INDEX) <= nowSec();
}

}
