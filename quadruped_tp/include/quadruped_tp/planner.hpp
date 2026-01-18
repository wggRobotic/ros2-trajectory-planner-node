#pragma once

#include <array>
#include <cmath>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <stdexcept>
#include <Eigen/Dense>

class Planner {
public:
  Planner(double robot_length, double robot_width,
             double limb_length_hip_to_shoulder, double max_step_length,
             double step_height, double stand_height,double gait_duration_time);

  geometry_msgs::msg::PoseArray generateBasePosition() const;

  std::array<Eigen::Vector2d, 4>
  calculateFootDirectionVectors(const geometry_msgs::msg::Twist::SharedPtr
                                     cmd_vel_msg) const;

  // Generate 5 control points per leg for closed gait cycle
  // Points: back, mid_air, front, mid_floor, back
  std::array<std::vector<Eigen::Vector3d>, 4>
  calculateFootTargetPositions(const std::array<Eigen::Vector2d, 4>&
                                   foot_direction_vectors,
                               const geometry_msgs::msg::PoseArray&
                                   base_pose) const;

  void updateStepParameters(double step_length, double step_height,
                            double stand_height);

private:
  double step_height_;
  double max_step_length_;
  double stand_height_;
  double gait_duration_time_;

  double robot_width_;
  double robot_length_;
  double limb_length_hip_to_shoulder_;
};
