#pragma once

#include <Eigen/Dense>
#include <array>
#include <cmath>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <stdexcept>

class Planner
{
public:
  Planner(double robot_length, double robot_width,
          double limb_length_hip_to_shoulder, double max_step_length,
          double step_height, double stand_height, double gait_duration_time);

  geometry_msgs::msg::PoseArray generateBasePosition() const;

  std::array<Eigen::Vector2d, 4> calculateFootDirectionVectors(
    const geometry_msgs::msg::Twist::SharedPtr cmd_vel_msg) const;
  
  std::array<Eigen::Vector2d, 4> resizeFootVelocityVectors(
    const std::array<Eigen::Vector2d, 4> &foot_direction_vectors) const;

  // Generate 5 control points per leg for closed gait cycle
  // Points: back, mid_air, front, mid_floor, back
  void calculateFootPath(
    const std::array<Eigen::Vector2d, 4> &foot_direction_vectors,
    const geometry_msgs::msg::PoseArray &base_pose,
    std::array<std::vector<Eigen::Vector3d>, 4> &target_pos,
    std::array<std::vector<Eigen::Vector3d>, 4> &target_vel) const;

  void calculateQuinticFootPath(
    const std::array<Eigen::Vector2d, 4> &foot_direction_vectors,
    const geometry_msgs::msg::PoseArray &base_pose,
    std::array<std::vector<Eigen::Vector3d>, 4> &target_pos,
    std::array<std::vector<Eigen::Vector3d>, 4> &target_vel,
    std::array<std::vector<Eigen::Vector3d>, 4> &target_acc) const;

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

  std::array<Eigen::Vector2d, 4> resizeFootDirectionVectors(
    const std::array<Eigen::Vector2d, 4> &foot_direction_vectors) const;

  std::array<std::vector<Eigen::Vector3d>, 4> calculateFootPos(
    const geometry_msgs::msg::PoseArray &base_pose,
    std::array<Eigen::Vector2d, 4> resized_foot_direction_vectors) const;

  std::array<std::vector<Eigen::Vector3d>, 4> calculateFootVel(
    const std::array<std::vector<Eigen::Vector3d>, 4> &target_pos) const;
};
