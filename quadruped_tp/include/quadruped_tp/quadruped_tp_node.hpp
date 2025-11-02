#pragma once

#include <memory>
#include <vector>
#include <array>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <quadruped_tp/calculator.hpp>

class QuadrupedTPNode : public rclcpp::Node {
public:
  QuadrupedTPNode();

private:
  void activatePawCallback(
      const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
      std::shared_ptr<std_srvs::srv::SetBool::Response> response);

  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);

  void gaitScheduleCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg);

  geometry_msgs::msg::PoseArray generateGivePawPosition();

  // generateSplines expects 3 control points per leg (front, back, middle-air)
  void generateSplines(
      const std::array<std::array<Calculator::Vector3D, 3>, 4> &foot_target_positions);
      
  std::array<double,4> computeCubicWithVel(double p0, double v0, double pT, double vT, double T);

  void timerCallback();

  // Parameter attributes
  double step_height_;
  double step_length_;
  double stand_height_;
  double robot_width_;
  double robot_length_;
  double limb_length_hip_to_shoulder_;

  rclcpp::TimerBase::SharedPtr timer;

  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr
      gait_schedule_sub;
  std_msgs::msg::Float32MultiArray::SharedPtr gait_schedule_msg;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub;
  geometry_msgs::msg::Twist::SharedPtr cmd_vel_msg;

  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr foot_targets_pub;

  // SegmentCoeffs: [axis x/y/z][a0..a3]
  using SegmentCoeffs = std::array<std::array<double,4>,3>;
  // splines per leg: vector of segments (num_segments = control_points-1)
  std::vector<std::vector<SegmentCoeffs>> splines;

  std::unique_ptr<Calculator> calculator_;

  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr activate_give_paw_srv;
  geometry_msgs::msg::PoseArray::SharedPtr give_paw_msg;

  bool locomotion_activated;
};
