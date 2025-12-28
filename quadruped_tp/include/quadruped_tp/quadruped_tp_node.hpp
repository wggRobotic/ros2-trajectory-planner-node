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
  QuadrupedTPNode();  // Deklariere nur den Konstruktor hier

private:
  // Member variables
  double step_height_;
  double max_step_length_;
  double stand_height_;
  double gait_duration_time_;
  double robot_width_;
  double robot_length_;
  double limb_length_hip_to_shoulder_;

  rclcpp::TimerBase::SharedPtr timer;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr gait_schedule_sub;
  std_msgs::msg::Float32MultiArray::SharedPtr gait_schedule_msg;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub;
  geometry_msgs::msg::Twist::SharedPtr cmd_vel_msg;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr foot_targets_pub;
  std::unique_ptr<Calculator> calculator_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr activate_give_paw_srv;
  geometry_msgs::msg::PoseArray::SharedPtr give_paw_msg;
  bool locomotion_activated;

  // Spline types and storage
  using SegmentCoeffs = std::array<std::array<double, 4>, 3>;
  std::vector<std::vector<SegmentCoeffs>> splines;

  // Member functions
  void activatePawCallback(const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                          std::shared_ptr<std_srvs::srv::SetBool::Response> response);
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
  void gaitScheduleCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg);
  void timerCallback() {}
  geometry_msgs::msg::PoseArray generateGivePawPosition();
  void generateSplines(const std::array<std::array<Calculator::Vector3D, 3>, 4> &foot_target_positions);
  std::array<double,4> computeSplineCoefficents(double start, double goal, double derivative_of_start, double time);
  std::array<double,4> computeCubicWithVel(double p0, double v0, double pT, double vT, double T);
};