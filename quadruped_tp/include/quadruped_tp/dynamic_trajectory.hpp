#pragma once
#include <Eigen/Dense>
#include <Eigen/src/Core/Matrix.h>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <quadruped_tp/trajectory.hpp>
#include <vector>

class DynamicTrajectory
{
public:
  DynamicTrajectory(double A,double T_0, double y_0, double y_1,double j,Eigen::Vector3d v);
  std::vector<Eigen::Vector3d> get_state(double t);
private:
  double T_sw;
  double T_st;
  double step_length;
  double stance_amplitude;
  double y_0;
  double y_1;
  double T_0;
  double T_1;
  double j;
  double v;
  double v_angle;
  std::vector<double> coeffs_x_I;
  std::vector<double> coeffs_y_I;
  std::vector<double> coeffs_x_II;
  std::vector<double> coeffs_y_II;
  std::vector<Eigen::Vector3d> get_stance(double t_st);
  std::vector<Eigen::Vector3d> get_swing(double t_sw);
  Eigen::Vector3d eval_poly(double t, const std::vector<double>& coeffs);
  std::vector<double> calculate_coeffs_x_I();
  std::vector<double> calculate_coeffs_y_I();
  std::vector<double> calculate_coeffs_x_II();
  std::vector<double> calculate_coeffs_y_II();
};