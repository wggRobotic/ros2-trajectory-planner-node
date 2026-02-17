#pragma once

#include <Eigen/Dense>
#include <array>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <quadruped_tp/trajectory.hpp>
#include <vector>

class CubicTrajectory : public Trajectory
{
public:
  CubicTrajectory();
  void generateSplines(
    const std::array<std::vector<Eigen::Vector3d>, 4> &foot_control_points,
    const std::array<std::vector<Eigen::Vector3d>, 4> &foot_control_velocities
    = {},
    const std::array<std::vector<Eigen::Vector3d>, 4> &foot_control_accelerations
    = {}) override;

  void getState(size_t leg_id, double u, Eigen::Vector3d &pos,
                Eigen::Vector3d &vel, Eigen::Vector3d &acc) override;

private:
  // Compute cubic polynomial coefficients with boundary velocities
  Eigen::Vector4d
  computeCubic(double p0, double v0, double pT, double vT, double T) const;

  // Helper to get segment index and local parameter from global parameter u
  void getSegmentInfo(size_t leg_id, double u, size_t &seg_idx,
                      double &t_local) const;
};