#pragma once

#include <Eigen/Dense>
#include <Eigen/src/Core/Matrix.h>
#include <array>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <vector>

class Trajectory
{
public:
  Trajectory() {};
  virtual ~Trajectory() {};

  virtual void generateSplines(
    const std::array<std::vector<Eigen::Vector3d>, 4> &foot_control_points,
    const std::array<std::vector<Eigen::Vector3d>, 4> &foot_control_velocities
    = {},
    const std::array<std::vector<Eigen::Vector3d>, 4> &foot_control_accelerations
    = {})
    = 0;

  virtual void getState(size_t leg_id, double u, Eigen::Vector3d &pos,
                        Eigen::Vector3d &vel, Eigen::Vector3d &acc)
    = 0;

  // Check if splines are available
  bool hasSplinesGenerated() const { return !splines_.empty(); }

protected:
  // Spline coefficient storage: [leg_id][segment_id][xyz_axis]
  // Each Vector4d contains cubic polynomial coefficients [a0, a1, a2, a3, ...]
  std::vector<std::vector<std::array<Eigen::VectorXd, 3>>> splines_;
};