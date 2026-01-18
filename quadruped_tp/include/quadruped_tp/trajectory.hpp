#pragma once

#include <Eigen/Dense>
#include <array>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <vector>

class Trajectory {
public:
  Trajectory();

  // Generate splines from variable number of control points per leg
  // foot_control_points: [leg_id][point_index] = Vector3d position
  // foot_control_velocities: [leg_id][point_index] = Vector3d velocity (optional, can be empty)
  void generateSplines(const std::array<std::vector<Eigen::Vector3d>,4> &foot_control_points,
                       const std::array<std::vector<Eigen::Vector3d>,4> &foot_control_velocities = {});

  // Evaluate trajectory at parameter u [0,1] for a specific leg
  Eigen::Vector3d evaluatePosition(size_t leg_id, double u) const;

  // Evaluate velocity at parameter u [0,1] for a specific leg
  Eigen::Vector3d evaluateVelocity(size_t leg_id, double u) const;

  // Evaluate acceleration at parameter u [0,1] for a specific leg
  Eigen::Vector3d evaluateAcceleration(size_t leg_id, double u) const;

  // Check if splines are available
  bool hasSplinesGenerated() const { return !splines_.empty(); }

private:
  // Spline coefficient storage: [leg_id][segment_id][xyz_axis]
  // Each Vector4d contains cubic polynomial coefficients [a0, a1, a2, a3]
  std::vector<std::vector<std::array<Eigen::Vector4d, 3>>> splines_;

  // Compute cubic polynomial coefficients with boundary velocities
  Eigen::Vector4d computeCubicWithVel(double p0, double v0, double pT,
                                      double vT, double T) const;

  // Helper to get segment index and local parameter from global parameter u
  void getSegmentInfo(size_t leg_id, double u, size_t &seg_idx,
                      double &t_local) const;
};