#include <algorithm>
#include <cmath>
#include <quadruped_tp/cubic_trajectory.hpp>
#include <stdexcept>

CubicTrajectory::CubicTrajectory() {}

void CubicTrajectory::generateSplines(
  const std::array<std::vector<Eigen::Vector3d>, 4> &foot_control_points,
  const std::array<std::vector<Eigen::Vector3d>, 4> &foot_control_velocities,
  const std::array<std::vector<Eigen::Vector3d>, 4> &foot_control_accelerations)
{
  this->splines_.clear();

  // Each leg processes its own control points (always 4 legs)
  for(size_t leg_id = 0; leg_id < 4; ++leg_id)
    {
      const auto &points = foot_control_points[leg_id];

      if(points.size() < 2)
        {
          throw std::runtime_error(
            "At least 2 control points required per leg");
        }

      size_t num_segments = points.size() - 1;
      std::vector<std::array<Eigen::VectorXd, 3>> leg_segs;
      leg_segs.reserve(num_segments);

      // Check if velocities are provided for this leg
      bool has_velocities
        = !foot_control_velocities[leg_id].empty()
          && foot_control_velocities[leg_id].size() == points.size();

      double T = 1.0; // Time per segment (normalized)

      // Create cubic spline segments between consecutive control points
      for(size_t seg_id = 0; seg_id < num_segments; ++seg_id)
        {
          const Eigen::Vector3d &p_start = points[seg_id];
          const Eigen::Vector3d &p_end = points[seg_id + 1];

          Eigen::Vector3d v_start, v_end;

          if(has_velocities)
            {
              // Use provided velocities
              v_start = foot_control_velocities[leg_id][seg_id];
              v_end = foot_control_velocities[leg_id][seg_id + 1];
            }
          else
            {
              // Estimate velocities for smooth connection
              if(seg_id == 0)
                {
                  // First segment: zero velocity at start, estimate end velocity
                  v_start = Eigen::Vector3d::Zero();
                  if(seg_id + 2 < points.size())
                    {
                      v_end = (points[seg_id + 2] - p_start) / (2.0 * T);
                    }
                  else
                    {
                      v_end = (p_end - p_start) / T;
                    }
                }
              else if(seg_id == num_segments - 1)
                {
                  // Last segment: estimate start velocity, zero at end
                  v_start = (p_end - points[seg_id - 1]) / (2.0 * T);
                  v_end = Eigen::Vector3d::Zero();
                }
              else
                {
                  // Middle segments: estimate from neighboring points
                  v_start = (p_end - points[seg_id - 1]) / (2.0 * T);
                  v_end = (points[seg_id + 2] - p_start) / (2.0 * T);
                }
            }

          // Create cubic polynomial for this segment
          std::array<Eigen::VectorXd, 3> seg{};
          // X
          seg[0] = computeCubic(p_start(0), v_start(0), p_end(0), v_end(0), T);
          // Y
          seg[1] = computeCubic(p_start(1), v_start(1), p_end(1), v_end(1), T);
          // Z
          seg[2] = computeCubic(p_start(2), v_start(2), p_end(2), v_end(2), T);
          leg_segs.push_back(seg);
        }

      this->splines_.push_back(std::move(leg_segs));
    }
}

void CubicTrajectory::getState(size_t leg_id, double u, Eigen::Vector3d &pos,
                               Eigen::Vector3d &vel, Eigen::Vector3d &acc)
{
  if(leg_id >= splines_.size())
    {
      pos = Eigen::Vector3d::Zero();
      vel = Eigen::Vector3d::Zero();
      acc = Eigen::Vector3d::Zero();
    }

  size_t seg_idx;
  double t_local;
  getSegmentInfo(leg_id, u, seg_idx, t_local);

  const auto &coeffs = splines_[leg_id][seg_idx];
  double t = t_local;
  double t2 = t * t;
  double t3 = t2 * t;

  pos(0)
    = coeffs[0](0) + coeffs[0](1) * t + coeffs[0](2) * t2 + coeffs[0](3) * t3;
  pos(1)
    = coeffs[1](0) + coeffs[1](1) * t + coeffs[1](2) * t2 + coeffs[1](3) * t3;
  pos(2)
    = coeffs[2](0) + coeffs[2](1) * t + coeffs[2](2) * t2 + coeffs[2](3) * t3;

  vel(0) = coeffs[0](1) + 2 * coeffs[0](2) * t + 3 * coeffs[0](3) * t2;
  vel(1) = coeffs[1](1) + 2 * coeffs[1](2) * t + 3 * coeffs[1](3) * t2;
  vel(2) = coeffs[2](1) + 2 * coeffs[2](2) * t + 3 * coeffs[2](3) * t2;

  acc(0) = 2 * coeffs[0](2) + 6 * coeffs[0](3) * t;
  acc(1) = 2 * coeffs[1](2) + 6 * coeffs[1](3) * t;
  acc(2) = 2 * coeffs[2](2) + 6 * coeffs[2](3) * t;
}

Eigen::Vector4d CubicTrajectory::computeCubic(double p0, double v0, double pT,
                                              double vT, double T) const
{
  Eigen::Vector4d a;
  a(0) = p0;
  a(1) = v0;
  double d = pT - p0 - v0 * T;
  a(2) = (3 * d - (vT - v0) * T) / (T * T);
  a(3) = ((vT - v0) * T - 2 * d) / (T * T * T);
  return a;
}

void CubicTrajectory::getSegmentInfo(size_t leg_id, double u, size_t &seg_idx,
                                     double &t_local) const
{
  u = std::clamp(u, 0.0, 1.0);

  const auto &leg_segments = splines_[leg_id];
  size_t num_segments = leg_segments.size();

  double scaled = u * static_cast<double>(num_segments);
  seg_idx = static_cast<size_t>(std::floor(scaled));

  if(seg_idx >= num_segments)
    {
      seg_idx = num_segments - 1;
    }

  t_local = scaled - static_cast<double>(seg_idx);
}