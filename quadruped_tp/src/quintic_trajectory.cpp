#include <quadruped_tp/quintic_trajectory.hpp>
#include <stdexcept>
QuinticTrajectory::QuinticTrajectory() {}
#include <vector>

void QuinticTrajectory::generateSplines(
  const std::array<std::vector<Eigen::Vector3d>, 4> &foot_control_points,
  const std::array<std::vector<Eigen::Vector3d>, 4> &foot_control_velocities,
  const std::array<std::vector<Eigen::Vector3d>, 4> &foot_control_accelerations)
{
  this->splines_.clear();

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

      bool has_velocities
        = !foot_control_velocities[leg_id].empty()
          && foot_control_velocities[leg_id].size() == points.size();
      bool has_accelerations
        = !foot_control_accelerations[leg_id].empty()
          && foot_control_accelerations[leg_id].size() == points.size();

      double T = 1.0; // Time per segement (nomralized)

      // Create quinitc spline segements between consecutive control points
      for(size_t seg_id = 0; seg_id < num_segments; ++seg_id)
        {
          const Eigen::Vector3d &p_start = points[seg_id];
          const Eigen::Vector3d &p_end = points[seg_id + 1];

          Eigen::Vector3d v_start, v_end;
          Eigen::Vector3d a_start, a_end;

          if(has_velocities)
            {
              v_start = foot_control_velocities[leg_id][seg_id];
              v_end = foot_control_velocities[leg_id][seg_id + 1];
            }
          else
            {
              if(seg_id == 0)
                {
                  v_start = Eigen::Vector3d::Zero();
                }
              else
                {
                  v_start
                    = (points[seg_id + 1] - points[seg_id - 1]) / (2.0 * T);
                }
              if(seg_id + 1 == num_segments)
                {
                  v_end = Eigen::Vector3d::Zero();
                }
              else
                {
                  v_end = (points[seg_id + 2] - points[seg_id]) / (2.0 * T);
                }
            }

          if(has_accelerations)
            {
              a_start = foot_control_accelerations[leg_id][seg_id];
              a_end = foot_control_accelerations[leg_id][seg_id + 1];
            }
          else
            {
              a_start = Eigen::Vector3d::Zero();
              a_end = Eigen::Vector3d::Zero();
            }

          std::array<Eigen::VectorXd, 3> seg{};
          for(size_t xyz = 0; xyz < 3; ++xyz)
            {
              seg[xyz]
                = computeQintic(p_start[xyz], v_start[xyz], a_start[xyz],
                                p_end[xyz], v_end[xyz], a_end[xyz], T);
            }
          leg_segs.push_back(seg);
        }
      this->splines_.push_back(std::move(leg_segs));
    }
}

void QuinticTrajectory::getState(size_t leg_id, double u, Eigen::Vector3d &pos,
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
  double t4 = t3 * t;
  double t5 = t4 * t;

  for(size_t xyz = 0; xyz < 3; xyz++)
    {
      pos(xyz) = coeffs[xyz](0) + coeffs[xyz](1) * t + coeffs[xyz](2) * t2
                 + coeffs[xyz](3) * t3 + coeffs[xyz](4) * t4
                 + coeffs[xyz](5) * t5;
      vel(xyz) = coeffs[xyz](1) + 2 * coeffs[xyz](2) * t
                 + 3 * coeffs[xyz](3) * t2 + 4 * coeffs[xyz](4) * t3
                 + 5 * coeffs[xyz](5) * t4; // * (1.0/T)
      acc(xyz) = 2 * coeffs[xyz](2) + 6 * coeffs[xyz](3) * t
                 + 12 * coeffs[xyz](4) * t2
                 + 20 * coeffs[xyz](5) * t3; // * (1.0/(T*T))
    }
}

Eigen::VectorXd
QuinticTrajectory::computeQintic(double p0, double v0, double a0, double pT,
                                 double vT, double aT, double T) const
{
  double T2 = T * T;
  double T3 = T2 * T;
  double T4 = T3 * T;
  double T5 = T4 * T;

  double deltaPos = pT - (p0 + v0 * T + 0.5 * a0 * T2);
  double deltaVel = vT - (v0 + a0 * T);
  double deltaAcc = aT - a0;

  Eigen::VectorXd a(6);

  a[0] = p0;
  a[1] = v0;
  a[2] = 0.5 * a0;
  // Trust me that should work ;)
  a[3] = (10 * deltaPos / T3) - (4 * deltaVel / T2) + (0.5 * deltaAcc / T);
  a[4] = (-15 * deltaPos / T4) + (7 * deltaVel / T3) - (deltaAcc / T2);
  a[5] = (6 * deltaPos / T5) - (3 * deltaVel / T4) + (0.5 * deltaAcc / T3);

  return a;
}

void QuinticTrajectory::getSegmentInfo(size_t leg_id, double u,
                                       size_t &seg_idx, double &t_local) const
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