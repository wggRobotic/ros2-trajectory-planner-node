#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <quadruped_tp/trajectory.hpp>

Trajectory::Trajectory() {}

void Trajectory::generateSplines(
    const std::vector<std::vector<Eigen::Vector3d>> &foot_control_points,
    const std::vector<std::vector<Eigen::Vector3d>> &foot_control_velocities
) {
  splines_.clear();

  if (foot_control_points.empty()) {
    return;
  }

  // Each leg processes its own control points
  for (size_t leg_id = 0; leg_id < foot_control_points.size(); ++leg_id) {
    const auto &points = foot_control_points[leg_id];
    
    if (points.size() < 2) {
      throw std::runtime_error("At least 2 control points required per leg");
    }

    size_t num_segments = points.size() - 1;
    std::vector<std::array<Eigen::Vector4d, 3>> leg_segs;
    leg_segs.reserve(num_segments);

    // Check if velocities are provided for this leg
    bool has_velocities = !foot_control_velocities.empty() && 
                          leg_id < foot_control_velocities.size() &&
                          foot_control_velocities[leg_id].size() == points.size();

    double T = 1.0; // Time per segment (normalized)

    // Create cubic spline segments between consecutive control points
    for (size_t i = 0; i < num_segments; ++i) {
      const Eigen::Vector3d &p_start = points[i];
      const Eigen::Vector3d &p_end = points[i + 1];

      Eigen::Vector3d v_start, v_end;

      if (has_velocities) {
        // Use provided velocities
        v_start = foot_control_velocities[leg_id][i];
        v_end = foot_control_velocities[leg_id][i + 1];
      } else {
        // Estimate velocities for smooth connection
        if (i == 0) {
          // First segment: zero velocity at start, estimate end velocity
          v_start = Eigen::Vector3d::Zero();
          if (i + 2 < points.size()) {
            v_end = (points[i + 2] - p_start) / (2.0 * T);
          } else {
            v_end = (p_end - p_start) / T;
          }
        } else if (i == num_segments - 1) {
          // Last segment: estimate start velocity, zero at end
          v_start = (p_end - points[i - 1]) / (2.0 * T);
          v_end = Eigen::Vector3d::Zero();
        } else {
          // Middle segments: estimate from neighboring points
          v_start = (p_end - points[i - 1]) / (2.0 * T);
          v_end = (points[i + 2] - p_start) / (2.0 * T);
        }
      }

      // Create cubic polynomial for this segment
      std::array<Eigen::Vector4d, 3> seg{};
      seg[0] = computeCubicWithVel(p_start(0), v_start(0), p_end(0), v_end(0), T);
      seg[1] = computeCubicWithVel(p_start(1), v_start(1), p_end(1), v_end(1), T);
      seg[2] = computeCubicWithVel(p_start(2), v_start(2), p_end(2), v_end(2), T);
      leg_segs.push_back(seg);
    }

    splines_.push_back(std::move(leg_segs));
  }
}

Eigen::Vector3d Trajectory::evaluatePosition(size_t leg_id, double u) const {
  if (leg_id >= splines_.size()) {
    return Eigen::Vector3d::Zero();
  }

  size_t seg_idx;
  double t_local;
  getSegmentInfo(leg_id, u, seg_idx, t_local);

  const auto &coeffs = splines_[leg_id][seg_idx];
  double t = t_local;
  double t2 = t * t;
  double t3 = t2 * t;

  Eigen::Vector3d position;
  position(0) =
      coeffs[0](0) + coeffs[0](1) * t + coeffs[0](2) * t2 + coeffs[0](3) * t3;
  position(1) =
      coeffs[1](0) + coeffs[1](1) * t + coeffs[1](2) * t2 + coeffs[1](3) * t3;
  position(2) =
      coeffs[2](0) + coeffs[2](1) * t + coeffs[2](2) * t2 + coeffs[2](3) * t3;

  return position;
}

Eigen::Vector3d Trajectory::evaluateVelocity(size_t leg_id, double u) const {
  if (leg_id >= splines_.size()) {
    return Eigen::Vector3d::Zero();
  }

  size_t seg_idx;
  double t_local;
  getSegmentInfo(leg_id, u, seg_idx, t_local);

  const auto &coeffs = splines_[leg_id][seg_idx];
  double t = t_local;
  double t2 = t * t;

  Eigen::Vector3d velocity;
  velocity(0) = coeffs[0](1) + 2 * coeffs[0](2) * t + 3 * coeffs[0](3) * t2;
  velocity(1) = coeffs[1](1) + 2 * coeffs[1](2) * t + 3 * coeffs[1](3) * t2;
  velocity(2) = coeffs[2](1) + 2 * coeffs[2](2) * t + 3 * coeffs[2](3) * t2;

  return velocity;
}

Eigen::Vector3d Trajectory::evaluateAcceleration(size_t leg_id,
                                                 double u) const {
  if (leg_id >= splines_.size()) {
    return Eigen::Vector3d::Zero();
  }

  size_t seg_idx;
  double t_local;
  getSegmentInfo(leg_id, u, seg_idx, t_local);

  const auto &coeffs = splines_[leg_id][seg_idx];
  double t = t_local;

  Eigen::Vector3d acceleration;
  acceleration(0) = 2 * coeffs[0](2) + 6 * coeffs[0](3) * t;
  acceleration(1) = 2 * coeffs[1](2) + 6 * coeffs[1](3) * t;
  acceleration(2) = 2 * coeffs[2](2) + 6 * coeffs[2](3) * t;

  return acceleration;
}

Eigen::Vector4d Trajectory::computeCubicWithVel(double p0, double v0, double pT,
                                                double vT, double T) const {
  Eigen::Vector4d a;
  a(0) = p0;
  a(1) = v0;
  double d = pT - p0 - v0 * T;
  a(2) = (3 * d - (vT - v0) * T) / (T * T);
  a(3) = ((vT - v0) * T - 2 * d) / (T * T * T);
  return a;
}

void Trajectory::getSegmentInfo(size_t leg_id, double u, size_t &seg_idx,
                                double &t_local) const {
  u = std::clamp(u, 0.0, 1.0);

  const auto &leg_segments = splines_[leg_id];
  size_t num_segments = leg_segments.size();

  double scaled = u * static_cast<double>(num_segments);
  seg_idx = static_cast<size_t>(std::floor(scaled));

  if (seg_idx >= num_segments) {
    seg_idx = num_segments - 1;
  }

  t_local = scaled - static_cast<double>(seg_idx);
}