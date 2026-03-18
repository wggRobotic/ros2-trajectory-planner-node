#include <cmath>
#include <cstddef>
#include <quadruped_tp/dynamic_trajectory.hpp>

DynamicTrajectory::DynamicTrajectory(double A, double T_0, double y_0,
                                     double y_1, double j)
{
  this->T_st = 0.5;
  this->T_sw = 0.5;
  this->stance_amplitude = A;
  this->T_0 = T_0;
  this->T_1 = this->T_sw - this->T_0;
  this->y_0 = y_0;
  this->y_1 = y_1;
  this->j = j;
}

Eigen::Vector3d eval_poly(double t, const std::vector<double> &coeffs)
{
  double p = 0.0, v = 0.0, a = 0.0;
  double order = coeffs.size() - 1;
  for(size_t i = 0; i <= order; ++i)
    {
      p += coeffs[i] * std::pow(t, i);
      if(i >= 1)
        {
          v += i * coeffs[i] * std::pow(t, i - 1);
        }
      if(i >= 2)
        {
          v += (i - 1) * coeffs[i] * std::pow(t, i - 2);
        }
    }
  return {p, v, a};
}

std::vector<double> DynamicTrajectory::calculate_coeffs_x_I() { return {}; }

std::vector<double> DynamicTrajectory::calculate_coeffs_y_I() { return {}; }

std::vector<double> DynamicTrajectory::calculate_coeffs_x_II() { return {}; }

std::vector<double> DynamicTrajectory::calculate_coeffs_y_II() { return {}; }
