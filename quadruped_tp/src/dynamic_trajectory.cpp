#include <cmath>
#include <cstddef>
#include <quadruped_tp/dynamic_trajectory.hpp>
#include <vector>

DynamicTrajectory::DynamicTrajectory(double A, double T_0, double y_0,
                                     double y_1, double j, Eigen::Vector2d v)
{
  this->T_st = 0.5;
  this->T_sw = 0.5;
  this->stance_amplitude = A;
  this->T_0 = T_0;
  this->T_1 = this->T_sw - this->T_0;
  this->y_0 = y_0;
  this->y_1 = y_1;
  this->j = j;
  this->v = -v.norm();
  this->step_length = this->v * T_st;
  this->v_angle = atan2(v.y(), v.x());
}

void DynamicTrajectory::eval_poly(double t, const std::vector<double> &coeffs, double &pos,
               double &vel, double &acc)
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
          a += i * (i - 1) * coeffs[i] * std::pow(t, i - 2);
        }
    }
  pos = p;
  vel = v;
  acc = a;
}

void DynamicTrajectory::calculate_coeffs_x_I()
{
  std::vector<double> coeffs(7);
  coeffs[0] = v * T_st - step_length / 2;
  coeffs[1] = v;
  double d1 = 96 * std::pow(T_0, 5) * std::pow(T_sw, 4)
              - 90 * std::pow(T_0, 4) * std::pow(T_sw, 5)
              + 20 * std::pow(T_0, 3) * std::pow(T_sw, 6);
  double d2 = 48 * std::pow(T_0, 5) * std::pow(T_sw, 5)
              - 45 * std::pow(T_0, 4) * std::pow(T_sw, 6)
              + 10 * std::pow(T_0, 3) * std::pow(T_sw, 7);
  coeffs[4]
    = (-3840 * std::pow(T_0, 5) * T_st * v - 1920 * std::pow(T_0, 5) * T_sw * v
       + 3840 * std::pow(T_0, 5) * step_length / 2
       + 2400 * std::pow(T_0, 4) * T_st * T_sw * v
       + 1200 * std::pow(T_0, 4) * std::pow(T_sw, 2) * v
       - 2400 * std::pow(T_0, 4) * T_sw * step_length / 2
       - 5 * std::pow(T_sw, 6) * v)
      / d1;
  coeffs[5]
    = (2304 * std::pow(T_0, 5) * T_st * v + 1152 * std::pow(T_0, 5) * T_sw * v
       - 2304 * std::pow(T_0, 5) * step_length / 2
       - 960 * std::pow(T_0, 3) * T_st * std::pow(T_sw, 2) * v
       - 480 * std::pow(T_0, 3) * std::pow(T_sw, 3) * v
       + 960 * std::pow(T_0, 3) * std::pow(T_sw, 2) * step_length / 2
       + 9 * std::pow(T_sw, 6) * v)
      / d2;
  coeffs[6]
    = (-1920 * std::pow(T_0, 4) * T_st * v - 960 * std::pow(T_0, 4) * T_sw * v
       + 1920 * std::pow(T_0, 4) * step_length / 2
       + 1280 * std::pow(T_0, 3) * T_st * T_sw * v
       + 640 * std::pow(T_0, 3) * std::pow(T_sw, 2) * v
       - 1280 * std::pow(T_0, 3) * T_sw * step_length / 2
       - 8 * std::pow(T_sw, 5) * v)
      / d2;
  this->coeffs_x_I=coeffs;
}

void DynamicTrajectory::calculate_coeffs_y_I()
{
  std::vector<double> coeffs(8);
  coeffs[0] = -y_0;
  coeffs[1] = stance_amplitude * M_PI * v / step_length;
  coeffs[2] = 0;
  coeffs[3] = -stance_amplitude * std::pow(M_PI, 3)
              * (std::pow(v, 3) / (6 * std::pow(step_length, 3)));
  coeffs[4] = (0.333333333333333
               * (-480.0 * stance_amplitude * std::pow(step_length, 2) * T_sw
                    * M_PI * v
                  + 4.0 * stance_amplitude * std::pow(T_sw, 3)
                      * std::pow(M_PI, 3) * std::pow(v, 3)
                  - std::pow(step_length, 3) * std::pow(T_sw, 3) * j
                  + 1680.0 * std::pow(step_length, 3) * y_0
                  + 1680.0 * std::pow(step_length, 3) * y_1)
               / (std::pow(step_length, 3) * std::pow(T_sw, 4)));
  coeffs[5]
    = (720.0 * stance_amplitude * std::pow(step_length, 2) * T_sw * M_PI * v
       - 4.0 * stance_amplitude * std::pow(T_sw, 3) * std::pow(M_PI, 3)
           * std::pow(v, 3)
       + 2.0 * std::pow(step_length, 3) * std::pow(T_sw, 3) * j
       - 2688.0 * std::pow(step_length, 3) * y_0
       - 2688.0 * std::pow(step_length, 3) * y_1)
      / (std::pow(step_length, 3) * std::pow(T_sw, 5));

  coeffs[6] = (0.333333333333333
               * (-3456.0 * stance_amplitude * std::pow(step_length, 2) * T_sw
                    * M_PI * v
                  + 16.0 * stance_amplitude * std::pow(T_sw, 3)
                      * std::pow(M_PI, 3) * std::pow(v, 3)
                  - 12.0 * std::pow(step_length, 3) * std::pow(T_sw, 3) * j
                  + 13440.0 * std::pow(step_length, 3) * y_0
                  + 13440.0 * std::pow(step_length, 3) * y_1)
               / (std::pow(step_length, 3) * std::pow(T_sw, 6)));
  coeffs[7] = (0.333333333333333
               * (1920.0 * stance_amplitude * std::pow(step_length, 2) * T_sw
                    * M_PI * v
                  - 8.0 * stance_amplitude * std::pow(T_sw, 3)
                      * std::pow(M_PI, 3) * std::pow(v, 3)
                  + 8.0 * std::pow(step_length, 3) * std::pow(T_sw, 3) * j
                  - 7680.0 * std::pow(step_length, 3) * y_0
                  - 7680.0 * std::pow(step_length, 3) * y_1)
               / (std::pow(step_length, 3) * std::pow(T_sw, 7)));
  this->coeffs_y_I= coeffs;
}

void DynamicTrajectory::calculate_coeffs_x_II()
{
  std::vector<double> coeffs(7);
  coeffs[0]
    = (-480 * std::pow(T_1, 5) * T_sw * v
       - 864 * std::pow(T_1, 5) * step_length / 2
       + 1590 * std::pow(T_1, 4) * std::pow(T_sw, 2) * v
       + 2790 * std::pow(T_1, 4) * T_sw * step_length / 2
       - 1900 * std::pow(T_1, 3) * std::pow(T_sw, 3) * v
       - 3180 * std::pow(T_1, 3) * std::pow(T_sw, 2) * step_length / 2
       + 960 * std::pow(T_1, 2) * std::pow(T_sw, 4) * v
       + 1440 * std::pow(T_1, 2) * std::pow(T_sw, 3) * step_length / 2
       - 180 * T_1 * std::pow(T_sw, 5) * v
       - 180 * T_1 * std::pow(T_sw, 4) * step_length / 2
       + 7 * std::pow(T_sw, 6) * v - 6 * std::pow(T_sw, 5) * step_length / 2)
      / (96 * std::pow(T_1, 5) - 390 * std::pow(T_1, 4) * T_sw
         + 620 * std::pow(T_1, 3) * std::pow(T_sw, 2)
         - 480 * std::pow(T_1, 2) * std::pow(T_sw, 3)
         + 180 * T_1 * std::pow(T_sw, 4) - 26 * std::pow(T_sw, 5));
  coeffs[1] = (1968 * std::pow(T_1, 5) * T_sw * v
               + 3840 * std::pow(T_1, 5) * step_length / 2
               - 6435 * std::pow(T_1, 4) * std::pow(T_sw, 2) * v
               - 12480 * std::pow(T_1, 4) * T_sw * step_length / 2
               + 7510 * std::pow(T_1, 3) * std::pow(T_sw, 3) * v
               + 14400 * std::pow(T_1, 3) * std::pow(T_sw, 2) * step_length / 2
               - 3600 * std::pow(T_1, 2) * std::pow(T_sw, 4) * v
               - 6720 * std::pow(T_1, 2) * std::pow(T_sw, 3) * step_length / 2
               + 570 * T_1 * std::pow(T_sw, 5) * v
               + 960 * T_1 * std::pow(T_sw, 4) * step_length / 2)
              / (48 * std::pow(T_1, 5) * T_sw
                 - 195 * std::pow(T_1, 4) * std::pow(T_sw, 2)
                 + 310 * std::pow(T_1, 3) * std::pow(T_sw, 3)
                 - 240 * std::pow(T_1, 2) * std::pow(T_sw, 4)
                 + 90 * T_1 * std::pow(T_sw, 5) - 13 * std::pow(T_sw, 6));
  coeffs[2] = (-5760 * std::pow(T_1, 5) * T_sw * v
               - 11520 * std::pow(T_1, 5) * step_length / 2
               + 18000 * std::pow(T_1, 4) * std::pow(T_sw, 2) * v
               + 36000 * std::pow(T_1, 4) * T_sw * step_length / 2
               - 19200 * std::pow(T_1, 3) * std::pow(T_sw, 3) * v
               - 38400 * std::pow(T_1, 3) * std::pow(T_sw, 2) * step_length / 2
               + 7200 * std::pow(T_1, 2) * std::pow(T_sw, 4) * v
               + 14400 * std::pow(T_1, 2) * std::pow(T_sw, 3) * step_length / 2
               - 285 * std::pow(T_sw, 6) * v
               - 480 * std::pow(T_sw, 5) * step_length / 2)
              / (48 * std::pow(T_1, 5) * std::pow(T_sw, 2)
                 - 195 * std::pow(T_1, 4) * std::pow(T_sw, 3)
                 + 310 * std::pow(T_1, 3) * std::pow(T_sw, 4)
                 - 240 * std::pow(T_1, 2) * std::pow(T_sw, 5)
                 + 90 * T_1 * std::pow(T_sw, 6) - 13 * std::pow(T_sw, 7));
  coeffs[3] = (7680 * std::pow(T_1, 5) * T_sw * v
               + 15360 * std::pow(T_1, 5) * step_length / 2
               - 21600 * std::pow(T_1, 4) * std::pow(T_sw, 2) * v
               - 43200 * std::pow(T_1, 4) * T_sw * step_length / 2
               + 17600 * std::pow(T_1, 3) * std::pow(T_sw, 3) * v
               + 35200 * std::pow(T_1, 3) * std::pow(T_sw, 2) * step_length / 2
               - 4800 * T_1 * std::pow(T_sw, 5) * v
               - 9600 * T_1 * std::pow(T_sw, 4) * step_length / 2
               + 1200 * std::pow(T_sw, 6) * v
               + 2240 * std::pow(T_sw, 5) * step_length / 2)
              / (48 * std::pow(T_1, 5) * std::pow(T_sw, 3)
                 - 195 * std::pow(T_1, 4) * std::pow(T_sw, 4)
                 + 310 * std::pow(T_1, 3) * std::pow(T_sw, 5)
                 - 240 * std::pow(T_1, 2) * std::pow(T_sw, 6)
                 + 90 * T_1 * std::pow(T_sw, 7) - 13 * std::pow(T_sw, 8));
  coeffs[4] = (-9600 * std::pow(T_1, 5) * T_sw * v
               - 19200 * std::pow(T_1, 5) * step_length / 2
               + 20400 * std::pow(T_1, 4) * std::pow(T_sw, 2) * v
               + 40800 * std::pow(T_1, 4) * T_sw * step_length / 2
               - 26400 * std::pow(T_1, 2) * std::pow(T_sw, 4) * v
               - 52800 * std::pow(T_1, 2) * std::pow(T_sw, 3) * step_length / 2
               + 19200 * T_1 * std::pow(T_sw, 5) * v
               + 38400 * T_1 * std::pow(T_sw, 4) * step_length / 2
               - 3755 * std::pow(T_sw, 6) * v
               - 7200 * std::pow(T_sw, 5) * step_length / 2)
              / (96 * std::pow(T_1, 5) * std::pow(T_sw, 4)
                 - 390 * std::pow(T_1, 4) * std::pow(T_sw, 5)
                 + 620 * std::pow(T_1, 3) * std::pow(T_sw, 6)
                 - 480 * std::pow(T_1, 2) * std::pow(T_sw, 7)
                 + 180 * T_1 * std::pow(T_sw, 8) - 26 * std::pow(T_sw, 9));
  coeffs[5] = (1152 * std::pow(T_1, 5) * T_sw * v
               + 2304 * std::pow(T_1, 5) * step_length / 2
               - 8160 * std::pow(T_1, 3) * std::pow(T_sw, 3) * v
               - 16320 * std::pow(T_1, 3) * std::pow(T_sw, 2) * step_length / 2
               + 12960 * std::pow(T_1, 2) * std::pow(T_sw, 4) * v
               + 25920 * std::pow(T_1, 2) * std::pow(T_sw, 3) * step_length / 2
               - 7200 * T_1 * std::pow(T_sw, 5) * v
               - 14400 * T_1 * std::pow(T_sw, 4) * step_length / 2
               + 1287 * std::pow(T_sw, 6) * v
               + 2496 * std::pow(T_sw, 5) * step_length / 2)
              / (48 * std::pow(T_1, 5) * std::pow(T_sw, 5)
                 - 195 * std::pow(T_1, 4) * std::pow(T_sw, 6)
                 + 310 * std::pow(T_1, 3) * std::pow(T_sw, 7)
                 - 240 * std::pow(T_1, 2) * std::pow(T_sw, 8)
                 + 90 * T_1 * std::pow(T_sw, 9) - 13 * std::pow(T_sw, 10));
  coeffs[6] = (-960 * std::pow(T_1, 4) * T_sw * v
               - 1920 * std::pow(T_1, 4) * step_length / 2
               + 3200 * std::pow(T_1, 3) * std::pow(T_sw, 2) * v
               + 6400 * std::pow(T_1, 3) * T_sw * step_length / 2
               - 3840 * std::pow(T_1, 2) * std::pow(T_sw, 3) * v
               - 7680 * std::pow(T_1, 2) * std::pow(T_sw, 2) * step_length / 2
               + 1920 * T_1 * std::pow(T_sw, 4) * v
               + 3840 * T_1 * std::pow(T_sw, 3) * step_length / 2
               - 328 * std::pow(T_sw, 5) * v
               - 640 * std::pow(T_sw, 4) * step_length / 2)
              / (48 * std::pow(T_1, 5) * std::pow(T_sw, 5)
                 - 195 * std::pow(T_1, 4) * std::pow(T_sw, 6)
                 + 310 * std::pow(T_1, 3) * std::pow(T_sw, 7)
                 - 240 * std::pow(T_1, 2) * std::pow(T_sw, 8)
                 + 90 * T_1 * std::pow(T_sw, 9) - 13 * std::pow(T_sw, 10));
  this->coeffs_x_II = coeffs;
}

void DynamicTrajectory::calculate_coeffs_y_II()
{
  std::vector<double> coeffs(8);
  coeffs[0]
    = (294 * stance_amplitude * std::pow(step_length, 2) * T_sw * M_PI * v
       - stance_amplitude * std::pow(T_sw, 3) * std::pow(M_PI, 3)
           * std::pow(v, 3)
       - 2 * std::pow(step_length, 3) * std::pow(T_sw, 3) * j
       - 1254 * std::pow(step_length, 3) * y_0
       - 1248 * std::pow(step_length, 3) * y_1)
      / (6 * std::pow(step_length, 3));
  coeffs[1]
    = (-3174 * stance_amplitude * std::pow(step_length, 2) * T_sw * M_PI * v
       + 11 * stance_amplitude * std::pow(T_sw, 3) * std::pow(M_PI, 3)
           * std::pow(v, 3)
       + 20 * std::pow(step_length, 3) * std::pow(T_sw, 3) * j
       + 13440 * std::pow(step_length, 3) * y_0
       + 13440 * std::pow(step_length, 3) * y_1)
      / (6 * std::pow(step_length, 3) * T_sw);
  coeffs[2]
    = (4800 * stance_amplitude * std::pow(step_length, 2) * T_sw * M_PI * v
       - 17 * stance_amplitude * std::pow(T_sw, 3) * std::pow(M_PI, 3)
           * std::pow(v, 3)
       - 28 * std::pow(step_length, 3) * std::pow(T_sw, 3) * j
       - 20160 * std::pow(step_length, 3) * y_0
       - 20160 * std::pow(step_length, 3) * y_1)
      / (2 * std::pow(step_length, 3) * std::pow(T_sw, 2));
  coeffs[3]
    = (-11840 * stance_amplitude * std::pow(step_length, 2) * T_sw * M_PI * v
       + 43 * stance_amplitude * std::pow(T_sw, 3) * std::pow(M_PI, 3)
           * std::pow(v, 3)
       + 64 * std::pow(step_length, 3) * std::pow(T_sw, 3) * j
       + 49280 * std::pow(step_length, 3) * y_0
       + 49280 * std::pow(step_length, 3) * y_1)
      / (2 * std::pow(step_length, 3) * std::pow(T_sw, 3));
  coeffs[4]
    = (8560 * stance_amplitude * std::pow(step_length, 2) * T_sw * M_PI * v
       - 32 * stance_amplitude * std::pow(T_sw, 3) * std::pow(M_PI, 3)
           * std::pow(v, 3)
       - 43 * std::pow(step_length, 3) * std::pow(T_sw, 3) * j
       - 35280 * std::pow(step_length, 3) * y_0
       - 35280 * std::pow(step_length, 3) * y_1)
      / (std::pow(step_length, 3) * std::pow(T_sw, 4));
  coeffs[5]
    = (-7248 * stance_amplitude * std::pow(step_length, 2) * T_sw * M_PI * v
       + 28 * stance_amplitude * std::pow(T_sw, 3) * std::pow(M_PI, 3)
           * std::pow(v, 3)
       + 34 * std::pow(step_length, 3) * std::pow(T_sw, 3) * j
       + 29568 * std::pow(step_length, 3) * y_0
       + 29568 * std::pow(step_length, 3) * y_1)
      / (std::pow(step_length, 3) * std::pow(T_sw, 5));
  coeffs[6]
    = (9984 * stance_amplitude * std::pow(step_length, 2) * T_sw * M_PI * v
       - 40 * stance_amplitude * std::pow(T_sw, 3) * std::pow(M_PI, 3)
           * std::pow(v, 3)
       - 44 * std::pow(step_length, 3) * std::pow(T_sw, 3) * j
       - 40320 * std::pow(step_length, 3) * y_0
       - 40320 * std::pow(step_length, 3) * y_1)
      / (3 * std::pow(step_length, 3) * std::pow(T_sw, 6));
  coeffs[7]
    = (-1920 * stance_amplitude * std::pow(step_length, 2) * T_sw * M_PI * v
       + 8 * stance_amplitude * std::pow(T_sw, 3) * std::pow(M_PI, 3)
           * std::pow(v, 3)
       + 8 * std::pow(step_length, 3) * std::pow(T_sw, 3) * j
       + 7680 * std::pow(step_length, 3) * y_0
       + 7680 * std::pow(step_length, 3) * y_1)
      / (3 * std::pow(step_length, 3) * std::pow(T_sw, 7));

  this->coeffs_y_II = coeffs;
}

void DynamicTrajectory::get_state(double t, Eigen::Vector3d &pos,
                                  Eigen::Vector3d &vel, Eigen::Vector3d &acc)
{
  if(coeffs_x_I.empty() || coeffs_x_II.empty() ||coeffs_y_I.empty()||coeffs_y_II.empty()){
    return;
  }
  // Normalize time to a single gait cycle [0.0, 1.0]
  t = std::fmod(t, 1.0);

  // Create a 2D rotation matrix to align the trajectory with the velocity vector
  Eigen::Matrix3d m;
  m << std::cos(v_angle), -std::sin(v_angle), 0, std::sin(v_angle),
    std::cos(v_angle), 0, 0, 0, 1;

  // Select the appropriate gait phase based on the duty cycle
  (t <= T_st) ? get_stance(t, pos, vel, acc) : get_swing(t, pos, vel, acc);

  // Transform local trajectory state into the global movement direction
  pos = m * pos;
  vel = m * vel;
  acc = m * acc;
  
}

void DynamicTrajectory::get_stance(double t_st, Eigen::Vector3d &pos,
                                   Eigen::Vector3d &vel, Eigen::Vector3d &acc)
{
  // pos
  pos.x() = v * t_st - step_length / 2;
  pos.y() = 0.0;
  pos.z()
    = -stance_amplitude * cos(M_PI * (0.5 - (v * t_st) / step_length)) - y_0;
  // vel
  vel.x() = v;
  vel.y() = 0.0;
  vel.z() = -stance_amplitude * sin(M_PI * (0.5 - (v * t_st) / step_length))
            * (M_PI * v / step_length);
  // acc
  acc.x() = 0.0;
  acc.y() = 0.0;
  acc.z() = stance_amplitude * cos(M_PI * (0.5 - (v * t_st) / step_length))
            * std::pow(M_PI * v / step_length, 2);
}

void DynamicTrajectory::get_swing(double t_sw, Eigen::Vector3d &pos,
                                  Eigen::Vector3d &vel, Eigen::Vector3d &acc)
{
  double t_swing = t_sw - T_st;  // Zeit INNERHALB der Swing-Phase
  
  if(t_swing < (T_sw / 2))
  {
    eval_poly(t_swing, coeffs_x_I, pos.x(), vel.x(), acc.x());
    eval_poly(t_swing, coeffs_y_I, pos.z(), vel.z(), acc.z());
  }
  else
  {
    eval_poly(t_swing, coeffs_x_II, pos.x(), vel.x(), acc.x());
    eval_poly(t_swing, coeffs_y_II, pos.z(), vel.z(), acc.z());
  }
  pos.y() = 0.0;
  vel.y() = 0.0;
  acc.y() = 0.0;
}

void DynamicTrajectory::calculate_coeffs(){
  DynamicTrajectory::calculate_coeffs_x_I();
  DynamicTrajectory::calculate_coeffs_x_II();
  DynamicTrajectory::calculate_coeffs_y_I();
  DynamicTrajectory::calculate_coeffs_y_II();
}
