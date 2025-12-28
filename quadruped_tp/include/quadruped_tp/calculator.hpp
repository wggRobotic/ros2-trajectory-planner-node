#pragma once

#include <array>
#include <cmath>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <stdexcept>

class Calculator {
public:
  struct Vector2D {
    double x{0.0};
    double y{0.0};

    double length() const { return std::sqrt(x * x + y * y); }

    Vector2D rescale(double new_length) const {
      double current_length = length();
      if (current_length == 0.0) {
        return {0.0, 0.0};
      }
      double scale = new_length / current_length;
      return {x * scale, y * scale};
    }
  };

  struct Vector3D {
    double x{0.0};
    double y{0.0};
    double z{0.0};

    double length() const { return std::sqrt(x * x + y * y + z * z); }
  };

  Calculator(double robot_length, double robot_width,
             double limb_length_hip_to_shoulder, double max_step_length,
             double step_height, double stand_height,double gait_duration_time);

  geometry_msgs::msg::PoseArray generateBasePosition() const;

  std::array<Vector2D, 4>
  calculateFootDirectionVectors(const geometry_msgs::msg::Twist::SharedPtr
                                     cmd_vel_msg) const;

  // Change to 3 control points per leg (front, back, middle-air)
  std::array<std::array<Vector3D, 3>, 4>
  calculateFootTargetPositions(const std::array<Vector2D, 4>&
                                   foot_direction_vectors,
                               const geometry_msgs::msg::PoseArray&
                                   base_pose) const;

  void updateStepParameters(double step_length, double step_height,
                            double stand_height);

private:
  double step_height_;
  double max_step_length_;
  double stand_height_;
  double gait_duration_time_;

  double robot_width_;
  double robot_length_;
  double limb_length_hip_to_shoulder_;
};
