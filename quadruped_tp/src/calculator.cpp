#include <quadruped_tp/calculator.hpp>

#include <array>
#include <cmath>

Calculator::Calculator(double robot_length, double robot_width,
                       double limb_length_hip_to_shoulder,
                       double step_length, double step_height,
                       double stand_height,double gait_duration_time)
    : step_height_(step_height), max_step_length_(step_length),
      stand_height_(stand_height), robot_width_(robot_width),
      robot_length_(robot_length),
      limb_length_hip_to_shoulder_(limb_length_hip_to_shoulder),
      gait_duration_time_(gait_duration_time) {}

geometry_msgs::msg::PoseArray Calculator::generateBasePosition() const {
  geometry_msgs::msg::PoseArray foot_targets;
  foot_targets.header.frame_id = "base_link";

  geometry_msgs::msg::Pose pose_fl;
  pose_fl.position.x = robot_length_ / 2 + 0.015;
  pose_fl.position.y = robot_width_ / 2 + limb_length_hip_to_shoulder_ + 0.025;
  pose_fl.position.z = -stand_height_;
  foot_targets.poses.push_back(pose_fl);

  geometry_msgs::msg::Pose pose_fr;
  pose_fr.position.x = robot_length_ / 2 + 0.015;
  pose_fr.position.y = -robot_width_ / 2 - limb_length_hip_to_shoulder_ - 0.025;
  pose_fr.position.z = -stand_height_;
  foot_targets.poses.push_back(pose_fr);

  geometry_msgs::msg::Pose pose_bl;
  pose_bl.position.x = -robot_length_ / 2 - 0.035;
  pose_bl.position.y = robot_width_ / 2 + limb_length_hip_to_shoulder_ + 0.025;
  pose_bl.position.z = -stand_height_;
  foot_targets.poses.push_back(pose_bl);

  geometry_msgs::msg::Pose pose_br;
  pose_br.position.x = -robot_length_ / 2 - 0.035;
  pose_br.position.y = -robot_width_ / 2 - limb_length_hip_to_shoulder_ - 0.025;
  pose_br.position.z = -stand_height_;
  foot_targets.poses.push_back(pose_br);

  return foot_targets;
}

std::array<Calculator::Vector2D, 4>
Calculator::calculateFootDirectionVectors(
    const geometry_msgs::msg::Twist::SharedPtr cmd_vel_msg) const {
  std::array<Vector2D, 4> foot_direction_vectors;

  for (size_t i = 0; i < foot_direction_vectors.size(); i++) {
    foot_direction_vectors[i].x = cmd_vel_msg->linear.x;
    foot_direction_vectors[i].y = cmd_vel_msg->linear.y;
  }

  if (cmd_vel_msg->angular.z != 0.0) {
    double rotation_angle = std::atan2(robot_width_ / 2 + limb_length_hip_to_shoulder_,
                                       robot_length_ / 2);
    double radius = std::sqrt(
        std::pow(robot_length_ / 2, 2) +
        std::pow(robot_width_ / 2 + limb_length_hip_to_shoulder_, 2));
    double delta_x = cmd_vel_msg->angular.z * std::cos(rotation_angle) * radius;
    double delta_y = cmd_vel_msg->angular.z * std::sin(rotation_angle) * radius;

    for (size_t i = 0; i < foot_direction_vectors.size(); i++) {
      switch (i) {
      case 0: // Front Left
        foot_direction_vectors[i].x -= delta_x;
        foot_direction_vectors[i].y += delta_y;
        break;
      case 1: // Front Right
        foot_direction_vectors[i].x += delta_x;
        foot_direction_vectors[i].y += delta_y;
        break;
      case 2: // Back Left
        foot_direction_vectors[i].x -= delta_x;
        foot_direction_vectors[i].y -= delta_y;
        break;
      case 3: // Back Right
        foot_direction_vectors[i].x += delta_x;
        foot_direction_vectors[i].y -= delta_y;
        break;
      }
    }
  }

  return foot_direction_vectors;
}

std::array<std::array<Calculator::Vector3D, 3>, 4>
Calculator::calculateFootTargetPositions(
  const std::array<Calculator::Vector2D, 4>& foot_direction_vectors,
  const geometry_msgs::msg::PoseArray& base_pose) const {
  std::array<std::array<Vector3D, 3>, 4> foot_target_positions{};

  if (base_pose.poses.size() != 4) {
    throw std::runtime_error("Base pose does not contain 4 leg poses");
  }

  int max_id = 0;
  double max_length = foot_direction_vectors[0].length();
  bool all_equal = true;
  const double epsilon = 1e-6; // Tolerance for floating point comparison
  std::array<Vector2D, 4> resized_foot_direction_vectors;

  for (size_t i = 1; i < foot_direction_vectors.size(); i++) {
    double len = foot_direction_vectors[i].length();
    if (std::abs(len - max_length) > epsilon) {
      all_equal = false;
    }
    if (len > max_length) {
      max_length = len;
      max_id = i;
    }
  }
  double step_length = 
      foot_direction_vectors[max_id].length() * gait_duration_time_;
  step_length = step_length < max_step_length_ ? step_length : max_step_length_;
  if (all_equal) {
    for (size_t i = 0; i < foot_direction_vectors.size(); i++) {
      resized_foot_direction_vectors[i] =
          foot_direction_vectors[i].rescale(step_length / 2);
    }
  } else {
    std::array<double, 4> scaling_factors;
    for (size_t i = 0; i < foot_direction_vectors.size(); i++) {
      double denom = foot_direction_vectors[max_id].length();
      scaling_factors[i] = (denom == 0.0) ? 0.0
                                         : foot_direction_vectors[i].length() / denom;
    }

    for (size_t i = 0; i < foot_direction_vectors.size(); i++) {
      resized_foot_direction_vectors[i] = foot_direction_vectors[i].rescale(
          step_length / 2 * scaling_factors[i]);
    }
  }

  for (size_t leg_id = 0; leg_id < foot_target_positions.size(); leg_id++) {
    const auto &base = base_pose.poses[leg_id].position;
    double bx = base.x;
    double by = base.y;
    double bz = base.z;
    double rx = resized_foot_direction_vectors[leg_id].x;
    double ry = resized_foot_direction_vectors[leg_id].y;

    // Punkt 0: Hinten
    foot_target_positions[leg_id][0] = {
      bx - rx,
      by - ry,
      bz
    };

    // Punkt 1: Mitte in der Luft
    foot_target_positions[leg_id][1] = {
      bx,
      by,
      bz + step_height_
    };

    // Punkt 2: Vorne
    foot_target_positions[leg_id][2] = {
      bx + rx,
      by + ry,
      bz
    };
  }

  return foot_target_positions;
}

void Calculator::updateStepParameters(double step_length, double step_height,
                                      double stand_height) {
  max_step_length_ = step_length;
  step_height_ = step_height;
  stand_height_ = stand_height;
}