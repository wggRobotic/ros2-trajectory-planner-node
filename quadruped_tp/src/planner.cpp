#include <cstddef>
#include <quadruped_tp/planner.hpp>

Planner::Planner(double robot_length, double robot_width,
                 double limb_length_hip_to_shoulder, double step_length,
                 double step_height, double stand_height,
                 double gait_duration_time)
    : step_height_(step_height), max_step_length_(step_length),
      stand_height_(stand_height), robot_width_(robot_width),
      robot_length_(robot_length),
      limb_length_hip_to_shoulder_(limb_length_hip_to_shoulder),
      gait_duration_time_(gait_duration_time)
{}

geometry_msgs::msg::PoseArray Planner::generateBasePosition() const
{
  geometry_msgs::msg::PoseArray foot_targets;
  foot_targets.header.frame_id = "base_link";

  // Front Left
  geometry_msgs::msg::Pose pose_fl;
  pose_fl.position.x = robot_length_ / 2 + 0.015;
  pose_fl.position.y = robot_width_ / 2 + limb_length_hip_to_shoulder_ + 0.025;
  pose_fl.position.z = -stand_height_;
  foot_targets.poses.push_back(pose_fl);

  // Front Right
  geometry_msgs::msg::Pose pose_fr;
  pose_fr.position.x = robot_length_ / 2 + 0.015;
  pose_fr.position.y
    = -robot_width_ / 2 - limb_length_hip_to_shoulder_ - 0.025;
  pose_fr.position.z = -stand_height_;
  foot_targets.poses.push_back(pose_fr);

  // Back Left
  geometry_msgs::msg::Pose pose_bl;
  pose_bl.position.x = -robot_length_ / 2 - 0.035;
  pose_bl.position.y = robot_width_ / 2 + limb_length_hip_to_shoulder_ + 0.025;
  pose_bl.position.z = -stand_height_;
  foot_targets.poses.push_back(pose_bl);

  // Back Right
  geometry_msgs::msg::Pose pose_br;
  pose_br.position.x = -robot_length_ / 2 - 0.035;
  pose_br.position.y
    = -robot_width_ / 2 - limb_length_hip_to_shoulder_ - 0.025;
  pose_br.position.z = -stand_height_;
  foot_targets.poses.push_back(pose_br);

  return foot_targets;
}

std::array<Eigen::Vector2d, 4> Planner::calculateFootDirectionVectors(
  const geometry_msgs::msg::Twist::SharedPtr cmd_vel_msg) const
{
  std::array<Eigen::Vector2d, 4> foot_direction_vectors;

  // Initialize with linear velocity
  for(size_t i = 0; i < foot_direction_vectors.size(); i++)
    {
      foot_direction_vectors[i] << cmd_vel_msg->linear.x,
        cmd_vel_msg->linear.y;
    }

  if(cmd_vel_msg->angular.z != 0.0)
    {
      double rotation_angle = std::atan2(
        robot_width_ / 2 + limb_length_hip_to_shoulder_, robot_length_ / 2);
      double radius = std::sqrt(
        std::pow(robot_length_ / 2, 2)
        + std::pow(robot_width_ / 2 + limb_length_hip_to_shoulder_, 2));

      Eigen::Vector2d angular_velocity_component;
      angular_velocity_component
        << cmd_vel_msg->angular.z * std::cos(rotation_angle) * radius,
        cmd_vel_msg->angular.z * std::sin(rotation_angle) * radius;

      std::array<Eigen::Vector2d, 4> angular_deltas;
      angular_deltas[0]
        = Eigen::Vector2d(angular_velocity_component(0),
                          -angular_velocity_component(1)); // Front Left
      angular_deltas[1]
        = Eigen::Vector2d(-angular_velocity_component(0),
                          -angular_velocity_component(1)); // Front Right
      angular_deltas[2]
        = Eigen::Vector2d(angular_velocity_component(0),
                          angular_velocity_component(1)); // Back Left
      angular_deltas[3]
        = Eigen::Vector2d(-angular_velocity_component(0),
                          angular_velocity_component(1)); // Back Right

      for(size_t i = 0; i < foot_direction_vectors.size(); i++)
        {
          foot_direction_vectors[i] -= angular_deltas[i];
        }
    }

  return foot_direction_vectors;
}

std::array<Eigen::Vector2d, 4> Planner::resizeFootVelocityVectors(
  const std::array<Eigen::Vector2d, 4> &foot_direction_vectors) const
{
  double MAX_VELOCITY = this->max_step_length_ / gait_duration_time_;
  double max_velocity = foot_direction_vectors[0].norm();
  int max_vel_id = 0;
  bool all_equal = true;
  const double epsilon = 1e-6;
  // find vector of max velocity
  for(size_t i = 0; i < foot_direction_vectors.size(); i++)
    {
      double vel = foot_direction_vectors[i].norm();
      if(std::abs(vel - max_velocity) - epsilon)
        {
          all_equal = false;
        }
      if(vel > max_velocity)
        {
          max_velocity = vel;
          max_vel_id = i;
        }
    }
  // Check if the maximum of the velocities is bigger than the absolute maximum
  double velocity = max_velocity < MAX_VELOCITY ? max_velocity : MAX_VELOCITY;

  // Resize foot velocity vectors
  std::array<Eigen::Vector2d, 4> resized_foot_velocity_vectors;

  if(all_equal)
    {
      for(size_t i = 0; i < foot_direction_vectors.size(); i++)
        {
          if(foot_direction_vectors[i].norm() > epsilon)
            {
              resized_foot_velocity_vectors[i]
                = foot_direction_vectors[i].normalized() * velocity;
            }
          else
            {
              resized_foot_velocity_vectors[i] = Eigen::Vector2d::Zero();
            }
        }
    }
  else
    {
      std::array<double, 4> scaling_factors;
      double denom = foot_direction_vectors[max_vel_id].norm();

      for(size_t i = 0; i < foot_direction_vectors.size(); i++)
        {
          scaling_factors[i]
            = (denom == 0.0) ? 0.0 : foot_direction_vectors[i].norm() / denom;
        }
      for(size_t i = 0; i < foot_direction_vectors.size(); i++)
        {
          if(foot_direction_vectors[i].norm() > epsilon)
            {
              resized_foot_velocity_vectors[i]
                = foot_direction_vectors[i].normalized()
                  * (velocity * scaling_factors[i]);
            }
          else
            {
              resized_foot_velocity_vectors[i] = Eigen::Vector2d::Zero();
            }
        }
    }
  return resized_foot_velocity_vectors;
};

std::array<Eigen::Vector2d, 4> Planner::resizeFootDirectionVectors(
  const std::array<Eigen::Vector2d, 4> &foot_direction_vectors) const
{
  int max_id = 0;
  double max_length = foot_direction_vectors[0].norm();
  bool all_equal = true;
  const double epsilon = 1e-6;

  for(size_t i = 1; i < foot_direction_vectors.size(); i++)
    {
      double len = foot_direction_vectors[i].norm();
      if(std::abs(len - max_length) > epsilon)
        {
          all_equal = false;
        }
      if(len > max_length)
        {
          max_length = len;
          max_id = i;
        }
    }

  // Calculate step length
  double step_length
    = foot_direction_vectors[max_id].norm() * gait_duration_time_;
  step_length
    = step_length < max_step_length_ ? step_length : max_step_length_;

  // Resize foot direction vectors
  std::array<Eigen::Vector2d, 4> resized_foot_direction_vectors;

  if(all_equal)
    {
      for(size_t i = 0; i < foot_direction_vectors.size(); i++)
        {
          if(foot_direction_vectors[i].norm() > epsilon)
            {
              resized_foot_direction_vectors[i]
                = foot_direction_vectors[i].normalized() * (step_length / 2);
            }
          else
            {
              resized_foot_direction_vectors[i] = Eigen::Vector2d::Zero();
            }
        }
    }
  else
    {
      std::array<double, 4> scaling_factors;
      double denom = foot_direction_vectors[max_id].norm();

      for(size_t i = 0; i < foot_direction_vectors.size(); i++)
        {
          scaling_factors[i]
            = (denom == 0.0) ? 0.0 : foot_direction_vectors[i].norm() / denom;
        }

      for(size_t i = 0; i < foot_direction_vectors.size(); i++)
        {
          if(foot_direction_vectors[i].norm() > epsilon)
            {
              resized_foot_direction_vectors[i]
                = foot_direction_vectors[i].normalized()
                  * (step_length / 2 * scaling_factors[i]);
            }
          else
            {
              resized_foot_direction_vectors[i] = Eigen::Vector2d::Zero();
            }
        }
    }
  return resized_foot_direction_vectors;
}

std::array<std::vector<Eigen::Vector3d>, 4> Planner::calculateFootPos(
  const geometry_msgs::msg::PoseArray &base_pose,
  std::array<Eigen::Vector2d, 4> resized_foot_direction_vectors) const
{
  std::array<std::vector<Eigen::Vector3d>, 4> foot_target_positions;
  // Order: back -> mid_air -> front -> mid_floor -> back
  for(size_t leg_id = 0; leg_id < foot_target_positions.size(); leg_id++)
    {
      const auto &base = base_pose.poses[leg_id].position;
      Eigen::Vector3d base_pos(base.x, base.y, base.z);
      Eigen::Vector2d movement = resized_foot_direction_vectors[leg_id];
      std::vector<Eigen::Vector3d> leg_points;

      // 0
      Eigen::Vector3d p_back_floor
        = base_pos
          + Eigen::Vector3d(-movement(0) * 0.6, -movement(1) * 0.6, 0.0);
      leg_points.push_back(p_back_floor);

      // 1
      Eigen::Vector3d p_back_air
        = base_pos
          + Eigen::Vector3d(-movement(0), -movement(1), step_height_ * 0.33);
      leg_points.push_back(p_back_air);

      // 2
      Eigen::Vector3d p_mid_air
        = base_pos + Eigen::Vector3d(0.0, 0.0, step_height_);
      leg_points.push_back(p_mid_air);

      // 3
      Eigen::Vector3d p_front_air
        = base_pos
          + Eigen::Vector3d(movement(0), movement(1), step_height_ * 0.33);
      leg_points.push_back(p_front_air);

      // 4
      Eigen::Vector3d p_front_floor
        = base_pos
          + Eigen::Vector3d(movement(0) * 0.6, movement(1) * 0.6, 0.0);
      leg_points.push_back(p_front_floor);

      // 5
      Eigen::Vector3d p_front_mid_floor
        = base_pos
          + Eigen::Vector3d(movement(0) * 0.3, movement(1) * 0.3, 0.0);
      leg_points.push_back(p_front_mid_floor);

      // 6
      Eigen::Vector3d p_mid_floor = base_pos;
      leg_points.push_back(p_mid_floor);

      // 7
      Eigen::Vector3d p_back_mid_floor
        = base_pos
          + Eigen::Vector3d(-movement(0) * 0.3, -movement(1) * 0.3, 0.0);
      leg_points.push_back(p_back_mid_floor);

      // 8
      leg_points.push_back(p_back_floor);

      foot_target_positions[leg_id] = leg_points;
    }
  return foot_target_positions;
};

std::array<std::vector<Eigen::Vector3d>, 4> Planner::calculateFootVel(
  const std::array<std::vector<Eigen::Vector3d>, 4> &target_pos) const
{
  std::array<std::vector<Eigen::Vector3d>, 4> control_velocities;
  for(size_t leg_id = 0; leg_id < 4; ++leg_id)
    {
      const auto &points = target_pos[leg_id];
      std::vector<Eigen::Vector3d> leg_velocities;

      double T = 1.0;

      const auto &p_back_floor = points[0];
      const auto &p_back_air = points[1];
      const auto &p_mid_air = points[2];
      const auto &p_front_air = points[3];

      const auto &p_front_floor = points[4];
      const auto &p_front_mid_floor = points[5];
      const auto &p_mid_floor = points[6];
      const auto &p_back_mid_floor = points[7];

      Eigen::Vector3d horizontal_direction_floor
        = p_back_floor - p_front_floor;
      horizontal_direction_floor(2) = 0.0; // zero out z-component

      Eigen::Vector3d horizontal_direction_air = p_front_air - p_back_air;
      horizontal_direction_air(2) = 0.0; // zero out z-component

      Eigen::Vector3d vertical_direction_back = p_mid_air - p_back_floor;
      vertical_direction_back(0) = 0.0; // zero out x-component
      vertical_direction_back(1) = 0.0; // zero out y-component

      Eigen::Vector3d vertical_direction_front = p_front_floor - p_mid_air;
      vertical_direction_front(0) = 0.0; // zero out x-component
      vertical_direction_front(1) = 0.0; // zero out y-component

      Eigen::Vector3d v_back_floor
        = (p_back_air - p_back_mid_floor) / (4.0 * T);
      v_back_floor(2) = 0.0;
      leg_velocities.push_back(v_back_floor);

      Eigen::Vector3d v_back_air = vertical_direction_back / (2.0 * T);
      leg_velocities.push_back(v_back_air);

      Eigen::Vector3d v_mid_air = horizontal_direction_air / (2.0 * T);
      leg_velocities.push_back(v_mid_air);

      Eigen::Vector3d v_front_air = vertical_direction_front / (2.0 * T);
      leg_velocities.push_back(v_front_air);

      Eigen::Vector3d v_front_floor
        = (p_front_mid_floor - p_front_air) / (4.0 * T);
      v_front_floor(2) = 0.0;
      leg_velocities.push_back(v_front_floor);

      Eigen::Vector3d v_front_mid_floor
        = horizontal_direction_floor / (4.0 * T);
      leg_velocities.push_back(v_front_mid_floor);

      Eigen::Vector3d v_mid_floor = horizontal_direction_floor / (4.0 * T);
      leg_velocities.push_back(v_mid_floor);

      Eigen::Vector3d v_back_mid_floor
        = horizontal_direction_floor / (4.0 * T);
      leg_velocities.push_back(v_back_mid_floor);

      // loop
      leg_velocities.push_back(v_back_floor);

      control_velocities[leg_id] = leg_velocities;
    }
  return control_velocities;
};

void Planner::calculateFootPath(
  const std::array<Eigen::Vector2d, 4> &foot_direction_vectors,
  const geometry_msgs::msg::PoseArray &base_pose,
  std::array<std::vector<Eigen::Vector3d>, 4> &target_pos,
  std::array<std::vector<Eigen::Vector3d>, 4> &target_vel) const
{
  if(base_pose.poses.size() != 4)
    {
      throw std::runtime_error("Base pose does not contain 4 leg poses");
    }
  // Resize foot direction vectors
  std::array<Eigen::Vector2d, 4> resized_foot_direction_vectors;
  resized_foot_direction_vectors
    = Planner::resizeFootDirectionVectors(foot_direction_vectors);

  // Calculate 5 control points for closed gait cycle
  std::array<std::vector<Eigen::Vector3d>, 4> foot_target_positions;
  foot_target_positions
    = Planner::calculateFootPos(base_pose, resized_foot_direction_vectors);

  // Calculate velocities for smooth transitions
  std::array<std::vector<Eigen::Vector3d>, 4> control_velocities;
  control_velocities = Planner::calculateFootVel(foot_target_positions);

  target_pos = foot_target_positions;
  target_vel = control_velocities;
}

void Planner::updateStepParameters(double step_length, double step_height,
                                   double stand_height)
{
  max_step_length_ = step_length;
  step_height_ = step_height;
  stand_height_ = stand_height;
}