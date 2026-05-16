#include "geometry_msgs/msg/pose.hpp"
#include "quadruped_tp/dynamic_trajectory.hpp"
#include <Eigen/Geometry>
#include <Eigen/src/Core/Matrix.h>
#include <cstddef>
#include <memory>
#include <quadruped_tp/quadruped_tp_node.hpp>
#include <tf2/convert.hpp>
#include <vector>
#include <tf2_eigen/tf2_eigen.hpp>

using namespace std::chrono_literals;

// Implementiere den Konstruktor außerhalb der Klassendeklaration
QuadrupedTPNode::QuadrupedTPNode() : Node("quadruped_tp_node")
{
  this->declare_parameter<bool>("com control",false);
  this->declare_parameter<double>("step_height", 0.035);
  this->declare_parameter<double>("max_step_length", 0.10);
  this->declare_parameter<double>("stand_height", 0.18);
  this->declare_parameter<double>("gait_duration_time", 1.5);
  this->declare_parameter<double>("robot_width", 0.07);
  this->declare_parameter<double>("robot_length", 0.26);
  this->declare_parameter<double>("limb_length_hip_to_shoulder", 0.065);

  robot_width_ = this->get_parameter("robot_width").as_double();
  robot_length_ = this->get_parameter("robot_length").as_double();
  limb_length_hip_to_shoulder_
    = this->get_parameter("limb_length_hip_to_shoulder").as_double();

  // Read step parameters and construct Calculator helper
  step_height_ = this->get_parameter("step_height").as_double();
  max_step_length_ = this->get_parameter("max_step_length").as_double();
  stand_height_ = this->get_parameter("stand_height").as_double();
  gait_duration_time_ = this->get_parameter("gait_duration_time").as_double();

  planner_ = std::make_unique<Planner>(
    robot_length_, robot_width_, limb_length_hip_to_shoulder_,
    max_step_length_, step_height_, stand_height_, gait_duration_time_);

  trajectory_ = std::make_unique<QuinticTrajectory>();

  // Initialize parameter values as class attributes
  cmd_vel_sub = this->create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel", 10,
    std::bind(&QuadrupedTPNode::cmdVelCallback, this, std::placeholders::_1));
  cmd_vel_msg = std::make_shared<geometry_msgs::msg::Twist>();

  body_pose_sub = this->create_subscription<geometry_msgs::msg::Pose>(
    "/body_pose", 10,
    std::bind(&QuadrupedTPNode::bodyPoseCallback, this,
              std::placeholders::_1));
  body_pose_msg = std::make_shared<geometry_msgs::msg::Pose>();
  body_pose_msg->orientation.w = 1.0;

  gait_schedule_sub
    = this->create_subscription<std_msgs::msg::Float32MultiArray>(
      "/gait_schedule", 10,
      std::bind(&QuadrupedTPNode::gaitScheduleCallback, this,
                std::placeholders::_1));
  gait_schedule_msg = std::make_shared<std_msgs::msg::Float32MultiArray>();

  foot_targets_pub = this->create_publisher<geometry_msgs::msg::PoseArray>(
    "/foot_contacts/mpc", 10);

  multi_dof_foot_targets_pub
    = this->create_publisher<trajectory_msgs::msg::MultiDOFJointTrajectory>(
      "/multi_dof_foot_contacts/mpc", 10);

  activate_locomotion_srv = this->create_service<std_srvs::srv::SetBool>(
    "/activate_locomotion",
    std::bind(&QuadrupedTPNode::activateLocomotionCallback, this,
              std::placeholders::_1, std::placeholders::_2));

  locomotion_activated = true;

  timer = this->create_wall_timer(
    std::chrono::milliseconds(2500),
    std::bind(&QuadrupedTPNode::timerCallback, this));
  foot_targets_pub->publish(planner_->generateBasePosition());
};

void QuadrupedTPNode::activateLocomotionCallback(
  const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
  std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
  if(request->data)
    {
      locomotion_activated = true;
    }
  else
    {
      locomotion_activated = false;
    }

  response->message = true;
}

void QuadrupedTPNode::bodyPoseCallback(
  const geometry_msgs::msg::Pose::SharedPtr msg)
{
  this->body_pose_msg = msg;
}

void QuadrupedTPNode::cmdVelCallback(
  const geometry_msgs::msg::Twist::SharedPtr msg)
{
  geometry_msgs::msg::PoseArray base_pose = planner_->generateBasePosition();
  base_pose.header.stamp = this->now();

  if(cmd_vel_msg->linear.x == msg->linear.x
     && cmd_vel_msg->linear.y == msg->linear.y
     && cmd_vel_msg->angular.z == msg->angular.z)
    {
      // No change in command velocity, do not update
      return;
    }
  else
    {
      if(msg->linear.x == 0.0 && msg->linear.y == 0.0 && msg->angular.z == 0.0){
        // callculation of a Trajectory without veloicity causes NAN
        return;
      }
      // Fetch any updated step parameters
      step_height_ = this->get_parameter("step_height").as_double();
      max_step_length_ = this->get_parameter("max_step_length").as_double();
      stand_height_ = this->get_parameter("stand_height").as_double();

      if(planner_)
        {
          planner_->updateStepParameters(max_step_length_, step_height_,
                                         stand_height_);
        }

      // Generate base positions and foot direction vectors using Planner

      std::array<Eigen::Vector2d, 4> foot_direction_vectors
        = planner_->calculateFootDirectionVectors(msg);

      foot_direction_vectors = planner_->resizeFootVelocityVectors(foot_direction_vectors);
      

      d_trajectory_.clear();
      for(size_t leg_ix = 0; leg_ix < 4; leg_ix++)
        {
          d_trajectory_.push_back(
            DynamicTrajectory(0.001, 0.1, 0.0, step_height_, 150.0,
                              foot_direction_vectors[leg_ix]));

          d_trajectory_[leg_ix].calculate_coeffs();
        }

      // Planner returns 5 control points per leg: back -> mid_air -> front ->
      // mid_floor -> back u = 0.0-0.5: Swing phase (in air) u = 0.5-1.0:
      // Stance phase (ground contact)
      // std::array<std::vector<Eigen::Vector3d>, 4> control_points;
      // std::array<std::vector<Eigen::Vector3d>, 4> control_velocities;

      // try
      //   {
      //     planner_->calculateFootPath(foot_direction_vectors, base_pose,
      //                                      control_points,
      //                                      control_velocities);
      //   }
      // catch(const std::exception &e)
      //   {
      //     RCLCPP_ERROR(this->get_logger(), "Planner error: %s", e.what());
      //     return;
      //   }

      // trajectory_->generateSplines(control_points, control_velocities);

      cmd_vel_msg = msg;
    }
}

void QuadrupedTPNode::gaitScheduleCallback(
  const std_msgs::msg::Float32MultiArray::SharedPtr msg)
{
  if(!locomotion_activated)
    {
      return;
    }
    geometry_msgs::msg::PoseArray foot_targets;
    trajectory_msgs::msg::MultiDOFJointTrajectory multi_dof_foot_targets;
  trajectory_msgs::msg::MultiDOFJointTrajectoryPoint p;
  multi_dof_foot_targets.header.stamp = this->now();
  multi_dof_foot_targets.joint_names = {"FL", "FR", "BL", "BR"};
  foot_targets.header.stamp = this->now();

  // Evaluate trajectory using trajectory object
  // if(!trajectory_->hasSplinesGenerated())
  //   {
  //     return;
  //   }
  // if(d_trajectory_.empty())
  // {
  //   std::cout << "no trajectory \n";
  //   return;
  // }
  
  geometry_msgs::msg::PoseArray base_pose = planner_->generateBasePosition();
  base_pose.header.stamp = this->now();

  Eigen::Quaterniond body_quat(
    body_pose_msg->orientation.w,
    body_pose_msg->orientation.x,
    body_pose_msg->orientation.y,
    body_pose_msg->orientation.z);

  if(body_quat.norm() == 0.0)
    {
      body_quat = Eigen::Quaterniond::Identity();
    }
  else
    {
      body_quat.normalize();
    }

  const Eigen::Matrix3d body_rotation = body_quat.toRotationMatrix();
  const Eigen::Vector3d body_translation(
    body_pose_msg->position.x,
    body_pose_msg->position.y,
    body_pose_msg->position.z
  );
  std::vector<Eigen::Vector3d> foot_positions_body;
  std::vector<Eigen::Vector3d> foot_velocitys;
  std::vector<Eigen::Vector3d> foot_accelerations;

  for(size_t leg_id = 0; leg_id < 4; ++leg_id)
    {
      if(leg_id >= msg->data.size())
        continue;

      double u = static_cast<double>(msg->data[leg_id]);
      Eigen::Vector3d position(0,0,0);
      Eigen::Vector3d velocity(0,0,0);
      Eigen::Vector3d acceleration(0,0,0);    
  
      if(!d_trajectory_.empty()){
        d_trajectory_[leg_id].get_state(u, position, velocity, acceleration);
      }

      // trajectory_->getState(leg_id, u, position, velocity, acceleration);
      // base_pose.poses.at(leg_id).position.x
      Eigen::Vector3d foot_position_body(
        base_pose.poses.at(leg_id).position.x + position(0),
        base_pose.poses.at(leg_id).position.y + position(1),
        base_pose.poses.at(leg_id).position.z + position(2)
      );
      foot_positions_body.push_back(foot_position_body);
      foot_accelerations.push_back(acceleration);
      foot_velocitys.push_back(velocity);
    }

  for (size_t leg_id = 0; leg_id < 4; ++leg_id) {
    Eigen::Vector3d foot_position_world
    = body_rotation * foot_positions_body[leg_id] + body_translation;
    Eigen::Vector3d foot_velocity_world = body_rotation* foot_velocitys[leg_id];
    Eigen::Vector3d foot_acceleration_world = body_rotation* foot_accelerations[leg_id];

      geometry_msgs::msg::Pose pose;
      pose.position = tf2::toMsg(foot_position_world);
      foot_targets.poses.push_back(pose);

      geometry_msgs::msg::Transform tf;
      tf.translation = tf2::toMsg2(foot_position_world);

      geometry_msgs::msg::Twist tw_vel;
      tw_vel.linear = tf2::toMsg2(foot_velocity_world);
      
      geometry_msgs::msg::Twist tw_acc;
      tw_acc.linear = tf2::toMsg2(foot_acceleration_world);
      
      p.transforms.push_back(tf);
      p.velocities.push_back(tw_vel);
      p.accelerations.push_back(tw_acc);
    }
    multi_dof_foot_targets.points.push_back(p);

  foot_targets_pub->publish(foot_targets);
  foot_targets.poses.clear();

  multi_dof_foot_targets_pub->publish(multi_dof_foot_targets);
  multi_dof_foot_targets.points.clear();

  gait_schedule_msg = msg;
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<QuadrupedTPNode>());
  rclcpp::shutdown();
  return 0;
}