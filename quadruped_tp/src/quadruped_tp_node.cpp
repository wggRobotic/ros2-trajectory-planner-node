#include <quadruped_tp/quadruped_tp_node.hpp>

using namespace std::chrono_literals;

// Implementiere den Konstruktor außerhalb der Klassendeklaration
QuadrupedTPNode::QuadrupedTPNode() : Node("quadruped_tp_node") {
  this->declare_parameter<double>("step_height", 0.035);
  this->declare_parameter<double>("max_step_length", 0.10);
  this->declare_parameter<double>("stand_height", 0.18);
  this->declare_parameter<double>("gait_duration_time", 1.5);
  this->declare_parameter<double>("robot_width", 0.07);
  this->declare_parameter<double>("robot_length", 0.26);
  this->declare_parameter<double>("limb_length_hip_to_shoulder", 0.08);

  robot_width_ = this->get_parameter("robot_width").as_double();
  robot_length_ = this->get_parameter("robot_length").as_double();
  limb_length_hip_to_shoulder_ =
      this->get_parameter("limb_length_hip_to_shoulder").as_double();

  // Read step parameters and construct Calculator helper
  step_height_ = this->get_parameter("step_height").as_double();
  max_step_length_ = this->get_parameter("max_step_length").as_double();
  stand_height_ = this->get_parameter("stand_height").as_double();
  gait_duration_time_ = this->get_parameter("gait_duration_time").as_double();

  planner_ = std::make_unique<Planner>(
      robot_length_, robot_width_, limb_length_hip_to_shoulder_,
      max_step_length_, step_height_, stand_height_, gait_duration_time_);

  trajectory_ = std::make_unique<Trajectory>();

  // Initialize parameter values as class attributes
  cmd_vel_sub = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      std::bind(&QuadrupedTPNode::cmdVelCallback, this, std::placeholders::_1));
  cmd_vel_msg = std::make_shared<geometry_msgs::msg::Twist>();

  gait_schedule_sub =
      this->create_subscription<std_msgs::msg::Float32MultiArray>(
          "/gait_schedule", 10,
          std::bind(&QuadrupedTPNode::gaitScheduleCallback, this,
                    std::placeholders::_1));
  gait_schedule_msg = std::make_shared<std_msgs::msg::Float32MultiArray>();

  foot_targets_pub = this->create_publisher<geometry_msgs::msg::PoseArray>(
      "/foot_contacts/mpc", 10);

  multi_dof_foot_targets_pub =
      this->create_publisher<trajectory_msgs::msg::MultiDOFJointTrajectory>(
          "/multi_dof_foot_contacts/mpc", 10);

  activate_give_paw_srv = this->create_service<std_srvs::srv::SetBool>(
      "/activate_paw", std::bind(&QuadrupedTPNode::activatePawCallback, this,
                                 std::placeholders::_1, std::placeholders::_2));

  locomotion_activated = true;

  timer =
      this->create_wall_timer(std::chrono::milliseconds(2500),
                              std::bind(&QuadrupedTPNode::timerCallback, this));
  foot_targets_pub->publish(planner_->generateBasePosition());
};

void QuadrupedTPNode::activatePawCallback(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
  if (request->data) {
    locomotion_activated = false;
    foot_targets_pub->publish(generateGivePawPosition());
    // sit down and get paw
  } else {
    locomotion_activated = true;
    // return to std position and walk
  }
  response->message = true;
}

void QuadrupedTPNode::cmdVelCallback(
    const geometry_msgs::msg::Twist::SharedPtr msg) {
  if (cmd_vel_msg->linear.x == msg->linear.x &&
      cmd_vel_msg->linear.y == msg->linear.y &&
      cmd_vel_msg->angular.z == msg->angular.z) {
    // No change in command velocity, do not update
    return;
  } else {
    // Fetch any updated step parameters
    step_height_ = this->get_parameter("step_height").as_double();
    max_step_length_ = this->get_parameter("max_step_length").as_double();
    stand_height_ = this->get_parameter("stand_height").as_double();

    if (planner_) {
      planner_->updateStepParameters(max_step_length_, step_height_,
                                        stand_height_);
    }

    // Generate base positions and foot direction vectors using Calculator
    geometry_msgs::msg::PoseArray base_pose =
        planner_->generateBasePosition();
    base_pose.header.stamp = this->now();

    std::array<Eigen::Vector2d, 4> foot_direction_vectors =
        planner_->calculateFootDirectionVectors(msg);

    // Calculator returns 3 control points per leg
    std::array<std::array<Eigen::Vector3d, 3>, 4> foot_target_positions;
    try {
      foot_target_positions = planner_->calculateFootTargetPositions(
          foot_direction_vectors, base_pose);
    } catch (const std::exception &e) {
      RCLCPP_ERROR(this->get_logger(), "Calculator error: %s", e.what());
      return;
    }

    // Convert array to vector for dynamic trajectory generation
    std::vector<std::vector<Eigen::Vector3d>> control_points;
    std::vector<std::vector<Eigen::Vector3d>> control_velocities;
    
    for (size_t leg_id = 0; leg_id < 4; ++leg_id) {
      std::vector<Eigen::Vector3d> leg_points;
      std::vector<Eigen::Vector3d> leg_velocities;
      
      for (size_t pt = 0; pt < 3; ++pt) {
        leg_points.push_back(foot_target_positions[leg_id][pt]);
        
        // Calculate v_mid for smooth transitions
        if (pt == 0) {
          // First point: zero velocity
          leg_velocities.push_back(Eigen::Vector3d::Zero());
        } else if (pt == 2) {
          // Last point: zero velocity
          leg_velocities.push_back(Eigen::Vector3d::Zero());
        } else {
          // Middle point: v_mid = (next - prev) / 2T for smooth connection
          double T = 1.0;
          Eigen::Vector3d v_mid = (foot_target_positions[leg_id][2] - foot_target_positions[leg_id][0]) / (2.0 * T);
          leg_velocities.push_back(v_mid);
        }
      }
      
      control_points.push_back(leg_points);
      control_velocities.push_back(leg_velocities);
    }

    trajectory_->generateSplines(control_points, control_velocities);

    cmd_vel_msg = msg;
  }
}

void QuadrupedTPNode::gaitScheduleCallback(
    const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
  if (!locomotion_activated) {
    return;
  }
  geometry_msgs::msg::PoseArray foot_targets;
  trajectory_msgs::msg::MultiDOFJointTrajectory multi_dof_foot_targets;
  trajectory_msgs::msg::MultiDOFJointTrajectoryPoint p;
  multi_dof_foot_targets.header.stamp = this->now();
  multi_dof_foot_targets.joint_names = {"FL","FR","BL","BR"};
  foot_targets.header.stamp = this->now();

  // Evaluate trajectory using trajectory object
  if (!trajectory_->hasSplinesGenerated()) {
    return;
  }

  for (size_t leg_id = 0; leg_id < 4; ++leg_id) {
    if (leg_id >= msg->data.size())
      continue;
    
    double u = static_cast<double>(msg->data[leg_id]);
    
    Eigen::Vector3d position = trajectory_->evaluatePosition(leg_id, u);
    Eigen::Vector3d velocity = trajectory_->evaluateVelocity(leg_id, u);
    Eigen::Vector3d acceleration = trajectory_->evaluateAcceleration(leg_id, u);

    geometry_msgs::msg::Pose pose;
    pose.position.x = position(0);
    pose.position.y = position(1);
    pose.position.z = position(2);
    foot_targets.poses.push_back(pose);

    geometry_msgs::msg::Transform tf;
    tf.translation.x = position(0);
    tf.translation.y = position(1);
    tf.translation.z = position(2);

    geometry_msgs::msg::Twist tw_vel;
    tw_vel.linear.x = velocity(0);
    tw_vel.linear.y = velocity(1);
    tw_vel.linear.z = velocity(2);

    geometry_msgs::msg::Twist tw_acc;
    tw_acc.linear.x = acceleration(0);
    tw_acc.linear.y = acceleration(1);
    tw_acc.linear.z = acceleration(2);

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

geometry_msgs::msg::PoseArray QuadrupedTPNode::generateGivePawPosition() {
  geometry_msgs::msg::PoseArray foot_targets;
  foot_targets.header.stamp = this->now();
  foot_targets.header.frame_id = "base_link";

  geometry_msgs::msg::Pose pose_fl;
  pose_fl.position.x = 0.34;
  pose_fl.position.y = 0.10;
  pose_fl.position.z = -0.10;
  foot_targets.poses.push_back(pose_fl);

  geometry_msgs::msg::Pose pose_fr;
  pose_fr.position.x = 0.10;
  pose_fr.position.y = -0.02;
  pose_fr.position.z = -0.26;
  foot_targets.poses.push_back(pose_fr);

  geometry_msgs::msg::Pose pose_bl;
  pose_bl.position.x = -0.07;
  pose_bl.position.y = 0.10;
  pose_bl.position.z = -0.16;
  foot_targets.poses.push_back(pose_bl);

  geometry_msgs::msg::Pose pose_br;
  pose_br.position.x = -0.07;
  pose_br.position.y = -0.10;
  pose_br.position.z = -0.16;
  foot_targets.poses.push_back(pose_br);

  return foot_targets;
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<QuadrupedTPNode>());
  rclcpp::shutdown();
  return 0;
}