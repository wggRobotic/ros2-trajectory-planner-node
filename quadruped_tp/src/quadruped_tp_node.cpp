#include <cmath>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <quadruped_interfaces/srv/check_float.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/service.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <tinysplinecxx.h>
#include <vector>

using namespace std::chrono_literals;

class QuadrupedTPNode : public rclcpp::Node {
public:
  QuadrupedTPNode() : Node("quadruped_tp_node") {
    this->declare_parameter<double>("step_height", 0.05);
    this->declare_parameter<double>("step_length", 0.10);
    this->declare_parameter<double>("stand_height", 0.20);

    this->declare_parameter<double>("robot_width", 0.07);
    this->declare_parameter<double>("robot_length", 0.26);
    this->declare_parameter<double>("limb_length_hip_to_shoulder", 0.08);

    // Initialize parameter values as class attributes
    step_height_ = this->get_parameter("step_height").as_double();
    step_length_ = this->get_parameter("step_length").as_double();
    stand_height_ = this->get_parameter("stand_height").as_double();
    robot_width_ = this->get_parameter("robot_width").as_double();
    robot_length_ = this->get_parameter("robot_length").as_double();
    limb_length_hip_to_shoulder_ = this->get_parameter("limb_length_hip_to_shoulder").as_double();

    cmd_vel_sub = this->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10,
        std::bind(&QuadrupedTPNode::cmdVelCallback, this,
                  std::placeholders::_1));
    cmd_vel_msg = std::make_shared<geometry_msgs::msg::Twist>();

    gait_schedule_sub =
        this->create_subscription<std_msgs::msg::Float32MultiArray>(
            "/gait_schedule", 10,
            std::bind(&QuadrupedTPNode::gaitScheduleCallback, this,
                      std::placeholders::_1));
    gait_schedule_msg = std::make_shared<std_msgs::msg::Float32MultiArray>();

    foot_targets_pub = this->create_publisher<geometry_msgs::msg::PoseArray>(
        "/foot_contacts/mpc", 10);

    set_step_height_service =
        this->create_service<quadruped_interfaces::srv::CheckFloat>(
            "set_step_height", 
            std::bind(&QuadrupedTPNode::set_step_height, this, std::placeholders::_1, std::placeholders::_2));

    set_step_width_service =
        this->create_service<quadruped_interfaces::srv::CheckFloat>(
            "set_step_width", 
            std::bind(&QuadrupedTPNode::set_step_width, this, std::placeholders::_1, std::placeholders::_2));

    set_stand_height_service =
        this->create_service<quadruped_interfaces::srv::CheckFloat>(
            "set_stand_height", 
            std::bind(&QuadrupedTPNode::set_stand_height, this, std::placeholders::_1, std::placeholders::_2));

    timer = this->create_wall_timer(
        std::chrono::milliseconds(250),
        std::bind(&QuadrupedTPNode::timerCallback, this));
  };

private:
  void set_step_height(
      const quadruped_interfaces::srv::CheckFloat::Request::SharedPtr request,
      quadruped_interfaces::srv::CheckFloat::Response::SharedPtr response) {
    step_height_ = request->input;
    if (step_height_ > stand_height_) {
      RCLCPP_ERROR(this->get_logger(), "Step height cannot be greater than stand height.");
      response->result = false;
      return;
    }
    this->set_parameter(rclcpp::Parameter("step_height", step_height_));
    response->result = true;
    RCLCPP_INFO(this->get_logger(), "Step height set to: %f", step_height_);
  }
  void set_step_width(
      const quadruped_interfaces::srv::CheckFloat::Request::SharedPtr request,
      quadruped_interfaces::srv::CheckFloat::Response::SharedPtr response) {
    step_length_ = request->input;
    this->set_parameter(rclcpp::Parameter("step_length", step_length_));
    response->result = true;
    RCLCPP_INFO(this->get_logger(), "Step width set to: %f", step_length_);
  }
  void set_stand_height(
      const quadruped_interfaces::srv::CheckFloat::Request::SharedPtr request,
      quadruped_interfaces::srv::CheckFloat::Response::SharedPtr response) {
    stand_height_ = request->input;
    if (stand_height_ < step_height_) {
      RCLCPP_ERROR(this->get_logger(), "Stand height cannot be less than step height.");
      response->result = false;
      return;
    }
    this->set_parameter(rclcpp::Parameter("stand_height", stand_height_));
    response->result = true;
    RCLCPP_INFO(this->get_logger(), "Stand height set to: %f", stand_height_);
  }

  struct Vector2D {
    double x;
    double y;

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
    double x;
    double y;
    double z;

    double length() const { return std::sqrt(x * x + y * y + z * z); }
  };

  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
    if (cmd_vel_msg->linear.x == msg->linear.x &&
        cmd_vel_msg->linear.y == msg->linear.y &&
        cmd_vel_msg->angular.z == msg->angular.z) {
      // No change in command velocity, do not update
      return;
    } else {
      geometry_msgs::msg::PoseArray base_pose = generateBasePosition();
      std::array<Vector2D, 4> foot_direction_vectors =
          calculateFootDirectionVectors(msg);
      std::array<std::array<Vector3D, 5>, 4> foot_target_positions =
          calculateFootTargetPositions(foot_direction_vectors, base_pose);
      generateSplines(foot_target_positions);

      cmd_vel_msg = msg;
    }
  }

  void
  gaitScheduleCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
    geometry_msgs::msg::PoseArray foot_targets;
    foot_targets.header.stamp = this->now();

    for (size_t leg_id = 0; leg_id < splines.size(); ++leg_id) {
      tinyspline::real u = static_cast<tinyspline::real>(msg->data[leg_id]);
      std::vector<tinyspline::real> result = splines[leg_id].eval(u).result();

      geometry_msgs::msg::Pose pose;
      pose.position.x = result[0];
      pose.position.y = result[1];
      pose.position.z = result[2];
      foot_targets.poses.push_back(pose);
    }

    foot_targets_pub->publish(foot_targets);
    foot_targets.poses.clear();

    gait_schedule_msg = msg;
  }

  geometry_msgs::msg::PoseArray generateBasePosition() {
    geometry_msgs::msg::PoseArray foot_targets;
    foot_targets.header.stamp = this->now();
    foot_targets.header.frame_id = "base_link";

    geometry_msgs::msg::Pose pose_fl;
    pose_fl.position.x = robot_length_ / 2 + 0.025;
    pose_fl.position.y = robot_width_ / 2 + limb_length_hip_to_shoulder_ + 0.025;
    pose_fl.position.z = -stand_height_;
    foot_targets.poses.push_back(pose_fl);

    geometry_msgs::msg::Pose pose_fr;
    pose_fr.position.x = robot_length_ / 2 + 0.025;
    pose_fr.position.y = -robot_width_ / 2 - limb_length_hip_to_shoulder_ - 0.025;
    pose_fr.position.z = -stand_height_;
    foot_targets.poses.push_back(pose_fr);

    geometry_msgs::msg::Pose pose_bl;
    pose_bl.position.x = -robot_length_ / 2;
    pose_bl.position.y = robot_width_ / 2 + limb_length_hip_to_shoulder_ + 0.025;
    pose_bl.position.z = -stand_height_;
    foot_targets.poses.push_back(pose_bl);

    geometry_msgs::msg::Pose pose_br;
    pose_br.position.x = -robot_length_ / 2;
    pose_br.position.y = -robot_width_ / 2 - limb_length_hip_to_shoulder_ - 0.025;
    pose_br.position.z = -stand_height_;
    foot_targets.poses.push_back(pose_br);

    return foot_targets;
  }

  std::array<Vector2D, 4> calculateFootDirectionVectors(
      const geometry_msgs::msg::Twist::SharedPtr cmd_vel_msg) {
    // Calculate Foot Direction Vector based on the twist message
    std::array<Vector2D, 4> foot_direction_vectors;

    for (size_t i = 0; i < foot_direction_vectors.size(); i++) {
      foot_direction_vectors[i].x = cmd_vel_msg->linear.x;
      foot_direction_vectors[i].y = cmd_vel_msg->linear.y;
    }

    if (cmd_vel_msg->angular.z != 0.0) {
      double rotation_angle = std::atan2(
          robot_width_ / 2 + limb_length_hip_to_shoulder_, robot_length_ / 2);
      double radius =
          std::sqrt(std::pow(robot_length_ / 2, 2) +
                    std::pow(robot_width_ / 2 + limb_length_hip_to_shoulder_, 2));
      double delta_x =
          cmd_vel_msg->angular.z * std::cos(rotation_angle) * radius;
      double delta_y =
          cmd_vel_msg->angular.z * std::sin(rotation_angle) * radius;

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

  std::array<std::array<Vector3D, 5>, 4> calculateFootTargetPositions(
      const std::array<Vector2D, 4> foot_direction_vectors,
      const geometry_msgs::msg::PoseArray base_pose) {
    // Calculate foot target positions based on the foot direction vectors
    // Define foot target positions for each leg: [start, mid (lifted), end]
    std::array<std::array<Vector3D, 5>, 4> foot_target_positions{};

    // Check if the foot direction vectors have the same length
    if (foot_direction_vectors.size() != 4 || base_pose.poses.size() != 4) {
      RCLCPP_ERROR(this->get_logger(), "Foot direction vectors or base pose "
                                       "does not have the correct size.");
      return {};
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

    if (all_equal) {
      // All vectors have (almost) the same length
      // Do something if needed

      for (size_t i = 0; i < foot_direction_vectors.size(); i++) {
        resized_foot_direction_vectors[i] =
            foot_direction_vectors[i].rescale(step_length_ / 2);
      }
    } else {
      // max_id is the index of the vector with the maximum length

      std::array<double, 4> scaling_factors;
      for (size_t i = 0; i < foot_direction_vectors.size(); i++) {
        scaling_factors[i] = foot_direction_vectors[i].length() /
                             foot_direction_vectors[max_id].length();
      }

      for (size_t i = 0; i < foot_direction_vectors.size(); i++) {
        resized_foot_direction_vectors[i] = foot_direction_vectors[i].rescale(
            step_length_ / 2 * scaling_factors[i]);
      }
    }
    for (size_t leg_id = 0; leg_id < foot_target_positions.size(); leg_id++) {
      foot_target_positions[leg_id][0] = {
          // Start of support phase
          base_pose.poses[leg_id].position.x +
              resized_foot_direction_vectors[leg_id].x,
          base_pose.poses[leg_id].position.y +
              resized_foot_direction_vectors[leg_id].y,
          base_pose.poses[leg_id].position.z};

      foot_target_positions[leg_id][1] = {// Midpoint of support phase
                                          base_pose.poses[leg_id].position.x,
                                          base_pose.poses[leg_id].position.y,
                                          base_pose.poses[leg_id].position.z};

      foot_target_positions[leg_id][2] = {
          // End of support phase / Start of swing phase
          base_pose.poses[leg_id].position.x -
              resized_foot_direction_vectors[leg_id].x,
          base_pose.poses[leg_id].position.y -
              resized_foot_direction_vectors[leg_id].y,
          base_pose.poses[leg_id].position.z};

      foot_target_positions[leg_id][3] = {
          // Midpoint of swing phase
          base_pose.poses[leg_id].position.x,
          base_pose.poses[leg_id].position.y,
          base_pose.poses[leg_id].position.z + step_height_};

      foot_target_positions[leg_id][4] = {
          // End of swing phase
          base_pose.poses[leg_id].position.x +
              resized_foot_direction_vectors[leg_id].x,
          base_pose.poses[leg_id].position.y +
              resized_foot_direction_vectors[leg_id].y,
          base_pose.poses[leg_id].position.z};
    }

    return foot_target_positions;
  }

  void generateSplines(
      const std::array<std::array<Vector3D, 5>, 4> &foot_target_positions) {
    splines.clear();
    for (size_t leg_id = 0; leg_id < foot_target_positions.size(); ++leg_id) {
      // Prepare control points for this leg
      std::vector<tinyspline::real> ctrlp;
      for (const auto &pt : foot_target_positions[leg_id]) {
        ctrlp.push_back(pt.x);
        ctrlp.push_back(pt.y);
        ctrlp.push_back(pt.z);
      }

      // Create a cubic spline with 5 control points in 3D
      tinyspline::BSpline spline =
          tinyspline::BSpline::interpolateCubicNatural(ctrlp, 3); // 3D points

      splines.push_back(spline);
    }
  }

  void timerCallback() {}

  // Parameter attributes
  double step_height_;
  double step_length_;
  double stand_height_;
  double robot_width_;
  double robot_length_;
  double limb_length_hip_to_shoulder_;

  rclcpp::TimerBase::SharedPtr timer;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr
      gait_schedule_sub;
  std_msgs::msg::Float32MultiArray::SharedPtr gait_schedule_msg;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub;
  geometry_msgs::msg::Twist::SharedPtr cmd_vel_msg;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr foot_targets_pub;
  std::vector<tinyspline::BSpline> splines;
  rclcpp::Service<quadruped_interfaces::srv::CheckFloat>::SharedPtr
      set_step_height_service;
  rclcpp::Service<quadruped_interfaces::srv::CheckFloat>::SharedPtr
      set_step_width_service;
  rclcpp::Service<quadruped_interfaces::srv::CheckFloat>::SharedPtr
      set_stand_height_service;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<QuadrupedTPNode>());
  rclcpp::shutdown();
  return 0;
}