#include <cmath>
#include <vector>
#include <memory>
#include <array>
#include <algorithm>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <quadruped_interfaces/srv/check_float.hpp>

#include <quadruped_tp/calculator.hpp>

using namespace std::chrono_literals;

class QuadrupedTPNode : public rclcpp::Node {
public:
  QuadrupedTPNode();  // Deklariere nur den Konstruktor hier

private:
  // Member variables
  double step_height_;
  double step_length_;
  double stand_height_;
  double robot_width_;
  double robot_length_;
  double limb_length_hip_to_shoulder_;

  rclcpp::TimerBase::SharedPtr timer;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr gait_schedule_sub;
  std_msgs::msg::Float32MultiArray::SharedPtr gait_schedule_msg;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub;
  geometry_msgs::msg::Twist::SharedPtr cmd_vel_msg;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr foot_targets_pub;
  std::unique_ptr<Calculator> calculator_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr activate_give_paw_srv;
  geometry_msgs::msg::PoseArray::SharedPtr give_paw_msg;
  bool locomotion_activated;

  // Spline types and storage
  using SegmentCoeffs = std::array<std::array<double, 4>, 3>;
  std::vector<std::vector<SegmentCoeffs>> splines;

  // Member functions
  void activatePawCallback(const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                          std::shared_ptr<std_srvs::srv::SetBool::Response> response);
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
  void gaitScheduleCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg);
  void timerCallback() {}
  geometry_msgs::msg::PoseArray generateGivePawPosition();
  void generateSplines(const std::array<std::array<Calculator::Vector3D, 3>, 4> &foot_target_positions);
  std::array<double,4> computeSplineCoefficents(double start, double goal, double derivative_of_start, double time);
  std::array<double,4> computeCubicWithVel(double p0, double v0, double pT, double vT, double T);
};

// Implementiere den Konstruktor außerhalb der Klassendeklaration
QuadrupedTPNode::QuadrupedTPNode() : Node("quadruped_tp_node") {
  this->declare_parameter<double>("step_height", 0.05);
  this->declare_parameter<double>("step_length", 0.10);
  this->declare_parameter<double>("stand_height", 0.20);
  this->declare_parameter<double>("robot_width", 0.07);
  this->declare_parameter<double>("robot_length", 0.26);
  this->declare_parameter<double>("limb_length_hip_to_shoulder", 0.08);

  robot_width_ = this->get_parameter("robot_width").as_double();
  robot_length_ = this->get_parameter("robot_length").as_double();

  limb_length_hip_to_shoulder_ =
      this->get_parameter("limb_length_hip_to_shoulder").as_double();

  // Read step parameters and construct Calculator helper
  step_height_ = this->get_parameter("step_height").as_double();
  step_length_ = this->get_parameter("step_length").as_double();
  stand_height_ = this->get_parameter("stand_height").as_double();

  calculator_ = std::make_unique<Calculator>(robot_length_, robot_width_,
                                             limb_length_hip_to_shoulder_,
                                             step_length_, step_height_,
                                             stand_height_);

  // Initialize parameter values as class attributes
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

  activate_give_paw_srv = this->create_service<std_srvs::srv::SetBool>(
      "/activate_paw",
      std::bind(&QuadrupedTPNode::activatePawCallback, this,
                std::placeholders::_1, std::placeholders::_2));

  locomotion_activated = true;

  timer = this->create_wall_timer(
      std::chrono::milliseconds(2500),
      std::bind(&QuadrupedTPNode::timerCallback, this));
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

void QuadrupedTPNode::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
  if (cmd_vel_msg->linear.x == msg->linear.x &&
      cmd_vel_msg->linear.y == msg->linear.y &&
      cmd_vel_msg->angular.z == msg->angular.z) {
    // No change in command velocity, do not update
    return;
  } else {
    // Fetch any updated step parameters
    step_height_ = this->get_parameter("step_height").as_double();
    step_length_ = this->get_parameter("step_length").as_double();
    stand_height_ = this->get_parameter("stand_height").as_double();

    if (calculator_) {
      calculator_->updateStepParameters(step_length_, step_height_,
                                       stand_height_);
    }

    // Generate base positions and foot direction vectors using Calculator
    geometry_msgs::msg::PoseArray base_pose = calculator_->generateBasePosition();
    base_pose.header.stamp = this->now();

    std::array<Calculator::Vector2D, 4> foot_direction_vectors =
        calculator_->calculateFootDirectionVectors(msg);

    // Calculator returns 3 control points per leg
    std::array<std::array<Calculator::Vector3D, 3>, 4> foot_target_positions;
    try {
      foot_target_positions =
          calculator_->calculateFootTargetPositions(foot_direction_vectors,
                                                    base_pose);
    } catch (const std::exception &e) {
      RCLCPP_ERROR(this->get_logger(), "Calculator error: %s", e.what());
      return;
    }

    generateSplines(foot_target_positions);

    cmd_vel_msg = msg;
  }
}

void QuadrupedTPNode::gaitScheduleCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
  if (!locomotion_activated) {
    return;
  }
  geometry_msgs::msg::PoseArray foot_targets;
  foot_targets.header.stamp = this->now();

  // Evaluate our piecewise cubic splines
  for (size_t leg_id = 0; leg_id < splines.size(); ++leg_id) {
    if (leg_id >= msg->data.size()) continue;
    double u = static_cast<double>(msg->data[leg_id]);
    u = std::clamp(u, 0.0, 1.0);

    const auto &leg_segments = splines[leg_id];
    if (leg_segments.empty()) continue;
    // Now we have num_points segments
    size_t num_segments = leg_segments.size(); 
    double scaled = u * static_cast<double>(num_segments);
    size_t seg_idx = static_cast<size_t>(std::floor(scaled));
    if (seg_idx >= num_segments) seg_idx = num_segments - 1;
    double t_local = scaled - static_cast<double>(seg_idx);

    const auto &coeffs = leg_segments[seg_idx];
    double t = t_local;
    double t2 = t * t;
    double t3 = t2 * t;

    geometry_msgs::msg::Pose pose;
    pose.position.x = coeffs[0][0] + coeffs[0][1] * t + coeffs[0][2] * t2 + coeffs[0][3] * t3;
    pose.position.y = coeffs[1][0] + coeffs[1][1] * t + coeffs[1][2] * t2 + coeffs[1][3] * t3;
    pose.position.z = coeffs[2][0] + coeffs[2][1] * t + coeffs[2][2] * t2 + coeffs[2][3] * t3;
    foot_targets.poses.push_back(pose);
  }

  foot_targets_pub->publish(foot_targets);
  foot_targets.poses.clear();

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

void QuadrupedTPNode::generateSplines(
  const std::array<std::array<Calculator::Vector3D, 3>, 4> &foot_target_positions) 
{
    splines.clear();
    const size_t num_segments = 3; // hinten->mitte, mitte->vorne, vorne->hinten

    for (size_t leg_id = 0; leg_id < foot_target_positions.size(); ++leg_id) {
        std::vector<SegmentCoeffs> leg_segs;
        leg_segs.reserve(num_segments);

        const auto &p0 = foot_target_positions[leg_id][0]; // hinten
        const auto &p1 = foot_target_positions[leg_id][1]; // mitte
        const auto &p2 = foot_target_positions[leg_id][2]; // vorne

        double T = 1.0;

        // mittlere Geschwindigkeit für glatte Verbindung (Schwungphase)
        Calculator::Vector3D v_mid {
            (p2.x - p0.x) / (2.0 * T),
            (p2.y - p0.y) / (2.0 * T),
            (p2.z - p0.z) / (2.0 * T)
        };

        // === Segment 0: hinten -> mitte (aufsteigen)
        {
            SegmentCoeffs seg{};
            auto cx = computeCubicWithVel(
              
              
              .x, 0.0, p1.x, v_mid.x, T);
            auto cy = computeCubicWithVel(p0.y, 0.0, p1.y, v_mid.y, T);
            auto cz = computeCubicWithVel(p0.z, 0.0, p1.z, v_mid.z, T);
            for (size_t k = 0; k < 4; ++k) {
                seg[0][k] = cx[k];
                seg[1][k] = cy[k];
                seg[2][k] = cz[k];
            }
            leg_segs.push_back(seg);
        }

        // === Segment 1: mitte -> vorne (absteigen)
        {
            SegmentCoeffs seg{};
            auto cx = computeCubicWithVel(p1.x, v_mid.x, p2.x, 0.0, T);
            auto cy = computeCubicWithVel(p1.y, v_mid.y, p2.y, 0.0, T);
            auto cz = computeCubicWithVel(p1.z, v_mid.z, p2.z, 0.0, T);
            for (size_t k = 0; k < 4; ++k) {
                seg[0][k] = cx[k];
                seg[1][k] = cy[k];
                seg[2][k] = cz[k];
            }
            leg_segs.push_back(seg);
        }

        // === Segment 2: vorne -> hinten (Bodeninterpolation)
        {
            SegmentCoeffs seg{};
            // Sanfte Rückbewegung mit fast konstantem z
            double ground_v = (p0.x - p2.x) / T;  // lineare Rückrichtung
            auto cx = computeCubicWithVel(p2.x, ground_v, p0.x, 0.0, T);
            auto cy = computeCubicWithVel(p2.y, 0.0, p0.y, 0.0, T);
            // Z bleibt fast konstant auf Bodenniveau
            auto cz = computeCubicWithVel(p2.z, 0.0, p0.z, 0.0, T);
            for (size_t k = 0; k < 4; ++k) {
                seg[0][k] = cx[k];
                seg[1][k] = cy[k];
                seg[2][k] = cz[k];
            }
            leg_segs.push_back(seg);
        }

        splines.push_back(std::move(leg_segs));
    }
}




std::array<double,4> QuadrupedTPNode::computeSplineCoefficents(
    double start,double goal,double derivative_of_start,double time){
    std::array<double,4> solution;
    // p(t) = a0 + a1 t + a2 t^2 + a3 t^3, with t in [0,T]
    // constraints: p(0)=start, p'(0)=derivative_of_start, p(T)=goal, p'(T)=0 (we assume zero derivative at end here)
    // For simplicity we set T=time and solve for a2,a3 assuming p'(T)=0:
    double T = time;
    solution[0] = start;
    solution[1] = derivative_of_start;
    double d = goal - start;
    // a2 and a3 chosen so that p(T)=goal and p'(T)=0
    solution[2] = (3.0 * d / (T*T)) - (2.0 * derivative_of_start / T);
    solution[3] = (-2.0 * d / (T*T*T)) - (1.0 * derivative_of_start / (T*T));
    return solution;
  }
std::array<double,4> QuadrupedTPNode::computeCubicWithVel(
    double p0, double v0, double pT, double vT, double T)
{
    std::array<double,4> a{};
    a[0] = p0;
    a[1] = v0;
    double d = pT - p0 - v0*T;
    a[2] = (3*d - (vT - v0)*T) / (T*T);
    a[3] = ((vT - v0)*T - 2*d) / (T*T*T);
    return a;
}

  


int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<QuadrupedTPNode>());
  rclcpp::shutdown();
  return 0;
}