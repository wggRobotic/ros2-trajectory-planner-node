#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <vector>
#include <cmath>

using namespace std::chrono_literals;

class QuadrupedTPNode : public rclcpp::Node
{
public:
    QuadrupedTPNode() : Node("quadruped_tp_node")
    {
        this->declare_parameter<double>("step_height", 0.05);
        this->declare_parameter<double>("step_length", 0.10);
        this->declare_parameter<double>("robot_width", 0.07);
        this->declare_parameter<double>("robot_length", 0.26);
        this->declare_parameter<double>("stand_height", 0.165);

        cmd_vel_sub = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10,
            std::bind(&QuadrupedTPNode::cmdVelCallback, this, std::placeholders::_1));
        cmd_vel_msg = std::make_shared<geometry_msgs::msg::Twist>();

        gait_schedule_sub = this->create_subscription<std_msgs::msg::Float32MultiArray>(
            "/gait_schedule", 10, std::bind(&QuadrupedTPNode::gaitScheduleCallback, this, std::placeholders::_1));
        gait_schedule_msg = std::make_shared<std_msgs::msg::Float32MultiArray>();

        foot_targets_pub = this->create_publisher<geometry_msgs::msg::PoseArray>("/foot_contacts/mpc", 10);

        timer = this->create_wall_timer(
            std::chrono::milliseconds(250),
            std::bind(&QuadrupedTPNode::timerCallback, this));
    };

private:
    rclcpp::TimerBase::SharedPtr timer_;

    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        cmd_vel_msg = msg;
    }

    void gaitScheduleCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
    {
        gait_schedule_msg = msg;
    }

    void timerCallback()
    {
        RCLCPP_INFO(this->get_logger(), "Publishing foot targets");
        geometry_msgs::msg::PoseArray foot_targets;
        foot_targets.header.stamp = this->now();
        foot_targets.header.frame_id = "base_link";
        double step_height = this->get_parameter("step_height").as_double();
        double step_length = this->get_parameter("step_length").as_double();
        double robot_width = this->get_parameter("robot_width").as_double();
        double robot_length = this->get_parameter("robot_length").as_double();
        double stand_height = this->get_parameter("stand_height").as_double();
        double limb_length_hip_to_shoulder = 0.08;

        geometry_msgs::msg::Pose pose_fl;
        pose_fl.position.x = robot_length / 2;
        pose_fl.position.y = robot_width / 2 + limb_length_hip_to_shoulder;
        pose_fl.position.z = -stand_height;
        foot_targets.poses.push_back(pose_fl);

        geometry_msgs::msg::Pose pose_fr;
        pose_fr.position.x = robot_length / 2;
        pose_fr.position.y = -robot_width / 2 - limb_length_hip_to_shoulder;
        pose_fr.position.z = -stand_height;
        foot_targets.poses.push_back(pose_fr);

        geometry_msgs::msg::Pose pose_hl;
        pose_hl.position.x = -robot_length / 2;
        pose_hl.position.y = robot_width / 2 + limb_length_hip_to_shoulder;
        pose_hl.position.z = -stand_height;
        foot_targets.poses.push_back(pose_hl);

        geometry_msgs::msg::Pose pose_hr;
        pose_hr.position.x = -robot_length / 2;
        pose_hr.position.y = -robot_width / 2 - limb_length_hip_to_shoulder;
        pose_hr.position.z = -stand_height;
        foot_targets.poses.push_back(pose_hr);
        foot_targets_pub->publish(foot_targets);
    }

    rclcpp::TimerBase::SharedPtr timer;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr gait_schedule_sub;
    std_msgs::msg::Float32MultiArray::SharedPtr gait_schedule_msg;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub;
    geometry_msgs::msg::Twist::SharedPtr cmd_vel_msg;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr foot_targets_pub;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<QuadrupedTPNode>());
    rclcpp::shutdown();
    return 0;
}