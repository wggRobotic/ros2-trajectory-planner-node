#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <vector>
#include <cmath>
#include <tinysplinecxx.h>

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
        this->declare_parameter<double>("limb_length_hip_to_shoulder", 0.08);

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

    struct Vector2D
    {
        double x;
        double y;

        double length() const
        {
            return std::sqrt(x * x + y * y);
        }

        Vector2D rescale(double new_length) const
        {
            double current_length = length();
            if (current_length == 0.0)
            {
                return {0.0, 0.0};
            }
            double scale = new_length / current_length;
            return {x * scale, y * scale};
        }
    };

    struct Vector3D
    {
        double x;
        double y;
        double z;

        double length() const
        {
            return std::sqrt(x * x + y * y + z * z);
        }
    };

    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        cmd_vel_msg = msg;
    }

    void gaitScheduleCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
    {
        gait_schedule_msg = msg;
    }

    geometry_msgs::msg::PoseArray generateBasePosition()
    {
        double limb_length_hip_to_shoulder = this->get_parameter("limb_length_hip_to_shoulder").as_double();
        double robot_length = this->get_parameter("robot_length").as_double();
        double robot_width = this->get_parameter("robot_width").as_double();
        double stand_height = this->get_parameter("stand_height").as_double();

        geometry_msgs::msg::PoseArray foot_targets;
        foot_targets.header.stamp = this->now();
        foot_targets.header.frame_id = "base_link";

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

        geometry_msgs::msg::Pose pose_bl;
        pose_bl.position.x = -robot_length / 2;
        pose_bl.position.y = robot_width / 2 + limb_length_hip_to_shoulder;
        pose_bl.position.z = -stand_height;
        foot_targets.poses.push_back(pose_bl);

        geometry_msgs::msg::Pose pose_br;
        pose_br.position.x = -robot_length / 2;
        pose_br.position.y = -robot_width / 2 - limb_length_hip_to_shoulder;
        pose_br.position.z = -stand_height;
        foot_targets.poses.push_back(pose_br);

        return foot_targets;
    }

    

    std::array<Vector2D, 4> calculateFootDirectionVectors(const geometry_msgs::msg::Twist::SharedPtr cmd_vel_msg)
    {
        // Calculate Foot Direction Vector based on the twist message
        std::array<Vector2D, 4> foot_direction_vectors;
        double robot_length = this->get_parameter("robot_length").as_double();
        double robot_width = this->get_parameter("robot_width").as_double();
        double limb_length_hip_to_shoulder = this->get_parameter("limb_length_hip_to_shoulder").as_double();

        for (size_t i = 0; i < foot_direction_vectors.size(); i++)
        {
            foot_direction_vectors[i].x = cmd_vel_msg->linear.x;
            foot_direction_vectors[i].y = cmd_vel_msg->linear.y;
        }

        if (cmd_vel_msg->angular.z != 0.0)
        {
            double rotation_angle = std::atan2(robot_width / 2 + limb_length_hip_to_shoulder, robot_length / 2);
            double radius = std::sqrt(std::pow(robot_length / 2, 2) + std::pow(robot_width / 2 + limb_length_hip_to_shoulder, 2));
            double delta_x = cmd_vel_msg->angular.z * std::cos(rotation_angle) * radius;
            double delta_y = cmd_vel_msg->angular.z * std::sin(rotation_angle) * radius;

            for (size_t i = 0; i < foot_direction_vectors.size(); i++)
            {
                switch (i)
                {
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

    std::array<std::array<Vector3D, 3>, 4> calculateFootTargetPositions(const std::array<Vector2D, 4> foot_direction_vectors, const geometry_msgs::msg::PoseArray base_pose)
    {
        // Calculate foot target positions based on the foot direction vectors
        double step_height = this->get_parameter("step_height").as_double();
        double step_length = this->get_parameter("step_length").as_double();
        // Define foot target positions for each leg: [start, mid (lifted), end]
        std::array<std::array<Vector3D, 3>, 4> foot_target_positions{};

        // Check if the foot direction vectors have the same length
        if (foot_direction_vectors.size() != 4 || base_pose.poses.size() != 4)
        {
            RCLCPP_ERROR(this->get_logger(), "Foot direction vectors or base pose does not have the correct size.");
            return{};
        }

        int max_id = 0;
        double max_length = foot_direction_vectors[0].length();
        bool all_equal = true;
        const double epsilon = 1e-6; // Tolerance for floating point comparison
        std::array<Vector2D, 4> resized_foot_direction_vectors;

        for (size_t i = 1; i < foot_direction_vectors.size(); i++)
        {
            double len = foot_direction_vectors[i].length();
            if (std::abs(len - max_length) > epsilon)
            {
                all_equal = false;
            }
            if (len > max_length)
            {
                max_length = len;
                max_id = i;
            }
        }

        if (all_equal)
        {
            // All vectors have (almost) the same length
            // Do something if needed

            for (size_t i = 0; i < foot_direction_vectors.size(); i++)
            {
                resized_foot_direction_vectors[i] = foot_direction_vectors[i].rescale(step_length / 2);
            }
        }
        else
        {
            // max_id is the index of the vector with the maximum length

            std::array<double, 4> scaling_factors;
            for (size_t i = 0; i < foot_direction_vectors.size(); i++)
            {
                scaling_factors[i] = foot_direction_vectors[i].length() / foot_direction_vectors[max_id].length();
            }

            for (size_t i = 0; i < foot_direction_vectors.size(); i++)
            {
                resized_foot_direction_vectors[i] = foot_direction_vectors[i].rescale(step_length / 2 * scaling_factors[i]);
            }
        }
        for (size_t leg_id = 0; leg_id < foot_target_positions.size(); leg_id++)
        {
            foot_target_positions[leg_id][0] = {
                base_pose.poses[leg_id].position.x + resized_foot_direction_vectors[leg_id].x,
                base_pose.poses[leg_id].position.y + resized_foot_direction_vectors[leg_id].y,
                base_pose.poses[leg_id].position.z
            };

            foot_target_positions[leg_id][1] = {
                base_pose.poses[leg_id].position.x + resized_foot_direction_vectors[leg_id].x,
                base_pose.poses[leg_id].position.y + resized_foot_direction_vectors[leg_id].y,
                base_pose.poses[leg_id].position.z + step_height
            };

            foot_target_positions[leg_id][2] = {
                base_pose.poses[leg_id].position.x + resized_foot_direction_vectors[leg_id].x,
                base_pose.poses[leg_id].position.y + resized_foot_direction_vectors[leg_id].y,
                base_pose.poses[leg_id].position.z 
            };
        }

        return foot_target_positions;
    }

    void generateSplines(std::array<std::array<Vector3D, 3>, 4> foot_target_positions){

        std::array<std::vector<tsReal>, 4> data;
        for (size_t leg_id = 0; leg_id < foot_target_positions.size(); leg_id++)
        {
            for (size_t point_id = 0; point_id < foot_target_positions[leg_id].size(); point_id++)
            {
                data[leg_id].push_back(foot_target_positions[leg_id][point_id].x);
                data[leg_id].push_back(foot_target_positions[leg_id][point_id].y);
                data[leg_id].push_back(foot_target_positions[leg_id][point_id].z);
            }
        }

        // Generate splines for each leg based on the foot target positions
        splines.clear();
        for (size_t leg_id = 0; leg_id < foot_target_positions.size(); leg_id++)
        {
            tsBSpline spline;
            tsStatus status;

            
            
            if (status.code != TS_SUCCESS)
            {
                RCLCPP_ERROR(this->get_logger(), "Error generating spline for leg %zu: %s", leg_id, status.message);
                continue;
            }

            splines.push_back(spline);
        }


    }

    void timerCallback()
    {
        RCLCPP_INFO(this->get_logger(), "Publishing foot targets");
        geometry_msgs::msg::PoseArray base_pose = generateBasePosition();
        geometry_msgs::msg::Twist::SharedPtr cmd_vel_test_msg = std::make_shared<geometry_msgs::msg::Twist>();
        cmd_vel_test_msg->linear.x = 0.00;
        cmd_vel_test_msg->linear.y = 0.00;
        cmd_vel_test_msg->angular.z = 0.05;
        std::array<Vector2D, 4> foot_direction_vectors = calculateFootDirectionVectors(cmd_vel_test_msg);
        geometry_msgs::msg::PoseArray foot_targets;
        foot_targets.header.stamp = this->now();

        for (size_t i = 0; i < base_pose.poses.size(); i++)
        {
            geometry_msgs::msg::Pose foot_pose = base_pose.poses[i];
            foot_pose.position.x += foot_direction_vectors[i].x;
            foot_pose.position.y += foot_direction_vectors[i].y;
            foot_targets.poses.push_back(foot_pose);
        }

        foot_targets_pub->publish(foot_targets);
    }

    rclcpp::TimerBase::SharedPtr timer;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr gait_schedule_sub;
    std_msgs::msg::Float32MultiArray::SharedPtr gait_schedule_msg;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub;
    geometry_msgs::msg::Twist::SharedPtr cmd_vel_msg;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr foot_targets_pub;
    std::vector<tsBSpline> splines;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<QuadrupedTPNode>());
    rclcpp::shutdown();
    return 0;
}