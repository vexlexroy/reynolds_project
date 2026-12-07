#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <Eigen/Dense>
#include<vector>
#include <cmath>

class NavigationNode : public rclcpp::Node
{
public:
    NavigationNode() : rclcpp::Node("navigation_node")
    {
        _robot_cmd_vel_pub = create_publisher<geometry_msgs::msg::Twist>("/robot_0/cmd_vel", 10);

        _goal_pose_sub = create_subscription<geometry_msgs::msg::PoseStamped>(
            "/goal_pose", 10,
            [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
                    this->goal_pose_callback(msg);
        });

        _robot_odometry_sub = create_subscription<nav_msgs::msg::Odometry>(
            "/robot_0/odom", 10,
            [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
                    this->odometry_callback(msg);
        });

        control_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() { this->velocity_callback(); });
        last_update_time_ = this->get_clock()->now();
    }

    void velocity_callback()
    {
        auto current_time = this->get_clock()->now();
        double dt = (current_time - last_update_time_).seconds();
        last_update_time_ = current_time;

        Eigen::Vector2d velocity_command(
            commanded_velocity.linear.x + acceleration.x() * dt, 
            commanded_velocity.linear.y + acceleration.y() * dt
        );

        commanded_velocity.linear.x = velocity_command.x();
        commanded_velocity.linear.y = velocity_command.y();

        _robot_cmd_vel_pub->publish(commanded_velocity);
    }

    void goal_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        RCLCPP_INFO(get_logger(), "Received goal pose");
        
        goal_pose = Eigen::Vector2d(msg->pose.position.x, msg->pose.position.y);
        has_goal = true;
    }

    void odometry_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        if (!has_goal)
            return; 
        
        Eigen::Vector2d robot_pose{msg->pose.pose.position.x, msg->pose.pose.position.y};

        Eigen::Vector2d robot_to_goal_vec = goal_pose - robot_pose;
        double distance_to_goal = robot_to_goal_vec.norm();

        if (distance_to_goal < 1e-5 || std::isnan(distance_to_goal))
            return;

        double desired_velocity_magnitude = 1.0 * std::min(1.0, distance_to_goal / 3.0);
        auto desired_velocity = desired_velocity_magnitude * robot_to_goal_vec / distance_to_goal;

        acceleration = desired_velocity - Eigen::Vector2d{msg->twist.twist.linear.x, msg->twist.twist.linear.y};
    }

private:
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr _robot_cmd_vel_pub;

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr _goal_pose_sub;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr _robot_odometry_sub;
    
    Eigen::Vector2d goal_pose;
    bool has_goal;

    Eigen::Vector2d acceleration;

    rclcpp::Time last_update_time_;
    rclcpp::TimerBase::SharedPtr control_timer_;

    geometry_msgs::msg::Twist commanded_velocity;
};


int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<NavigationNode>());
    rclcpp::shutdown();
    return 0;
}