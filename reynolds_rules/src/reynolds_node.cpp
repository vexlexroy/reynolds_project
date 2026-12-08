#include <rclcpp/rclcpp.hpp>
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "reynolds_rules/msg/acceleration2_d.hpp"

#include <Eigen/Dense>

#include <vector>
#include <string>
#include <limits>
#include <queue>
#include <functional>
#include <cmath>

/*
    ros2 topic pub /robot_0/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.6, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
*/

class ReynoldsNode : public rclcpp::Node
{
public:
    ReynoldsNode() : Node("reynolds_node")
    {
        RCLCPP_INFO(this->get_logger(), "Reynolds Node has been started.");

        declare_parameter<int>("num_robots", 10);
        declare_parameter<double>("FOV", 360.0);
        declare_parameter<double>("neighbour_radius", 0.3);
        declare_parameter<std::vector<double>>("weights", {1.0, 1.0, 1.0, 1.0, 1.0});
        declare_parameter<double>("max_acceleration", 1.0);
        declare_parameter<double>("max_velocity", 1.0);
        declare_parameter<double>("R", 3.0);
        declare_parameter<double>("clearance", 0.5);
        declare_parameter<double>("clearance_penalty", 5.0);
        declare_parameter<double>("lookahead", 0.5);

        get_parameter("num_robots", num_robots_);
        get_parameter("FOV", FOV_);
        get_parameter("neighbour_radius", neighbour_radius_);
        get_parameter("weights", weights_);
        get_parameter("max_acceleration", max_acceleration_);
        get_parameter("max_velocity", max_velocity_);
        get_parameter("R", R_);
        get_parameter("clearance", clearance_);
        get_parameter("clearance_penalty", clearance_penalty_);
        get_parameter("lookahead", lookahead_);

        odometry_subscriptions_.reserve(num_robots_);
        velocity_publishers_.reserve(num_robots_);
        positions_.resize(num_robots_);
        velocities_.resize(num_robots_);
        received_odoms_.resize(num_robots_, false);
        commanded_velocities_.resize(num_robots_);

        for (int i = 0; i < num_robots_; i++)
        {

            std::string odometry_topic = "/robot_" + std::to_string(i) + "/odom";
            std::string velocity_topic = "/robot_" + std::to_string(i) + "/cmd_vel";

            velocity_publishers_.push_back(
                this->create_publisher<geometry_msgs::msg::Twist>(velocity_topic, 10)
            );

            odometry_subscriptions_.push_back(
                this->create_subscription<nav_msgs::msg::Odometry>(
                odometry_topic, 10,
                [this, i](const nav_msgs::msg::Odometry::SharedPtr msg) {
                    this->odometry_callback(i, msg);
                }));
        }

        acceleration_alignment_robot_0_pub_ = this->create_publisher<reynolds_rules::msg::Acceleration2D>("acceleration_alignment_robot_0", 10);
        acceleration_cohesion_robot_0_pub_ = this->create_publisher<reynolds_rules::msg::Acceleration2D>("acceleration_cohesion_robot_0", 10);
        acceleration_separation_robot_0_pub_ = this->create_publisher<reynolds_rules::msg::Acceleration2D>("acceleration_separation_robot_0", 10);
        acceleration_total_robot_0_pub_ = this->create_publisher<reynolds_rules::msg::Acceleration2D>("acceleration_total_robot_0", 10);

        acceleration_alignment_robot_1_pub_ = this->create_publisher<reynolds_rules::msg::Acceleration2D>("acceleration_alignment_robot_1", 10);
        acceleration_cohesion_robot_1_pub_ = this->create_publisher<reynolds_rules::msg::Acceleration2D>("acceleration_cohesion_robot_1", 10);
        acceleration_separation_robot_1_pub_ = this->create_publisher<reynolds_rules::msg::Acceleration2D>("acceleration_separation_robot_1", 10);
        acceleration_total_robot_1_pub_ = this->create_publisher<reynolds_rules::msg::Acceleration2D>("acceleration_total_robot_1", 10);

        goal_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            "/goal_pose", 10,
            [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
                    this->goal_pose_callback(msg);
        });

        map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/map", 
            rclcpp::QoS(1).transient_local().reliable(),
            [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
                    this->map_callback(msg);
        });

        control_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() { this->control_loop(); });
        last_update_time_ = this->get_clock()->now();
    }

    void control_loop()
    {
        auto current_time = this->get_clock()->now();
        double dt = (current_time - last_update_time_).seconds();
        last_update_time_ = current_time;

        double half_fov = FOV_ * M_PI / 180.0 / 2.0;

        for (int i = 0; i < num_robots_; i++)
        {   
            if (!received_odoms_[i]) {
                continue;
            }

            double heading_angle = std::atan2(velocities_[i].linear.y, velocities_[i].linear.x);
            bool has_heading = std::hypot(velocities_[i].linear.x, velocities_[i].linear.y) > 1e-3;

            // RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
            // "robot %d: speed %.4f, heading %.2f rad", i, std::hypot(velocities_[i].linear.x, velocities_[i].linear.y), heading_angle);

            std::vector<int> neighbours;

            Eigen::Vector2d separation_accel{0.0, 0.0};
            Eigen::Vector2d alignment_accel{0.0, 0.0};
            Eigen::Vector2d cohesion_accel{0.0, 0.0};
            Eigen::Vector2d navigation_accel{0.0, 0.0};
            Eigen::Vector2d obstacle_avoidance_accel{0.0, 0.0};
            
            // separtion
            for (int j = 0; j < num_robots_; j++)
            {
                if (i != j && received_odoms_[j])
                {
                    Eigen::Vector2d ji_vec = Eigen::Vector2d(positions_[j].position.x, positions_[j].position.y) - Eigen::Vector2d(positions_[i].position.x, positions_[i].position.y);
                    double distance = ji_vec.norm();
                    if (distance < neighbour_radius_)
                    {
                        double neighbour_angle = std::atan2(
                            ji_vec.y(),
                            ji_vec.x()
                        );

                        double angle_diff = std::atan2(
                            std::sin(neighbour_angle - heading_angle),
                            std::cos(neighbour_angle - heading_angle)
                        );

                        if (std::abs(angle_diff) > half_fov && has_heading)
                            continue;

                        neighbours.push_back(j);
                        separation_accel -= ji_vec / (distance*distance);
                    }
                }
            }
            

            // alignment
            for (int neighbour_id : neighbours) {
                alignment_accel += Eigen::Vector2d(
                    velocities_[neighbour_id].linear.x - velocities_[i].linear.x, 
                    velocities_[neighbour_id].linear.y - velocities_[i].linear.y
                );
            }

            // cohesion
            for (int neighbour_id : neighbours) {
                cohesion_accel += Eigen::Vector2d(
                    positions_[neighbour_id].position.x - positions_[i].position.x,
                    positions_[neighbour_id].position.y - positions_[i].position.y
                );
            }

            if (!neighbours.empty()) {
                separation_accel = weights_[0] * separation_accel / neighbours.size();
                alignment_accel = weights_[1] * alignment_accel / neighbours.size();
                cohesion_accel = weights_[2] * cohesion_accel / neighbours.size();
            } 


            // navigation
            // Smjer prema cilju uzima se iz navigacijskog polja (najkraci put oko
            // prepreka). Ako polje nije dostupno, robot ide ravno prema cilju.
            Eigen::Vector2d nav_dir{0.0, 0.0};
            if (has_goal_)
            {
                Eigen::Vector2d robot_pose{positions_[i].position.x, positions_[i].position.y};
                Eigen::Vector2d robot_vel{velocities_[i].linear.x, velocities_[i].linear.y};

                double distance_to_goal = (goal_pose_ - robot_pose).norm();
                Eigen::Vector2d target = goal_pose_;

                if (has_field_)
                {
                    double path_distance = 0.0;
                    if (field_target(robot_pose, target, path_distance))
                        distance_to_goal = path_distance;
                }

                Eigen::Vector2d to_target = target - robot_pose;
                double to_target_norm = to_target.norm();

                if (to_target_norm > 1e-5 && !std::isnan(to_target_norm))
                {
                    nav_dir = to_target / to_target_norm;
                    double desired_velocity_magnitude = max_velocity_ * std::min(1.0, distance_to_goal / R_);
                    navigation_accel = weights_[3] * (desired_velocity_magnitude * nav_dir - robot_vel);
                }
                else
                {
                    navigation_accel = -weights_[3] * robot_vel;
                }
            }


            // obstacle avoidance
            if (has_map_)
            {
                Eigen::Vector2d robot_pose{positions_[i].position.x, positions_[i].position.y};

                const int robot_col = static_cast<int>(std::floor((robot_pose.x() - map_origin_x_) / map_resolution_));
                const int robot_row = static_cast<int>(std::floor((robot_pose.y() - map_origin_y_) / map_resolution_));
                const int k = static_cast<int>(std::ceil(1.0 / map_resolution_));

                double closest_distance = std::numeric_limits<double>::infinity();
                Eigen::Vector2d closest_point{0.0, 0.0};

                for (int row = std::max(0, robot_row - k); row <= std::min(map_height_ - 1, robot_row + k); ++row)
                {
                    for (int col = std::max(0, robot_col - k); col <= std::min(map_width_ - 1, robot_col + k); ++col)
                    {
                        if (!occupancy_map_(row, col))
                            continue;

                        Eigen::Vector2d cell_centre{
                            map_origin_x_ + (col + 0.5) * map_resolution_,
                            map_origin_y_ + (row + 0.5) * map_resolution_
                        };

                        double d = (robot_pose - cell_centre).norm();
                        if (d < closest_distance)
                        {
                            closest_distance = d;
                            closest_point = cell_centre;
                        }
                    }
                }

                if (closest_distance < 1.0)
                {
                    const Eigen::Vector2d n = (robot_pose - closest_point).normalized();
                    Eigen::Vector2d t{-n.y(), n.x()};
                    // tangencijalna komponenta usmjerena je u smjeru kretanja prema cilju
                    if (nav_dir.norm() > 0.0 && t.dot(nav_dir) < 0.0)
                        t = -t;
                    obstacle_avoidance_accel = weights_[4] * (1.0 - closest_distance) * (n + t);
                }
            }


            Eigen::Vector2d total_accel = separation_accel + alignment_accel + cohesion_accel + navigation_accel + obstacle_avoidance_accel;
            if (total_accel.norm() > max_acceleration_)
                total_accel *= max_acceleration_ / total_accel.norm();
            
            Eigen::Vector2d velocity_command(
                commanded_velocities_[i].linear.x + total_accel.x() * dt, 
                commanded_velocities_[i].linear.y + total_accel.y() * dt
            );

            if (velocity_command.norm() > max_velocity_)
                velocity_command *= max_velocity_ / velocity_command.norm();

            commanded_velocities_[i].linear.x = velocity_command.x();
            commanded_velocities_[i].linear.y = velocity_command.y();

            if (i == 0)
            {
                publish_acceleration(acceleration_separation_robot_0_pub_, separation_accel);
                publish_acceleration(acceleration_alignment_robot_0_pub_, alignment_accel);
                publish_acceleration(acceleration_cohesion_robot_0_pub_, cohesion_accel);
                publish_acceleration(acceleration_total_robot_0_pub_, total_accel);
            }
            else if (i == 1)
            {
                publish_acceleration(acceleration_separation_robot_1_pub_, separation_accel);
                publish_acceleration(acceleration_alignment_robot_1_pub_, alignment_accel);
                publish_acceleration(acceleration_cohesion_robot_1_pub_, cohesion_accel);
                publish_acceleration(acceleration_total_robot_1_pub_, total_accel);
            }
        }

        for (int i = 0; i < num_robots_; i++)
        {
            velocity_publishers_[i]->publish(commanded_velocities_[i]);
        }
    }

    void publish_acceleration(rclcpp::Publisher<reynolds_rules::msg::Acceleration2D>::SharedPtr publisher, const Eigen::Vector2d& accel)
    {
        reynolds_rules::msg::Acceleration2D msg;
        msg.x = accel.x();
        msg.y = accel.y();
        publisher->publish(msg);
    }

    void odometry_callback(int robot_id, const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        positions_[robot_id] = msg->pose.pose;
        velocities_[robot_id] = msg->twist.twist;
        received_odoms_[robot_id] = true;
    }

    void goal_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        RCLCPP_INFO(get_logger(), "Received goal pose");
        
        Eigen::Vector2d new_goal(msg->pose.position.x, msg->pose.position.y);
        if (has_goal_ && has_field_ && (new_goal - goal_pose_).norm() < 1e-3)
            return;

        goal_pose_ = new_goal;
        has_goal_ = true;
        compute_navigation_field();
    }

    void map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
    {
        RCLCPP_INFO(get_logger(), "Received map with size: %d x %d, resolution: %f", msg->info.width, msg->info.height, msg->info.resolution);
        
        has_map_ = true;

        map_width_ = msg->info.width;
        map_height_ = msg->info.height;
        map_resolution_ = msg->info.resolution;

        map_origin_x_ = msg->info.origin.position.x;
        map_origin_y_ = msg->info.origin.position.y;

        occupancy_map_.resize(map_height_, map_width_);

        for (int y = 0; y < map_height_; ++y)
        {
            for (int x = 0; x < map_width_; ++x)
            {
                int index = y * map_width_ + x;
                occupancy_map_(y, x) = msg->data[index] == 100;
            }
        }

        if (has_goal_)
            compute_navigation_field();
    }

    // Navigacijsko polje: za svaku slobodnu celiju mape duljina najkraceg puta
    // do cilja oko prepreka (Dijkstra). Celije blizu prepreka imaju vecu cijenu,
    // pa put drzi razmak od zidova.
    void compute_navigation_field()
    {
        has_field_ = false;
        if (!has_map_ || !has_goal_)
            return;

        const int W = map_width_;
        const int H = map_height_;
        const int N = W * H;
        const double INF = std::numeric_limits<double>::infinity();
        static const int DR[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
        static const int DC[8] = {-1, 0, 1, -1, 1, -1, 0, 1};

        using QE = std::pair<double, int>;

        // 1) udaljenost svake celije od najblize prepreke (do 'clearance')
        std::vector<double> clear(N, INF);
        std::priority_queue<QE, std::vector<QE>, std::greater<QE>> pq;
        for (int r = 0; r < H; ++r)
            for (int c = 0; c < W; ++c)
                if (occupancy_map_(r, c))
                {
                    clear[r * W + c] = 0.0;
                    pq.push({0.0, r * W + c});
                }

        while (!pq.empty())
        {
            auto [d, idx] = pq.top();
            pq.pop();
            if (d > clear[idx] || d > clearance_)
                continue;
            int r = idx / W, c = idx % W;
            for (int k = 0; k < 8; ++k)
            {
                int nr = r + DR[k], nc = c + DC[k];
                if (nr < 0 || nr >= H || nc < 0 || nc >= W)
                    continue;
                double step = map_resolution_ * ((DR[k] != 0 && DC[k] != 0) ? M_SQRT2 : 1.0);
                int ni = nr * W + nc;
                if (d + step < clear[ni])
                {
                    clear[ni] = d + step;
                    pq.push({clear[ni], ni});
                }
            }
        }

        // 2) duljina puta do cilja
        goal_col_ = static_cast<int>(std::floor((goal_pose_.x() - map_origin_x_) / map_resolution_));
        goal_row_ = static_cast<int>(std::floor((goal_pose_.y() - map_origin_y_) / map_resolution_));
        if (goal_row_ < 0 || goal_row_ >= H || goal_col_ < 0 || goal_col_ >= W)
        {
            RCLCPP_WARN(get_logger(), "Goal is outside the map, using straight-line navigation.");
            return;
        }

        field_.assign(N, INF);
        int g = goal_row_ * W + goal_col_;
        field_[g] = 0.0;
        pq.push({0.0, g});

        while (!pq.empty())
        {
            auto [d, idx] = pq.top();
            pq.pop();
            if (d > field_[idx])
                continue;
            int r = idx / W, c = idx % W;
            for (int k = 0; k < 8; ++k)
            {
                int nr = r + DR[k], nc = c + DC[k];
                if (nr < 0 || nr >= H || nc < 0 || nc >= W)
                    continue;
                if (occupancy_map_(nr, nc))
                    continue;
                int ni = nr * W + nc;
                double step = map_resolution_ * ((DR[k] != 0 && DC[k] != 0) ? M_SQRT2 : 1.0);
                double cl = std::min(clear[ni], clearance_);
                double penalty = 1.0 + clearance_penalty_ * (clearance_ - cl) / clearance_;
                double nd = d + step * penalty;
                if (nd < field_[ni])
                {
                    field_[ni] = nd;
                    pq.push({nd, ni});
                }
            }
        }

        has_field_ = true;
        RCLCPP_INFO(get_logger(), "Navigation field computed.");
    }

    // Tocka na putu prema cilju udaljena oko 'lookahead' od robota.
    bool field_target(const Eigen::Vector2d& pos, Eigen::Vector2d& target, double& path_distance)
    {
        const int W = map_width_;
        const int H = map_height_;
        int c = static_cast<int>(std::floor((pos.x() - map_origin_x_) / map_resolution_));
        int r = static_cast<int>(std::floor((pos.y() - map_origin_y_) / map_resolution_));
        if (r < 0 || r >= H || c < 0 || c >= W || !std::isfinite(field_[r * W + c]))
            return false;

        path_distance = field_[r * W + c];

        int steps = std::max(1, static_cast<int>(std::ceil(lookahead_ / map_resolution_)));
        for (int s = 0; s < steps; ++s)
        {
            int br = r, bc = c;
            double best = field_[r * W + c];
            for (int dr = -1; dr <= 1; ++dr)
                for (int dc = -1; dc <= 1; ++dc)
                {
                    int nr = r + dr, nc = c + dc;
                    if ((dr == 0 && dc == 0) || nr < 0 || nr >= H || nc < 0 || nc >= W)
                        continue;
                    double v = field_[nr * W + nc];
                    if (v < best)
                    {
                        best = v;
                        br = nr;
                        bc = nc;
                    }
                }
            if (br == r && bc == c)
                break;
            r = br;
            c = bc;
        }

        if (r == goal_row_ && c == goal_col_)
            target = goal_pose_;
        else
            target = Eigen::Vector2d{map_origin_x_ + (c + 0.5) * map_resolution_,
                                     map_origin_y_ + (r + 0.5) * map_resolution_};
        return true;
    }


private:
    int num_robots_;
    double FOV_;
    double neighbour_radius_;
    std::vector<double> weights_;
    double max_acceleration_;
    double max_velocity_;
    rclcpp::Time last_update_time_;
    double R_;

    std::vector<rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr> odometry_subscriptions_;
    std::vector<rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr> velocity_publishers_;
    rclcpp::TimerBase::SharedPtr control_timer_;

    rclcpp::Publisher<reynolds_rules::msg::Acceleration2D>::SharedPtr acceleration_separation_robot_0_pub_;
    rclcpp::Publisher<reynolds_rules::msg::Acceleration2D>::SharedPtr acceleration_alignment_robot_0_pub_;
    rclcpp::Publisher<reynolds_rules::msg::Acceleration2D>::SharedPtr acceleration_cohesion_robot_0_pub_;
    rclcpp::Publisher<reynolds_rules::msg::Acceleration2D>::SharedPtr acceleration_total_robot_0_pub_;

    rclcpp::Publisher<reynolds_rules::msg::Acceleration2D>::SharedPtr acceleration_separation_robot_1_pub_;
    rclcpp::Publisher<reynolds_rules::msg::Acceleration2D>::SharedPtr acceleration_alignment_robot_1_pub_;
    rclcpp::Publisher<reynolds_rules::msg::Acceleration2D>::SharedPtr acceleration_cohesion_robot_1_pub_;
    rclcpp::Publisher<reynolds_rules::msg::Acceleration2D>::SharedPtr acceleration_total_robot_1_pub_;

    std::vector<geometry_msgs::msg::Pose> positions_;
    std::vector<geometry_msgs::msg::Twist> velocities_;
    std::vector<bool> received_odoms_;
    std::vector<geometry_msgs::msg::Twist> commanded_velocities_;

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_sub_;
    Eigen::Vector2d goal_pose_;
    bool has_goal_ = false;

    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    bool has_map_ = false;
    int map_width_;
    int map_height_;
    double map_resolution_;
    double map_origin_x_;
    double map_origin_y_;
    Eigen::Matrix<bool, Eigen::Dynamic, Eigen::Dynamic> occupancy_map_;

    double clearance_;
    double clearance_penalty_;
    double lookahead_;
    std::vector<double> field_;
    bool has_field_ = false;
    int goal_row_ = -1;
    int goal_col_ = -1;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ReynoldsNode>());
    rclcpp::shutdown();
    return 0;
}