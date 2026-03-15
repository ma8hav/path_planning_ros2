#pragma once

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

namespace mms_motion_control {

struct VehicleState {
    double x;
    double y;
    double heading;   // radians
    double speed;     // m/s
};

class PurePursuit {
public:
    explicit PurePursuit(rclcpp::Node::SharedPtr node,
                         double lookahead_dist = 2.0,
                         double max_speed      = 5.0);

    geometry_msgs::msg::Twist compute_command(const VehicleState& state,
                                              const nav_msgs::msg::Path& path);

private:
    rclcpp::Node::SharedPtr node_;
    double lookahead_dist_;
    double max_speed_;
    double wheelbase_ = 1.53; // DE formula SAE typical wheelbase (m)

    geometry_msgs::msg::PoseStamped find_lookahead_point(
        const VehicleState& state, const nav_msgs::msg::Path& path);
};

} // namespace mms_motion_control
