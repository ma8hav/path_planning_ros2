#include "mms_motion_control/pure_pursuit.hpp"
#include <cmath>
#include <limits>

namespace mms_motion_control {

PurePursuit::PurePursuit(rclcpp::Node::SharedPtr node,
                         double lookahead_dist,
                         double max_speed)
    : node_(node), lookahead_dist_(lookahead_dist), max_speed_(max_speed)
{}

geometry_msgs::msg::PoseStamped PurePursuit::find_lookahead_point(
    const VehicleState& state, const nav_msgs::msg::Path& path)
{
    geometry_msgs::msg::PoseStamped best;
    double best_diff = std::numeric_limits<double>::max();

    for (const auto& ps : path.poses) {
        double dx   = ps.pose.position.x - state.x;
        double dy   = ps.pose.position.y - state.y;
        double dist = std::hypot(dx, dy);
        double diff = std::fabs(dist - lookahead_dist_);
        if (diff < best_diff) {
            best_diff = diff;
            best      = ps;
        }
    }
    return best;
}

geometry_msgs::msg::Twist PurePursuit::compute_command(
    const VehicleState& state, const nav_msgs::msg::Path& path)
{
    geometry_msgs::msg::Twist cmd;

    if (path.poses.empty()) {
        RCLCPP_WARN(node_->get_logger(), "Empty path received — stopping.");
        return cmd;
    }

    auto target = find_lookahead_point(state, path);

    // Transform target into vehicle frame
    double dx = target.pose.position.x - state.x;
    double dy = target.pose.position.y - state.y;
    double alpha = std::atan2(dy, dx) - state.heading;

    // Pure pursuit curvature: kappa = 2*sin(alpha) / L_d
    double curvature    = 2.0 * std::sin(alpha) / lookahead_dist_;
    double steer_angle  = std::atan(curvature * wheelbase_);

    // Simple proportional speed: slow down on sharp turns
    double speed = max_speed_ * (1.0 - std::fabs(steer_angle) / (M_PI / 4.0));
    speed        = std::max(speed, 1.0); // minimum creep speed

    cmd.linear.x  = speed;
    cmd.angular.z = steer_angle;

    return cmd;
}

} // namespace mms_motion_control
