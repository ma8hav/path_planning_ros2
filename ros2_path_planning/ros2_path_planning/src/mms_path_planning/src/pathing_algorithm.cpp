#include "mms_path_planning/pathing_algorithm.hpp"

#include <algorithm>
#include <cmath>

namespace mms_path_planning {

PathingAlgorithm::PathingAlgorithm(rclcpp::Node::SharedPtr node)
    : node_(node)
{
    cone_sub_ = node_->create_subscription<geometry_msgs::msg::PoseArray>(
        "/cone_positions", 10,
        std::bind(&PathingAlgorithm::callback_insert_data, this, std::placeholders::_1));
}

void PathingAlgorithm::callback_insert_data(
    const geometry_msgs::msg::PoseArray::SharedPtr msg)
{
    latest_cones_.clear();
    for (const auto& pose : msg->poses) {
        ConePosition cp;
        cp.x    = pose.position.x;
        cp.y    = pose.position.y;
        // Convention: z encodes cone colour (0 = left/blue, 1 = right/yellow)
        cp.side = static_cast<int>(pose.position.z);
        latest_cones_.push_back(cp);
    }
}

std::vector<ConePosition> PathingAlgorithm::position_filter(
    const std::vector<ConePosition>& cones, double max_range)
{
    std::vector<ConePosition> filtered;
    for (const auto& c : cones) {
        double dist = std::hypot(c.x, c.y);
        if (dist <= max_range) {
            filtered.push_back(c);
        }
    }
    return filtered;
}

std::vector<ConePosition> PathingAlgorithm::sort_data(std::vector<ConePosition> cones)
{
    // Sort by distance from vehicle origin (closest first)
    std::sort(cones.begin(), cones.end(), [](const ConePosition& a, const ConePosition& b) {
        return std::hypot(a.x, a.y) < std::hypot(b.x, b.y);
    });
    return cones;
}

geometry_msgs::msg::Pose PathingAlgorithm::generate_midpoint(
    const ConePosition& left, const ConePosition& right)
{
    geometry_msgs::msg::Pose midpoint;
    midpoint.position.x = (left.x + right.x) / 2.0;
    midpoint.position.y = (left.y + right.y) / 2.0;
    midpoint.position.z = 0.0;
    // Orientation left as identity (downstream controller computes heading)
    midpoint.orientation.w = 1.0;
    return midpoint;
}

nav_msgs::msg::Path PathingAlgorithm::generate_path(
    const geometry_msgs::msg::PoseArray& cone_msg)
{
    nav_msgs::msg::Path path;
    path.header.frame_id = "map";
    path.header.stamp    = node_->now();

    // Parse cones from message
    std::vector<ConePosition> cones;
    for (const auto& pose : cone_msg.poses) {
        ConePosition cp;
        cp.x    = pose.position.x;
        cp.y    = pose.position.y;
        cp.side = static_cast<int>(pose.position.z);
        cones.push_back(cp);
    }

    // Filter and sort
    cones = position_filter(cones);
    cones = sort_data(cones);

    // Separate into left/right lists
    std::vector<ConePosition> left_cones, right_cones;
    for (const auto& c : cones) {
        (c.side == 0 ? left_cones : right_cones).push_back(c);
    }

    // Pair and generate midpoints
    size_t pairs = std::min(left_cones.size(), right_cones.size());
    for (size_t i = 0; i < pairs; ++i) {
        geometry_msgs::msg::PoseStamped ps;
        ps.header = path.header;
        ps.pose   = generate_midpoint(left_cones[i], right_cones[i]);
        path.poses.push_back(ps);
    }

    return path;
}

} // namespace mms_path_planning
