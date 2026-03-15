#pragma once

#include <vector>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>

namespace mms_path_planning {

struct ConePosition {
    double x;
    double y;
    int    side; // 0 = left (blue), 1 = right (yellow)
};

class PathingAlgorithm {
public:
    explicit PathingAlgorithm(rclcpp::Node::SharedPtr node);

    // Main entry: takes raw cone detections, returns a smoothed centre-line path
    nav_msgs::msg::Path generate_path(const geometry_msgs::msg::PoseArray& cone_msg);

    // Exposed for unit testing
    std::vector<ConePosition> position_filter(const std::vector<ConePosition>& cones,
                                              double max_range = 15.0);
    std::vector<ConePosition> sort_data(std::vector<ConePosition> cones);
    geometry_msgs::msg::Pose  generate_midpoint(const ConePosition& left,
                                                const ConePosition& right);

private:
    rclcpp::Node::SharedPtr node_;
    void callback_insert_data(const geometry_msgs::msg::PoseArray::SharedPtr msg);

    std::vector<ConePosition> latest_cones_;
    rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr cone_sub_;
};

} // namespace mms_path_planning
