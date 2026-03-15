#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include <rclcpp/rclcpp.hpp>
#include "mms_path_planning/pathing_algorithm.hpp"

using namespace mms_path_planning;
using ::testing::DoubleNear;

class PathingAlgorithmTest : public ::testing::Test {
protected:
    void SetUp() override {
        rclcpp::init(0, nullptr);
        node_ = rclcpp::Node::make_shared("test_node");
        algo_ = std::make_shared<PathingAlgorithm>(node_);
    }
    void TearDown() override { rclcpp::shutdown(); }

    rclcpp::Node::SharedPtr       node_;
    std::shared_ptr<PathingAlgorithm> algo_;
};

// ──────────────────────────────────────────────
// sort_data: cones should be ordered closest-first
// ──────────────────────────────────────────────
TEST_F(PathingAlgorithmTest, SortDataOrdersByDistance) {
    std::vector<ConePosition> cones = {
        {10.0, 0.0, 0},
        {2.0,  0.0, 0},
        {5.0,  0.0, 1},
    };
    auto sorted = algo_->sort_data(cones);
    EXPECT_DOUBLE_EQ(sorted[0].x, 2.0);
    EXPECT_DOUBLE_EQ(sorted[1].x, 5.0);
    EXPECT_DOUBLE_EQ(sorted[2].x, 10.0);
}

// ──────────────────────────────────────────────
// position_filter: removes cones beyond max_range
// ──────────────────────────────────────────────
TEST_F(PathingAlgorithmTest, PositionFilterRemovesDistantCones) {
    std::vector<ConePosition> cones = {
        {5.0,  0.0, 0},
        {20.0, 0.0, 1},   // beyond 15 m default
        {14.9, 0.0, 0},
    };
    auto filtered = algo_->position_filter(cones);
    EXPECT_EQ(filtered.size(), 2u);
}

TEST_F(PathingAlgorithmTest, PositionFilterKeepsAllWhenWithinRange) {
    std::vector<ConePosition> cones = {{1.0, 0.0, 0}, {2.0, 0.0, 1}};
    auto filtered = algo_->position_filter(cones);
    EXPECT_EQ(filtered.size(), 2u);
}

// ──────────────────────────────────────────────
// generate_midpoint: midpoint is equidistant from both cones
// ──────────────────────────────────────────────
TEST_F(PathingAlgorithmTest, GenerateMidpointIsCorrect) {
    ConePosition left  = {0.0, 2.0, 0};
    ConePosition right = {0.0, -2.0, 1};
    auto mid = algo_->generate_midpoint(left, right);
    EXPECT_THAT(mid.position.x, DoubleNear(0.0, 1e-6));
    EXPECT_THAT(mid.position.y, DoubleNear(0.0, 1e-6));
}

TEST_F(PathingAlgorithmTest, GenerateMidpointAsymmetric) {
    ConePosition left  = {4.0, 3.0, 0};
    ConePosition right = {2.0, 1.0, 1};
    auto mid = algo_->generate_midpoint(left, right);
    EXPECT_THAT(mid.position.x, DoubleNear(3.0, 1e-6));
    EXPECT_THAT(mid.position.y, DoubleNear(2.0, 1e-6));
}

// ──────────────────────────────────────────────
// generate_path: correct number of waypoints produced
// ──────────────────────────────────────────────
TEST_F(PathingAlgorithmTest, GeneratePathProducesCorrectWaypointCount) {
    geometry_msgs::msg::PoseArray msg;
    // 3 left (side=0), 2 right (side=1) → expect 2 midpoints
    for (int i = 0; i < 3; ++i) {
        geometry_msgs::msg::Pose p;
        p.position.x = i + 1.0; p.position.y =  1.5; p.position.z = 0;
        msg.poses.push_back(p);
    }
    for (int i = 0; i < 2; ++i) {
        geometry_msgs::msg::Pose p;
        p.position.x = i + 1.0; p.position.y = -1.5; p.position.z = 1;
        msg.poses.push_back(p);
    }
    auto path = algo_->generate_path(msg);
    EXPECT_EQ(path.poses.size(), 2u);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
