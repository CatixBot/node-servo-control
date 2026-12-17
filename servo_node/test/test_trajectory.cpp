#include "ServoTrajectory.h"

#include <gtest/gtest.h>
#include <rclcpp/duration.hpp>

#include <limits>

namespace
{
    const rclcpp::Time START{1, 0, RCL_ROS_TIME};
    constexpr double THIRTY_DEGREES = 0.5235987755982988;

    double duration(const ServoTrajectory& planner)
    {
        return rclcpp::Duration(planner.getTrajectory().points.back().time_from_start).seconds();
    }

    rclcpp::Time after(double seconds)
    {
        return START + rclcpp::Duration::from_seconds(seconds);
    }
}

TEST(ServoTrajectory, NominalMg90sSpeedCapsFasterConfiguration)
{
    ServoTrajectory planner({"hip"}, 20.0);
    std::string reason;

    ASSERT_TRUE(planner.setTarget(0, THIRTY_DEGREES, START, reason)) << reason;
    EXPECT_NEAR(duration(planner), 0.05, 1e-9);
    planner.updateCommandedPositions(after(0.025));
    EXPECT_NEAR(planner.getCommandedPositions()[0], THIRTY_DEGREES / 2, 1e-8);
}

TEST(ServoTrajectory, UsesConfiguredSpeedAndMinimumCommandTime)
{
    std::string reason;
    ServoTrajectory planner({"hip"}, 0.5);
    ASSERT_TRUE(planner.setTarget(0, 0.25, START, reason)) << reason;
    EXPECT_DOUBLE_EQ(duration(planner), 0.5);

    ASSERT_TRUE(planner.setTarget(0, 0.005, START, reason)) << reason;
    EXPECT_DOUBLE_EQ(duration(planner), 0.02);

    ServoTrajectory slower({"hip"}, 0.5, 1.0);
    ASSERT_TRUE(slower.setTarget(0, 0.25, START, reason)) << reason;
    EXPECT_DOUBLE_EQ(duration(slower), 1.0);
}

TEST(ServoTrajectory, ReversalStartsFromExpectedPosition)
{
    ServoTrajectory planner({"hip", "knee"}, 0.5);
    std::string reason;
    ASSERT_TRUE(planner.setTarget(0, 0.5, START, reason)) << reason;

    ASSERT_TRUE(planner.setTarget(0, -0.25, after(0.5), reason)) << reason;
    EXPECT_DOUBLE_EQ(planner.getCommandedPositions()[0], 0.25);
    EXPECT_DOUBLE_EQ(duration(planner), 1.0);
    EXPECT_EQ(planner.getTrajectory().points.back().positions, (std::vector<double>{-0.25, 0.0}));

    planner.updateCommandedPositions(after(1.0));
    EXPECT_DOUBLE_EQ(planner.getCommandedPositions()[0], 0.0);
    planner.updateCommandedPositions(after(1.5));
    EXPECT_DOUBLE_EQ(planner.getCommandedPositions()[0], -0.25);
}

TEST(ServoTrajectory, RejectsInfeasibleSegmentAndKeepsSlowerTrajectory)
{
    ServoTrajectory planner({"hip"}, 0.5);
    ServoTrajectory::Trajectory input;
    input.joint_names = {"hip"};
    input.points.resize(2);
    input.points[0].positions = {0.25};
    input.points[0].time_from_start.sec = 1;
    input.points[1].positions = {-0.25};
    input.points[1].time_from_start.sec = 3;
    std::string reason;

    ASSERT_TRUE(planner.setTrajectory(input, START, reason)) << reason;
    EXPECT_DOUBLE_EQ(duration(planner), 3.0);

    input.points[1].time_from_start.sec = 1;
    input.points[1].time_from_start.nanosec = 500000000;
    EXPECT_FALSE(planner.setTrajectory(input, START, reason));
    EXPECT_FALSE(planner.setTarget(0, std::numeric_limits<double>::quiet_NaN(), START, reason));
    EXPECT_DOUBLE_EQ(duration(planner), 3.0);
}

TEST(ServoTrajectory, PoseUsesLongestMoveFromCurrentPlannedPosition)
{
    ServoTrajectory planner({"hip", "knee"}, 0.5);
    std::string reason;
    ASSERT_TRUE(planner.setTarget(0, 0.5, START, reason)) << reason;

    ASSERT_TRUE(planner.setTargetPose({-0.25, 0.25}, after(0.5), reason)) << reason;
    EXPECT_DOUBLE_EQ(duration(planner), 1.0);
    planner.updateCommandedPositions(after(1.0));
    EXPECT_EQ(planner.getCommandedPositions(), (std::vector<double>{0.0, 0.125}));
    EXPECT_FALSE(planner.setTargetPose({0.0}, after(1.0), reason));
    EXPECT_EQ(planner.getTrajectory().points.back().positions, (std::vector<double>{-0.25, 0.25}));
}
