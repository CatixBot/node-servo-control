#pragma once

#include <rclcpp/time.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include <string>
#include <vector>

// Builds a rate-limited position reference using the planned pose as its starting point.
class ServoTrajectory
{
public:
    using Trajectory = trajectory_msgs::msg::JointTrajectory;
    // TowerPro MG90S at 4.8 V: 60 degrees in 0.10 s.
    // https://towerpro.com.tw/product/mg90s-3/
    static constexpr double MG90S_NOMINAL_SPEED = 10.471975511965976; // rad/s

    ServoTrajectory(const std::vector<std::string>& jointNames,
        double maximumVelocity, double minimumCommandDuration = 0.0);

    bool setTarget(size_t servoIndex, double angle, const rclcpp::Time& now,
        std::string& rejectionReason);
    bool setTargetPose(const std::vector<double>& positions, const rclcpp::Time& now,
        std::string& rejectionReason, double minimumDuration = 0.0);
    bool setTrajectory(const Trajectory& input, const rclcpp::Time& now,
        std::string& rejectionReason);
    void updateCommandedPositions(const rclcpp::Time& now);
    void clear();

    bool hasTrajectory() const;
    const Trajectory& getTrajectory() const;
    const std::vector<double>& getCommandedPositions() const;

private:
    bool startMove(std::vector<double> positions, const rclcpp::Time& now,
        std::string& rejectionReason, double minimumDuration = 0.0);
    void startTrajectory(Trajectory result, const rclcpp::Time& now);
    bool resolveJointIndices(const std::vector<std::string>& names,
        std::vector<size_t>& indices, std::string& rejectionReason) const;
    bool buildTrajectoryPoints(const Trajectory& input, const std::vector<size_t>& indices,
        Trajectory& result, std::string& rejectionReason) const;

    std::vector<std::string> jointNames;
    double maximumVelocity;
    double minimumCommandDuration;

    std::vector<double> commandedPositions;
    std::vector<double> startPositions;
    Trajectory trajectory;
    rclcpp::Time startTime{0, 0, RCL_ROS_TIME};
};
