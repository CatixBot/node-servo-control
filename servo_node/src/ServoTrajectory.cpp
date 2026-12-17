#include "ServoTrajectory.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <utility>

namespace
{
    constexpr double MINIMUM_POINT_DURATION = 0.02;
    constexpr int64_t NANOSECONDS_PER_SECOND = 1000000000;
    constexpr int64_t POINT_TIME_LIMIT_NS =
        (int64_t{std::numeric_limits<int32_t>::max()} + 1) * NANOSECONDS_PER_SECOND;

    double seconds(const builtin_interfaces::msg::Duration& duration)
    {
        return duration.sec + duration.nanosec * 1e-9;
    }
}

ServoTrajectory::ServoTrajectory(const std::vector<std::string>& jointNames,
    double maximumVelocity, double minimumCommandDuration)
    : jointNames(jointNames)
    , maximumVelocity(std::min(maximumVelocity, MG90S_NOMINAL_SPEED))
    , minimumCommandDuration(minimumCommandDuration)
    , commandedPositions(jointNames.size(), 0.0)
    , startPositions(jointNames.size(), 0.0)
{
}

bool ServoTrajectory::setTarget(size_t servoIndex, double angle, const rclcpp::Time& now,
    std::string& rejectionReason)
{
    if (servoIndex >= jointNames.size())
    {
        rejectionReason = "unknown servo index";
        return false;
    }
    if (!std::isfinite(angle))
    {
        rejectionReason = "angle must be finite";
        return false;
    }

    updateCommandedPositions(now);
    auto positions = commandedPositions;
    positions[servoIndex] = angle;
    return startMove(std::move(positions), now, rejectionReason);
}

bool ServoTrajectory::setTargetPose(const std::vector<double>& positions, const rclcpp::Time& now,
    std::string& rejectionReason, double minimumDuration)
{
    if (positions.size() != jointNames.size() ||
        !std::all_of(positions.begin(), positions.end(), [](double angle) { return std::isfinite(angle); }))
    {
        rejectionReason = "provide one finite position per joint";
        return false;
    }
    if (!std::isfinite(minimumDuration) || minimumDuration < 0)
    {
        rejectionReason = "minimum movement time must be finite and nonnegative";
        return false;
    }

    updateCommandedPositions(now);
    return startMove(positions, now, rejectionReason, minimumDuration);
}

bool ServoTrajectory::startMove(std::vector<double> positions, const rclcpp::Time& now,
    std::string& rejectionReason, double minimumDuration)
{
    double longestMove = 0.0;
    for (size_t i = 0; i < positions.size(); ++i)
    {
        longestMove = std::max(longestMove, std::abs(positions[i] - commandedPositions[i]));
    }
    const double moveTime = longestMove / maximumVelocity;
    const double duration = std::max({MINIMUM_POINT_DURATION, minimumCommandDuration, minimumDuration, moveTime});
    const double durationNs = std::ceil(duration * NANOSECONDS_PER_SECOND);
    if (!std::isfinite(durationNs) || durationNs >= POINT_TIME_LIMIT_NS)
    {
        rejectionReason = "required movement time is too large";
        return false;
    }

    const auto timeNs = static_cast<int64_t>(durationNs);
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = std::move(positions);
    point.time_from_start.sec = timeNs / NANOSECONDS_PER_SECOND;
    point.time_from_start.nanosec = timeNs % NANOSECONDS_PER_SECOND;

    Trajectory result;
    result.joint_names = jointNames;
    result.points.push_back(std::move(point));
    startTrajectory(std::move(result), now);
    return true;
}

bool ServoTrajectory::setTrajectory(const Trajectory& input, const rclcpp::Time& now,
    std::string& rejectionReason)
{
    if (input.joint_names.empty() || input.points.empty() ||
        input.header.stamp.sec != 0 || input.header.stamp.nanosec != 0)
    {
        rejectionReason = "provide joints, points and a zero start timestamp";
        return false;
    }

    updateCommandedPositions(now);

    std::vector<size_t> indices;
    if (!resolveJointIndices(input.joint_names, indices, rejectionReason))
    {
        return false;
    }

    Trajectory result;
    result.joint_names = jointNames;
    if (!buildTrajectoryPoints(input, indices, result, rejectionReason))
    {
        return false;
    }

    startTrajectory(std::move(result), now);
    return true;
}

void ServoTrajectory::startTrajectory(Trajectory result, const rclcpp::Time& now)
{
    startPositions = commandedPositions;
    startTime = now;
    trajectory = std::move(result);
}

bool ServoTrajectory::resolveJointIndices(const std::vector<std::string>& names,
    std::vector<size_t>& indices, std::string& rejectionReason) const
{
    std::set<std::string> seen;
    for (const auto& name : names)
    {
        const auto joint = std::find(jointNames.begin(), jointNames.end(), name);
        if (joint == jointNames.end() || !seen.insert(name).second)
        {
            rejectionReason = "unknown or duplicate joint";
            return false;
        }
        indices.push_back(std::distance(jointNames.begin(), joint));
    }
    return true;
}

bool ServoTrajectory::buildTrajectoryPoints(const Trajectory& input,
    const std::vector<size_t>& indices, Trajectory& result, std::string& rejectionReason) const
{
    auto previousPositions = commandedPositions;
    double previousTime = 0;

    for (const auto& point : input.points)
    {
        if (point.positions.size() != indices.size() || !point.velocities.empty() ||
            !point.accelerations.empty() || !point.effort.empty() ||
            point.time_from_start.sec < 0 || point.time_from_start.nanosec >= NANOSECONDS_PER_SECOND)
        {
            rejectionReason = "invalid positions or time; use positions and time only";
            return false;
        }

        const double time = seconds(point.time_from_start);
        const double duration = time - previousTime;
        if (duration < MINIMUM_POINT_DURATION - 1e-12)
        {
            rejectionReason = "point times must increase by at least 20 ms";
            return false;
        }

        // Joints omitted by the command hold their position at replacement time.
        auto positions = commandedPositions;
        for (size_t j = 0; j < indices.size(); ++j)
        {
            const size_t index = indices[j];
            const double angle = point.positions[j];
            if (!std::isfinite(angle) ||
                std::abs(angle - previousPositions[index]) > maximumVelocity * duration + 1e-9)
            {
                rejectionReason = "non-finite angle or requested speed outside limits";
                return false;
            }
            positions[index] = angle;
        }

        auto resultPoint = point;
        resultPoint.positions = positions;
        result.points.push_back(resultPoint);
        previousPositions = positions;
        previousTime = time;
    }
    return true;
}

void ServoTrajectory::updateCommandedPositions(const rclcpp::Time& now)
{
    if (!hasTrajectory())
    {
        return;
    }

    const double elapsed = (now - startTime).seconds();
    auto previousPositions = startPositions;
    double previousTime = 0;

    for (const auto& point : trajectory.points)
    {
        const double time = seconds(point.time_from_start);
        if (elapsed < time)
        {
            const double fraction = std::clamp(
                (elapsed - previousTime) / (time - previousTime), 0.0, 1.0);
            for (size_t i = 0; i < commandedPositions.size(); ++i)
            {
                commandedPositions[i] = previousPositions[i] +
                    fraction * (point.positions[i] - previousPositions[i]);
            }
            return;
        }
        previousPositions = point.positions;
        previousTime = time;
    }
    commandedPositions = trajectory.points.back().positions;
}

void ServoTrajectory::clear()
{
    trajectory.points.clear();
}

bool ServoTrajectory::hasTrajectory() const
{
    return !trajectory.points.empty();
}

const ServoTrajectory::Trajectory& ServoTrajectory::getTrajectory() const
{
    return trajectory;
}

const std::vector<double>& ServoTrajectory::getCommandedPositions() const
{
    return commandedPositions;
}
