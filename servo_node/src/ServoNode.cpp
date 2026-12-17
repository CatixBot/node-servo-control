// Copyright (c) 2026 CatixBot
// SPDX-License-Identifier: MIT
#include "ServoNode.h"

#include "servo/SignalingControllerPca9685.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <set>
#include <stdexcept>

namespace
{
    constexpr size_t NUMBER_OF_SERVOS = 8;
    using std::placeholders::_1;
}

ServoNode::ServoNode()
    : Node("servo_node")
{
    loadParameters();
    buildSignalingChannelComponents();
    buildServoComponents();
    buildCalibrationTableComponents();

    RCLCPP_INFO(get_logger(), "Servo backend: %s", backend.c_str());
}

void ServoNode::loadParameters()
{
    backend = declare_parameter("backend", "simulation");
    jointNames = declare_parameter<std::vector<std::string>>("joints", std::vector<std::string>{});
    declare_parameter<std::vector<double>>("standing_pose", std::vector<double>{});
    declare_parameter("standing_pose_duration", 16.0);
    const double maximumVelocity = declare_parameter("max_velocity", 0.1);
    const double minimumCommandDuration = declare_parameter("command_duration", 0.0);

    if (jointNames.size() != NUMBER_OF_SERVOS ||
        std::set<std::string>(jointNames.begin(), jointNames.end()).size() != NUMBER_OF_SERVOS ||
        !std::isfinite(maximumVelocity) || maximumVelocity <= 0 ||
        !std::isfinite(minimumCommandDuration) || minimumCommandDuration < 0)
    {
        throw std::runtime_error("Invalid joint configuration");
    }

    channelMapping = declare_parameter<std::vector<int64_t>>("channels", {0, 1, 2, 3, 4, 5, 6, 7});
    if (channelMapping.size() != NUMBER_OF_SERVOS ||
        std::set<int64_t>(channelMapping.begin(), channelMapping.end()).size() != NUMBER_OF_SERVOS ||
        std::any_of(channelMapping.begin(), channelMapping.end(),
            [](int64_t channel) { return channel < 0 || channel >= 16; }))
    {
        throw std::runtime_error("Invalid PCA9685 channel mapping");
    }

    if (backend != "simulation" && backend != "hardware")
    {
        throw std::runtime_error("Choose simulation or hardware backend");
    }

    servoTrajectory = std::make_unique<ServoTrajectory>(
        jointNames, maximumVelocity, minimumCommandDuration);
}

void ServoNode::buildSignalingChannelComponents()
{
    if (backend == "hardware")
    {
        signalingController = std::make_unique<servo::SignalingControllerPCA9685>();
        for (size_t i = 0; i < NUMBER_OF_SERVOS; ++i)
        {
            channels.emplace_back(signalingController->makeSignalingChannel(channelMapping[i]));
        }
    }

    subscriberSignalingChannel = create_subscription<catix_messages::msg::SignalingChannelState>(
        "Catix/SignalingChannel", 10, std::bind(&ServoNode::listenerSignalingChannelState, this, _1));
    subscriberSignalingDrop = create_subscription<std_msgs::msg::Empty>(
        "Catix/SignalingDrop", 1, std::bind(&ServoNode::listenerSignalingDrop, this, _1));
}

void ServoNode::buildServoComponents()
{
    for (size_t i = 0; i < channels.size(); ++i)
    {
        servos.emplace_back(std::make_shared<servo::ServoMG90S>(static_cast<uint8_t>(i), channels[i]));
    }

    publisherSimulation = create_publisher<ServoTrajectory::Trajectory>(
        "/simulation_joint_controller/joint_trajectory", 10);
    subscriberServo = create_subscription<catix_messages::msg::ServoState>(
        "Catix/Servo", 10, std::bind(&ServoNode::listenerServoState, this, _1));
    subscriberJointTrajectory = create_subscription<ServoTrajectory::Trajectory>(
        "/servo_control/joint_trajectory", 10, std::bind(&ServoNode::listenerJointTrajectory, this, _1));
    using Trigger = std_srvs::srv::Trigger;
    standingPoseService = create_service<Trigger>("~/stand",
        [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> response) {
            response->success = moveToStandingPose(response->message);
            if (response->success)
            {
                response->message = "Standing pose trajectory accepted";
            }
            else
            {
                rejectCommand(response->message);
            }
        });
    servoUpdateTimer = create_wall_timer(
        std::chrono::milliseconds(20), std::bind(&ServoNode::updateServos, this));
}

void ServoNode::buildCalibrationTableComponents()
{
    if (signalingController)
    {
        calibrationTable = std::make_unique<servo::CalibrationTable>(*this, NUMBER_OF_SERVOS);
        for (size_t i = 0; i < servos.size(); ++i)
        {
            calibrationTable->subscribeListener(i, servos[i]);
        }
        calibrationTable->updateListeners();
        const auto path = declare_parameter<std::string>("calibration_file", "");
        if (!path.empty())
        {
            calibrationTable->enableFileSaving(path);
        }
    }

    subscriberCalibrationFirstPoint = create_subscription<catix_messages::msg::CalibrationPointValue>(
        "Catix/CalibrationFirstPoint", 10, std::bind(&ServoNode::listenerCalibrationFirstPoint, this, _1));
    subscriberCalibrationSecondPoint = create_subscription<catix_messages::msg::CalibrationPointValue>(
        "Catix/CalibrationSecondPoint", 10, std::bind(&ServoNode::listenerCalibrationSecondPoint, this, _1));
    subscriberCalibrationLowerLimit = create_subscription<catix_messages::msg::CalibrationLimitValue>(
        "Catix/CalibrationLowerLimit", 10, std::bind(&ServoNode::listenerCalibrationLowerLimit, this, _1));
    subscriberCalibrationUpperLimit = create_subscription<catix_messages::msg::CalibrationLimitValue>(
        "Catix/CalibrationUpperLimit", 10, std::bind(&ServoNode::listenerCalibrationUpperLimit, this, _1));
}

void ServoNode::listenerServoState(const catix_messages::msg::ServoState::ConstSharedPtr& servoState)
{
    std::string rejectionReason;
    if (!canCommandServos(rejectionReason) ||
        !servoTrajectory->setTarget(servoState->servo_index, servoState->rotate_angle, now(), rejectionReason))
    {
        rejectCommand(rejectionReason);
        return;
    }
    publishSimulationTrajectory();
}

void ServoNode::listenerJointTrajectory(const ServoTrajectory::Trajectory::ConstSharedPtr& trajectory)
{
    std::string rejectionReason;
    if (!canCommandServos(rejectionReason) || !servoTrajectory->setTrajectory(*trajectory, now(), rejectionReason))
    {
        rejectCommand(rejectionReason);
        return;
    }
    publishSimulationTrajectory();
}

bool ServoNode::canCommandServos(std::string& rejectionReason) const
{
    if (signalingController && std::any_of(servos.begin(), servos.end(),
        [](const auto& servo) { return !servo->isCalibrated(); }))
    {
        rejectionReason = "calibrate all servos before commanding hardware";
        return false;
    }
    return true;
}

bool ServoNode::moveToStandingPose(std::string& rejectionReason)
{
    if (!canCommandServos(rejectionReason))
    {
        return false;
    }
    if (!signalingController && publisherSimulation->get_subscription_count() == 0)
    {
        rejectionReason = "simulation joint controller is not connected";
        return false;
    }

    const auto positions = get_parameter("standing_pose").as_double_array();
    if (positions.size() != jointNames.size())
    {
        rejectionReason = "configure standing_pose with one angle per joint";
        return false;
    }

    for (size_t i = 0; i < servos.size(); ++i)
    {
        if (!servos[i]->isAngleInCalibratedRange(positions[i]))
        {
            rejectionReason = "standing pose is outside the calibrated range of " + jointNames[i];
            return false;
        }
    }

    const double minimumDuration = get_parameter("standing_pose_duration").as_double();
    if (!servoTrajectory->setTargetPose(positions, now(), rejectionReason, minimumDuration))
    {
        return false;
    }
    publishSimulationTrajectory();
    return true;
}

void ServoNode::publishSimulationTrajectory()
{
    if (!signalingController)
    {
        publisherSimulation->publish(servoTrajectory->getTrajectory());
    }
}

void ServoNode::updateServos()
{
    if (!servoTrajectory->hasTrajectory())
    {
        return;
    }

    servoTrajectory->updateCommandedPositions(now());
    if (!signalingController)
    {
        return;
    }

    const auto& positions = servoTrajectory->getCommandedPositions();
    for (size_t i = 0; i < servos.size(); ++i)
    {
        if (!servos[i]->setAngle(positions[i]))
        {
            rejectCommand("servo write failed or calibration missing");
            servoTrajectory->clear();
            signalingController->dropAllChannels();
            return;
        }
    }
}

void ServoNode::listenerSignalingChannelState(
    const catix_messages::msg::SignalingChannelState::ConstSharedPtr& signalingChannelState)
{
    const size_t channelIndex = signalingChannelState->signaling_channel_index;
    const double signalStrength = signalingChannelState->signal_strength_percentage;
    if (!signalingController || channelIndex >= channels.size() ||
        !std::isfinite(signalStrength) || signalStrength < 5 || signalStrength > 20)
    {
        rejectCommand("invalid calibration PWM command");
        return;
    }

    servoTrajectory->clear();
    channels[channelIndex]->setStrength(signalStrength);
}

void ServoNode::listenerSignalingDrop(const std_msgs::msg::Empty::ConstSharedPtr&)
{
    servoTrajectory->updateCommandedPositions(now());
    servoTrajectory->clear();
    if (signalingController)
    {
        signalingController->dropAllChannels();
    }
    else
    {
        publishHoldPosition();
    }
}

void ServoNode::publishHoldPosition()
{
    ServoTrajectory::Trajectory trajectory;
    trajectory.joint_names = jointNames;
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions = servoTrajectory->getCommandedPositions();
    point.time_from_start = rclcpp::Duration::from_seconds(0.02);
    trajectory.points.push_back(point);
    publisherSimulation->publish(trajectory);
}

bool ServoNode::validateCalibration(size_t index, double signalStrength, double angle)
{
    if (!calibrationTable || index >= NUMBER_OF_SERVOS ||
        !std::isfinite(signalStrength) || !std::isfinite(angle) || signalStrength < 5 || signalStrength > 20)
    {
        rejectCommand("invalid calibration value");
        return false;
    }
    return true;
}

void ServoNode::listenerCalibrationFirstPoint(
    const catix_messages::msg::CalibrationPointValue::ConstSharedPtr& calibrationPointValue)
{
    const size_t servoIndex = calibrationPointValue->servo_index;
    const double signalStrength = calibrationPointValue->signal_strength_percentage;
    const double rotateAngle = calibrationPointValue->rotate_angle;
    if (!validateCalibration(servoIndex, signalStrength, rotateAngle))
    {
        return;
    }

    calibrationTable->resetPoints(servoIndex);
    calibrationTable->setFirstPoint(servoIndex, signalStrength, rotateAngle);
}

void ServoNode::listenerCalibrationSecondPoint(
    const catix_messages::msg::CalibrationPointValue::ConstSharedPtr& calibrationPointValue)
{
    const size_t servoIndex = calibrationPointValue->servo_index;
    const double signalStrength = calibrationPointValue->signal_strength_percentage;
    const double rotateAngle = calibrationPointValue->rotate_angle;
    if (!validateCalibration(servoIndex, signalStrength, rotateAngle))
    {
        return;
    }

    calibrationTable->setSecondPoint(servoIndex, signalStrength, rotateAngle);
}

void ServoNode::listenerCalibrationLowerLimit(
    const catix_messages::msg::CalibrationLimitValue::ConstSharedPtr& calibrationLimitValue)
{
    const size_t servoIndex = calibrationLimitValue->servo_index;
    const double signalStrength = calibrationLimitValue->signal_strength_percentage;
    if (!validateCalibration(servoIndex, signalStrength, 0))
    {
        return;
    }

    calibrationTable->setLowerLimit(servoIndex, signalStrength);
}

void ServoNode::listenerCalibrationUpperLimit(
    const catix_messages::msg::CalibrationLimitValue::ConstSharedPtr& calibrationLimitValue)
{
    const size_t servoIndex = calibrationLimitValue->servo_index;
    const double signalStrength = calibrationLimitValue->signal_strength_percentage;
    if (!validateCalibration(servoIndex, signalStrength, 0))
    {
        return;
    }

    calibrationTable->setUpperLimit(servoIndex, signalStrength);
}

void ServoNode::rejectCommand(const std::string& reason)
{
    RCLCPP_WARN(get_logger(), "Rejected command: %s", reason.c_str());
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    try
    {
        rclcpp::spin(std::make_shared<ServoNode>());
    }
    catch (const std::exception& error)
    {
        RCLCPP_FATAL(rclcpp::get_logger("servo_node"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::shutdown();
    return 0;
}
