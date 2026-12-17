#pragma once

#include "ServoTrajectory.h"
#include "servo/CalibrationTable.h"
#include "servo/ServoMg90S.h"
#include "servo/SignalingChannelInterface.h"
#include "servo/SignalingControllerInterface.h"

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <catix_messages/msg/calibration_limit_value.hpp>
#include <catix_messages/msg/calibration_point_value.hpp>
#include <catix_messages/msg/servo_state.hpp>
#include <catix_messages/msg/signaling_channel_state.hpp>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

class ServoNode : public rclcpp::Node
{
public:
    ServoNode();

private:
    void listenerServoState(const catix_messages::msg::ServoState::ConstSharedPtr& servoState);
    void listenerJointTrajectory(const ServoTrajectory::Trajectory::ConstSharedPtr& trajectory);
    void listenerSignalingChannelState(
        const catix_messages::msg::SignalingChannelState::ConstSharedPtr& signalingChannelState);
    void listenerSignalingDrop(const std_msgs::msg::Empty::ConstSharedPtr& dropEventMessage);

    void listenerCalibrationFirstPoint(
        const catix_messages::msg::CalibrationPointValue::ConstSharedPtr& calibrationPointValue);
    void listenerCalibrationSecondPoint(
        const catix_messages::msg::CalibrationPointValue::ConstSharedPtr& calibrationPointValue);
    void listenerCalibrationLowerLimit(
        const catix_messages::msg::CalibrationLimitValue::ConstSharedPtr& calibrationLimitValue);
    void listenerCalibrationUpperLimit(
        const catix_messages::msg::CalibrationLimitValue::ConstSharedPtr& calibrationLimitValue);

    void loadParameters();
    void buildSignalingChannelComponents();
    void buildServoComponents();
    void buildCalibrationTableComponents();

    bool canCommandServos(std::string& rejectionReason) const;
    bool moveToStandingPose(std::string& rejectionReason);
    void publishSimulationTrajectory();
    void updateServos();
    void publishHoldPosition();
    bool validateCalibration(size_t index, double signalStrength, double angle);
    void rejectCommand(const std::string& reason);

private:
    std::string backend;
    std::vector<std::string> jointNames;
    std::vector<int64_t> channelMapping;
    std::unique_ptr<ServoTrajectory> servoTrajectory;

    std::unique_ptr<servo::ISignalingController> signalingController;
    std::vector<std::shared_ptr<servo::ISignalingChannel>> channels;
    std::vector<std::shared_ptr<servo::ServoMG90S>> servos;
    std::unique_ptr<servo::CalibrationTable> calibrationTable;

    rclcpp::Publisher<ServoTrajectory::Trajectory>::SharedPtr publisherSimulation;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr standingPoseService;
    rclcpp::Subscription<catix_messages::msg::ServoState>::SharedPtr subscriberServo;
    rclcpp::Subscription<ServoTrajectory::Trajectory>::SharedPtr subscriberJointTrajectory;
    rclcpp::Subscription<catix_messages::msg::SignalingChannelState>::SharedPtr subscriberSignalingChannel;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr subscriberSignalingDrop;
    rclcpp::Subscription<catix_messages::msg::CalibrationPointValue>::SharedPtr subscriberCalibrationFirstPoint;
    rclcpp::Subscription<catix_messages::msg::CalibrationPointValue>::SharedPtr subscriberCalibrationSecondPoint;
    rclcpp::Subscription<catix_messages::msg::CalibrationLimitValue>::SharedPtr subscriberCalibrationLowerLimit;
    rclcpp::Subscription<catix_messages::msg::CalibrationLimitValue>::SharedPtr subscriberCalibrationUpperLimit;
    rclcpp::TimerBase::SharedPtr servoUpdateTimer;
};
