#include "servo/ServoMg90S.h"

#include <rclcpp/rclcpp.hpp>

//---------------------------------------------------------------

const double MG90S_POSSIBLE_MINIMUM_LIMIT = 5.0; // Based on MG90S datasheet
const double MG90S_POSSIBLE_MAXIMUM_LIMIT = 20.0; // Based on MG90S datasheet

//---------------------------------------------------------------

servo::ServoMG90S::ServoMG90S(uint8_t servoIndex, std::shared_ptr<servo::ISignalingChannel> signalingChannel)
    : servoIndex(servoIndex)
    , signalingChannel(signalingChannel)
{
    this->servoParameters.signalStrengthMinimum = MG90S_POSSIBLE_MINIMUM_LIMIT;
    this->servoParameters.signalStrengthMaximum = MG90S_POSSIBLE_MAXIMUM_LIMIT;
}

void servo::ServoMG90S::setParameters(servo::ServoParameters servoParameters)
{
    RCLCPP_DEBUG(rclcpp::get_logger("servo_node"), "Servo %d: set parameters: [offset: %f%%, slope: %f%%/rad, min: %f%%, max: %f%%]", this->servoIndex,
        servoParameters.signalStrengthOffset, servoParameters.signalStrengthToAngleSlope, servoParameters.signalStrengthMinimum, servoParameters.signalStrengthMaximum);

    this->servoParameters = servoParameters;
    fixIncorrectLimits();
}

bool servo::ServoMG90S::isCalibrated() const
{
    return !(!std::isfinite(servoParameters.signalStrengthToAngleSlope) || servoParameters.signalStrengthToAngleSlope == 0.0 || !std::isfinite(servoParameters.signalStrengthOffset) || !std::isfinite(servoParameters.signalStrengthMinimum) || !std::isfinite(servoParameters.signalStrengthMaximum) || servoParameters.signalStrengthMinimum < 5 || servoParameters.signalStrengthMaximum > 20 || servoParameters.signalStrengthMinimum > servoParameters.signalStrengthMaximum);
}

double servo::ServoMG90S::signalStrengthForAngle(double angleRadians) const
{
    return this->servoParameters.signalStrengthToAngleSlope * angleRadians +
        servoParameters.signalStrengthOffset;
}

bool servo::ServoMG90S::isAngleInCalibratedRange(double angleRadians) const
{
    if (!isCalibrated() || !std::isfinite(angleRadians)) { return false; }
    const double strength = signalStrengthForAngle(angleRadians);
    return strength >= servoParameters.signalStrengthMinimum && strength <= servoParameters.signalStrengthMaximum;
}

bool servo::ServoMG90S::setAngle(double angleRadians)
{
    if (!std::isfinite(angleRadians) || !isCalibrated()) { return false; }
    float signalStrengthPercentage = signalStrengthForAngle(angleRadians);

    if (signalStrengthPercentage > this->servoParameters.signalStrengthMaximum)
    {
        RCLCPP_WARN(rclcpp::get_logger("servo_node"), "Servo %d: provided angle %frad is greater than possible maximum",
            this->servoIndex, angleRadians);
        signalStrengthPercentage = this->servoParameters.signalStrengthMaximum;
        RCLCPP_INFO(rclcpp::get_logger("servo_node"), "Servo %d: result signal strength percentage decreased to %f%%",
            this->servoIndex, signalStrengthPercentage);
    }

    if (signalStrengthPercentage < this->servoParameters.signalStrengthMinimum)
    {
        RCLCPP_WARN(rclcpp::get_logger("servo_node"), "Servo %d: provided angle %frad is less than possible minimum",
            this->servoIndex, angleRadians);
        signalStrengthPercentage = this->servoParameters.signalStrengthMinimum;
        RCLCPP_INFO(rclcpp::get_logger("servo_node"), "Servo %d: result signal strength percentage increased to %f%%",
            this->servoIndex, signalStrengthPercentage);
    }

    return this->signalingChannel->setStrength(signalStrengthPercentage);
}

void servo::ServoMG90S::fixIncorrectLimits()
{
    if(this->servoParameters.signalStrengthMinimum < MG90S_POSSIBLE_MINIMUM_LIMIT)
    {
        RCLCPP_WARN(rclcpp::get_logger("servo_node"), "Servo %d: provided lower limit parameter value %f%% is lower than possible for MG90S",
            this->servoIndex, this->servoParameters.signalStrengthMinimum);
        this->servoParameters.signalStrengthMinimum = MG90S_POSSIBLE_MINIMUM_LIMIT;
        RCLCPP_INFO(rclcpp::get_logger("servo_node"), "Servo %d: result lower limit parameter value increased to %f%%",
            this->servoIndex, this->servoParameters.signalStrengthMinimum);
    }

    if(this->servoParameters.signalStrengthMaximum > MG90S_POSSIBLE_MAXIMUM_LIMIT)
    {
        RCLCPP_WARN(rclcpp::get_logger("servo_node"), "Servo %d: provided upper limit parameter value %f%% is greater than possible for MG90S",
            this->servoIndex, this->servoParameters.signalStrengthMaximum);
        this->servoParameters.signalStrengthMaximum = MG90S_POSSIBLE_MAXIMUM_LIMIT;
        RCLCPP_INFO(rclcpp::get_logger("servo_node"), "Servo %d: result upper limit parameter value decreased to %f%%",
            this->servoIndex, this->servoParameters.signalStrengthMaximum);
    }
}
