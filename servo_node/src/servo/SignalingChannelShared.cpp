#include "servo/SignalingChannelShared.h"

#include <rclcpp/rclcpp.hpp>

servo::SignalingChannelShared::SignalingChannelShared(uint8_t signalingChannelIndex,
    std::function<bool(double)> signalingChannelAccessor)
    : signalingChannelIndex(signalingChannelIndex)
    , signalingChannelAccessor(signalingChannelAccessor)
{
}

bool servo::SignalingChannelShared::setStrength(double strengthInPercentage)
{
    if (!this->signalingChannelAccessor)
    {
        RCLCPP_ERROR(rclcpp::get_logger("servo_node"), "Signaling channel %d: can't get access to channel", signalingChannelIndex);
        return false;
    }

    if (!this->signalingChannelAccessor(strengthInPercentage))
    {
        RCLCPP_ERROR(rclcpp::get_logger("servo_node"), "Signaling channel %d: setting channel strength failed", signalingChannelIndex);
        return false;
    }

    return true;
}
