#include <gtest/gtest.h>
#include "servo/ServoMg90S.h"
#include <limits>

class Channel : public servo::ISignalingChannel {
public:
    int writes = 0; double last = 0;
    bool setStrength(double value) override { ++writes; last = value; return true; }
};

TEST(Servo, UncalibratedAndNonFiniteCommandsNeverReachPWM) {
    auto channel = std::make_shared<Channel>(); servo::ServoMG90S servo(0, channel);
    EXPECT_FALSE(servo.setAngle(0)); EXPECT_EQ(channel->writes, 0);
    servo::ServoParameters p; p.signalStrengthOffset = 12.; p.signalStrengthToAngleSlope = 10.;
    p.signalStrengthMinimum = 5.; p.signalStrengthMaximum = 20.; servo.setParameters(p);
    EXPECT_TRUE(servo.isCalibrated());
    EXPECT_FALSE(servo.setAngle(std::numeric_limits<double>::quiet_NaN()));
    EXPECT_FALSE(servo.setAngle(std::numeric_limits<double>::infinity()));
    EXPECT_EQ(channel->writes, 0);
    EXPECT_TRUE(servo.setAngle(.1)); EXPECT_DOUBLE_EQ(channel->last, 13.);
    EXPECT_TRUE(servo.setAngle(100)); EXPECT_DOUBLE_EQ(channel->last, 20.);
    p.signalStrengthMinimum = 19.; p.signalStrengthMaximum = 6.; servo.setParameters(p);
    EXPECT_FALSE(servo.setAngle(0)); EXPECT_EQ(channel->writes, 2);
}

TEST(Servo, ChecksStandingTargetAgainstCalibrationWithoutWritingPwm)
{
    auto channel = std::make_shared<Channel>();
    servo::ServoMG90S servo(0, channel);
    EXPECT_FALSE(servo.isAngleInCalibratedRange(0.0));

    servo::ServoParameters parameters;
    parameters.signalStrengthOffset = 12.0;
    parameters.signalStrengthToAngleSlope = -4.0;
    parameters.signalStrengthMinimum = 8.0;
    parameters.signalStrengthMaximum = 18.0;
    servo.setParameters(parameters);

    EXPECT_TRUE(servo.isAngleInCalibratedRange(-1.5));
    EXPECT_TRUE(servo.isAngleInCalibratedRange(1.0));
    EXPECT_FALSE(servo.isAngleInCalibratedRange(-1.6));
    EXPECT_FALSE(servo.isAngleInCalibratedRange(1.1));
    EXPECT_EQ(channel->writes, 0);
}
