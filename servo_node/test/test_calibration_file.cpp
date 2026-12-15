#include "servo/CalibrationTable.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>

namespace
{
    using namespace std::chrono_literals;
    using Trigger = std_srvs::srv::Trigger;

    class CalibrationFileTest : public testing::Test
    {
    protected:
        static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
        static void TearDownTestSuite() { rclcpp::shutdown(); }

        void SetUp() override
        {
            std::string pattern = (std::filesystem::temp_directory_path() /
                "catixbot-calibration-XXXXXX").string();
            ASSERT_NE(mkdtemp(pattern.data()), nullptr);
            directory = pattern;
        }

        void TearDown() override
        {
            if (!directory.empty())
            {
                std::filesystem::remove_all(directory);
            }
        }

        std::filesystem::path directory;
    };

    std::string contents(const std::filesystem::path& path)
    {
        std::ifstream file(path);
        return {std::istreambuf_iterator<char>(file), {}};
    }
}

TEST_F(CalibrationFileTest, SavesCompleteCalibrationAndReloadsItAsRosParameters)
{
    const auto path = directory / "servo-calibration.yaml";
    {
        auto node = std::make_shared<rclcpp::Node>("servo_node");
        servo::CalibrationTable calibration(*node, 2);
        calibration.enableFileSaving(path.string());
        auto clientNode = std::make_shared<rclcpp::Node>("calibration_test");
        auto client = clientNode->create_client<Trigger>("/servo_node/save_calibration");
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node);
        executor.add_node(clientNode);
        ASSERT_TRUE(client->wait_for_service(5s));

        const auto save = [&]() {
            auto future = client->async_send_request(std::make_shared<Trigger::Request>());
            if (executor.spin_until_future_complete(future, 5s) != rclcpp::FutureReturnCode::SUCCESS)
            {
                return Trigger::Response::SharedPtr{};
            }
            return future.get();
        };

        ASSERT_TRUE(calibration.setFirstPoint(0, 10.0, -0.5));
        ASSERT_TRUE(calibration.setSecondPoint(0, 15.0, 0.5));
        auto result = save();
        ASSERT_NE(result, nullptr);
        EXPECT_FALSE(result->success);
        EXPECT_FALSE(std::filesystem::exists(path));

        ASSERT_TRUE(calibration.setFirstPoint(1, 16.0, -0.5));
        ASSERT_TRUE(calibration.setSecondPoint(1, 11.0, 0.5));
        ASSERT_TRUE(calibration.setLowerLimit(0, 9.5));
        ASSERT_TRUE(calibration.setUpperLimit(1, 17.0));
        result = save();
        ASSERT_NE(result, nullptr);
        ASSERT_TRUE(result->success) << result->message;
        const auto saved = contents(path);
        ASSERT_FALSE(saved.empty());

        calibration.resetPoints(0);
        result = save();
        ASSERT_NE(result, nullptr);
        EXPECT_FALSE(result->success);
        EXPECT_EQ(contents(path), saved);
    }

    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "--params-file", path.string()});
    rclcpp::Node reloaded("servo_node", options);
    servo::CalibrationTable restored(reloaded, 2);
    EXPECT_DOUBLE_EQ(reloaded.get_parameter("servo_0.FirstPointAngle").as_double(), -0.5);
    EXPECT_DOUBLE_EQ(reloaded.get_parameter("servo_0.LowerLimit").as_double(), 9.5);
    EXPECT_DOUBLE_EQ(reloaded.get_parameter("servo_1.FirstPointPercentage").as_double(), 16.0);
    EXPECT_DOUBLE_EQ(reloaded.get_parameter("servo_1.UpperLimit").as_double(), 17.0);
}
