cmake_minimum_required(VERSION 3.8)

project(servo_node)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(catix_messages REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(trajectory_msgs REQUIRED)

add_library(I2C STATIC src/lib/i2c/src/I2C.cpp)
target_include_directories(I2C PUBLIC src/lib/i2c/src)

add_library(PCA9685 STATIC src/lib/pca_9685/src/PCA9685.cpp)
target_include_directories(PCA9685 PUBLIC src/lib/pca_9685/src)
target_link_libraries(PCA9685 PUBLIC I2C)

add_executable(ServoNode 
  src/ServoNode.cpp
  src/ServoTrajectory.cpp
  src/servo/CalibrationTable.cpp
  src/servo/ServoMg90S.cpp
  src/servo/SignalingChannelShared.cpp
  src/servo/SignalingControllerPca9685.cpp)

target_compile_features(ServoNode PUBLIC cxx_std_17)
target_include_directories(ServoNode PRIVATE src)
target_link_libraries(ServoNode PCA9685)
ament_target_dependencies(ServoNode rclcpp catix_messages std_msgs std_srvs trajectory_msgs)

install(TARGETS ServoNode DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(servo_calibration
    test/test_servo.cpp
    src/servo/ServoMg90S.cpp)

  target_include_directories(servo_calibration PRIVATE src)
  ament_target_dependencies(servo_calibration rclcpp)

  ament_add_gtest(calibration_file test/test_calibration_file.cpp src/servo/CalibrationTable.cpp)
  target_compile_features(calibration_file PRIVATE cxx_std_17)
  target_include_directories(calibration_file PRIVATE src)
  ament_target_dependencies(calibration_file rclcpp std_srvs)

  ament_add_gtest(servo_trajectory test/test_trajectory.cpp src/ServoTrajectory.cpp)
  target_compile_features(servo_trajectory PRIVATE cxx_std_17)
  target_include_directories(servo_trajectory PRIVATE src)
  ament_target_dependencies(servo_trajectory rclcpp trajectory_msgs)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(servo_commands test/test_commands.py TIMEOUT 90)
endif()

ament_package()
