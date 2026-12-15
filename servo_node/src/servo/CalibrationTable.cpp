#include "servo/CalibrationTable.h"

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <system_error>
#include <unistd.h>

namespace
{
    void writeCalibrationFile(const std::string& path, const std::string& contents)
    {
        std::string temporaryPath = path + ".XXXXXX";
        const int file = mkstemp(temporaryPath.data());
        if (file < 0)
        {
            throw std::system_error(errno, std::generic_category(), "Cannot create " + path);
        }

        const auto written = write(file, contents.data(), contents.size());
        int error = written < 0 ? errno : 0;
        if (written >= 0 && static_cast<size_t>(written) != contents.size())
        {
            error = EIO;
        }
        if (error == 0 && fsync(file) != 0)
        {
            error = errno;
        }
        if (close(file) != 0 && error == 0)
        {
            error = errno;
        }
        if (error == 0 && rename(temporaryPath.c_str(), path.c_str()) != 0)
        {
            error = errno;
        }
        if (error != 0)
        {
            unlink(temporaryPath.c_str());
            throw std::system_error(error, std::generic_category(), "Cannot save " + path);
        }
    }
}

//---------------------------------------------------------------------------

std::string generateServoKey(size_t servoIndex)
{
    return "servo_" + std::to_string(servoIndex);
}

std::string generateFirstPointPercentageKey(std::string servoKey)
{
    return servoKey + ".FirstPointPercentage";
}

std::string generateFirstPointAngleKey(std::string servoKey)
{
    return servoKey + ".FirstPointAngle";
}

std::string generateSecondPointPercentageKey(std::string servoKey)
{
    return servoKey + ".SecondPointPercentage";
}

std::string generateSecondPointAngleKey(std::string servoKey)
{
    return servoKey + ".SecondPointAngle";
}

std::string generateLowerLimitKey(std::string servoKey)
{
    return servoKey + ".LowerLimit";
}

std::string generateUpperLimitKey(std::string servoKey)
{
    return servoKey + ".UpperLimit";
}

//---------------------------------------------------------------------------

servo::CalibrationTable::CalibrationTable(rclcpp::Node &nodeHandle, size_t tableSize)
    : tableListeners(tableSize)
    , tableInput(tableSize)
    , tableOutput(tableSize)
    , nodeHandle(nodeHandle)
{
    for (size_t i = 0; i < tableSize; ++i) {
        const auto key = generateServoKey(i);
        nodeHandle.declare_parameter(generateFirstPointPercentageKey(key), -1.0);
        nodeHandle.declare_parameter(generateFirstPointAngleKey(key), 0.0);
        nodeHandle.declare_parameter(generateSecondPointPercentageKey(key), -1.0);
        nodeHandle.declare_parameter(generateSecondPointAngleKey(key), 0.0);
        nodeHandle.declare_parameter(generateLowerLimitKey(key), 5.0);
        nodeHandle.declare_parameter(generateUpperLimitKey(key), 20.0);
    }
    loadAllCalibrationPoints();
    calculateAllCalibrations();
    loadAllLimits();
}

void servo::CalibrationTable::resetPoints(size_t index)
{
    if (index >= this->tableInput.size())
    {
        RCLCPP_ERROR(rclcpp::get_logger("servo_node"), "Calibration table: can't reset calibration points as index %zu is out of table range", index);
        return;
    }

    this->tableInput[index] = CalibrationPoints{};
    this->tableOutput[index].signalStrengthToAngleSlope = 0.0;
    notifyServoParameters(index);
}

bool servo::CalibrationTable::setFirstPoint(size_t index, double signalStrength, double rotateAngle)
{
    if (index >= this->tableInput.size())
    {
        RCLCPP_ERROR(rclcpp::get_logger("servo_node"), "Calibration table: can't set first calibration point as index %zu is out of table range", index);
        return false;
    }

    this->tableInput[index].firstPointSignalStrength = signalStrength;
    this->tableInput[index].firstPointRotateAngle = rotateAngle;
    return true;
}

bool servo::CalibrationTable::setSecondPoint(size_t index, double signalStrength, double rotateAngle)
{
    if (index >= this->tableInput.size())
    {
        RCLCPP_ERROR(rclcpp::get_logger("servo_node"), "Calibration table: can't set second calibration point as index %zu is out of table range", index);
        return false;
    }

    this->tableInput[index].secondPointSignalStrength = signalStrength;
    this->tableInput[index].secondPointRotateAngle = rotateAngle;

    if (!this->calculateIndexCalibration(index, this->tableInput[index]))
    {
        RCLCPP_ERROR(rclcpp::get_logger("servo_node"), "Calibration table: can't calculate calibration at index %zu", index);
        return false;
    }

    storeCalibrationPoints(generateServoKey(index), this->tableInput[index]);
    notifyServoParameters(index);
    return true;
}

bool servo::CalibrationTable::setLowerLimit(size_t index, double signalStrength)
{
    if (index >= this->tableOutput.size())
    {
        RCLCPP_ERROR(rclcpp::get_logger("servo_node"), "Calibration table: can't set lower limit in calibration table as index %zu is out of table range", index);
        return false;
    }

    if (!std::isfinite(signalStrength) || signalStrength < 5 || signalStrength > tableOutput[index].signalStrengthMaximum) return false;
    this->tableOutput[index].signalStrengthMinimum = signalStrength;
    storeLowerLimit(generateServoKey(index), signalStrength);
    notifyServoParameters(index);
    return true;
}

bool servo::CalibrationTable::setUpperLimit(size_t index, double signalStrength)
{
    if (index >= this->tableOutput.size())
    {
        RCLCPP_ERROR(rclcpp::get_logger("servo_node"), "Calibration table: can't set upper limit in calibration table as index %zu is out of table range", index);
        return false;
    }

    if (!std::isfinite(signalStrength) || signalStrength > 20 || signalStrength < tableOutput[index].signalStrengthMinimum) return false;
    this->tableOutput[index].signalStrengthMaximum = signalStrength;
    storeUpperLimit(generateServoKey(index), signalStrength);
    notifyServoParameters(index);
    return true;
}

void servo::CalibrationTable::subscribeListener(size_t index, std::shared_ptr<servo::IServo> servo)
{
    if (index >= this->tableListeners.size())
    {
        RCLCPP_ERROR(rclcpp::get_logger("servo_node"), "Calibration table: can't subscribe listener for calibration parameters "
            "as index %zu is out of table range", index);
        return;
    }

    tableListeners[index] = servo;
}

void servo::CalibrationTable::updateListeners()
{
    for (size_t i = 0; i < this->tableListeners.size(); ++i)
    {
        notifyServoParameters(i);
    }
}

void servo::CalibrationTable::enableFileSaving(const std::string& path)
{
    using Trigger = std_srvs::srv::Trigger;
    saveService = nodeHandle.create_service<Trigger>("~/save_calibration",
        [this, path](const std::shared_ptr<Trigger::Request>,
                     std::shared_ptr<Trigger::Response> response) {
            try
            {
                saveToFile(path);
                response->success = true;
                response->message = "Saved calibration to " + path;
            }
            catch (const std::exception& error)
            {
                response->success = false;
                response->message = error.what();
            }
        });
}

void servo::CalibrationTable::saveToFile(const std::string& path)
{
    std::ostringstream yaml;
    yaml.imbue(std::locale::classic());
    // Keep integer-valued doubles as doubles when ROS reads the YAML.
    yaml << std::setprecision(std::numeric_limits<double>::max_digits10) << std::showpoint
         << nodeHandle.get_fully_qualified_name() << ":\n  ros__parameters:\n";
    for (size_t i = 0; i < tableInput.size(); ++i)
    {
        const auto& points = tableInput[i];
        const auto& output = tableOutput[i];
        if (!isCalibrationPointsCorrect(points) ||
            !std::isfinite(output.signalStrengthOffset) ||
            !std::isfinite(output.signalStrengthToAngleSlope) || output.signalStrengthToAngleSlope == 0 ||
            !std::isfinite(output.signalStrengthMinimum) || !std::isfinite(output.signalStrengthMaximum) ||
            output.signalStrengthMinimum < 5 || output.signalStrengthMaximum > 20 ||
            output.signalStrengthMinimum > output.signalStrengthMaximum)
        {
            throw std::runtime_error("Servo " + std::to_string(i) + " is not calibrated.");
        }
        const auto key = generateServoKey(i);
        yaml << "    " << generateFirstPointPercentageKey(key) << ": " << points.firstPointSignalStrength << '\n'
             << "    " << generateFirstPointAngleKey(key) << ": " << points.firstPointRotateAngle << '\n'
             << "    " << generateSecondPointPercentageKey(key) << ": " << points.secondPointSignalStrength << '\n'
             << "    " << generateSecondPointAngleKey(key) << ": " << points.secondPointRotateAngle << '\n'
             << "    " << generateLowerLimitKey(key) << ": " << output.signalStrengthMinimum << '\n'
             << "    " << generateUpperLimitKey(key) << ": " << output.signalStrengthMaximum << '\n';
    }
    writeCalibrationFile(path, yaml.str());
}

bool servo::CalibrationTable::isCalibrationPointsCorrect(const CalibrationPoints &calibrationPoints)
{
    return std::isfinite(calibrationPoints.firstPointSignalStrength) && std::isfinite(calibrationPoints.secondPointSignalStrength) && std::isfinite(calibrationPoints.firstPointRotateAngle) && std::isfinite(calibrationPoints.secondPointRotateAngle) && calibrationPoints.firstPointSignalStrength >= 0.0 && calibrationPoints.secondPointSignalStrength >= 0.0 &&
        std::abs(calibrationPoints.firstPointRotateAngle - calibrationPoints.secondPointRotateAngle) > 0.0;
}

bool servo::CalibrationTable::calculateAllCalibrations()
{
    RCLCPP_DEBUG(rclcpp::get_logger("servo_node"), "Calibration table: calculate all calibrations");

    for (size_t i = 0; i < this->tableInput.size(); ++i)
    {
        calculateIndexCalibration(i, this->tableInput[i]);
    }
    return true;
}

bool servo::CalibrationTable::calculateIndexCalibration(size_t index, const CalibrationPoints &calibrationPoints)
{
    RCLCPP_DEBUG(rclcpp::get_logger("servo_node"), "Calibration table: calculate servo %zu calibration", index);

    if (!this->isCalibrationPointsCorrect(calibrationPoints))
    {
        RCLCPP_WARN(rclcpp::get_logger("servo_node"), "Calibration table: can't calculate calibration at index %zu as its points are incorrect. "
            "Repeat calibration procedure starting from the first point", index);
        return false;
    }

    CalibrationPoints modifiedCalibrationPoints = calibrationPoints;
    if (modifiedCalibrationPoints.firstPointRotateAngle > modifiedCalibrationPoints.secondPointRotateAngle)
    {
        std::swap(modifiedCalibrationPoints.firstPointRotateAngle, modifiedCalibrationPoints.secondPointRotateAngle);
        std::swap(modifiedCalibrationPoints.firstPointSignalStrength, modifiedCalibrationPoints.secondPointSignalStrength);
    }

    auto &servoParameters = this->tableOutput[index];
    servoParameters.signalStrengthToAngleSlope = (modifiedCalibrationPoints.secondPointSignalStrength - modifiedCalibrationPoints.firstPointSignalStrength) /
        (modifiedCalibrationPoints.secondPointRotateAngle - modifiedCalibrationPoints.firstPointRotateAngle);
    servoParameters.signalStrengthOffset = modifiedCalibrationPoints.firstPointSignalStrength -
        (servoParameters.signalStrengthToAngleSlope * modifiedCalibrationPoints.firstPointRotateAngle);
    return true;
}

void servo::CalibrationTable::loadAllCalibrationPoints()
{
    RCLCPP_DEBUG(rclcpp::get_logger("servo_node"), "Calibration table: load all calibration points");

    for (size_t i = 0; i < this->tableInput.size(); ++i)
    {
        const auto servoKey = generateServoKey(i);
        if (!this->nodeHandle.has_parameter(generateFirstPointPercentageKey(servoKey)) ||
            !this->nodeHandle.has_parameter(generateFirstPointAngleKey(servoKey)) ||
            !this->nodeHandle.has_parameter(generateSecondPointPercentageKey(servoKey)) ||
            !this->nodeHandle.has_parameter(generateSecondPointAngleKey(servoKey)))
        {
            RCLCPP_DEBUG(rclcpp::get_logger("servo_node"), "Calibration table: initialize parameter storage by default calibration points for '%s' key", servoKey.c_str());
            storeCalibrationPoints(servoKey, CalibrationPoints{});
        }
        else
        {
            this->tableInput[i] = loadCalibrationPoints(servoKey);
        }
    }
}

void servo::CalibrationTable::storeCalibrationPoints(std::string servoKey, const CalibrationPoints& calibrationPoints)
{
    if (!this->nodeHandle.has_parameter(generateFirstPointPercentageKey(servoKey))) { this->nodeHandle.declare_parameter(generateFirstPointPercentageKey(servoKey), calibrationPoints.firstPointSignalStrength); }
    else { this->nodeHandle.set_parameter(rclcpp::Parameter(generateFirstPointPercentageKey(servoKey), calibrationPoints.firstPointSignalStrength)); }
    if (!this->nodeHandle.has_parameter(generateFirstPointAngleKey(servoKey))) { this->nodeHandle.declare_parameter(generateFirstPointAngleKey(servoKey), calibrationPoints.firstPointRotateAngle); }
    else { this->nodeHandle.set_parameter(rclcpp::Parameter(generateFirstPointAngleKey(servoKey), calibrationPoints.firstPointRotateAngle)); }
    if (!this->nodeHandle.has_parameter(generateSecondPointPercentageKey(servoKey))) { this->nodeHandle.declare_parameter(generateSecondPointPercentageKey(servoKey), calibrationPoints.secondPointSignalStrength); }
    else { this->nodeHandle.set_parameter(rclcpp::Parameter(generateSecondPointPercentageKey(servoKey), calibrationPoints.secondPointSignalStrength)); }
    if (!this->nodeHandle.has_parameter(generateSecondPointAngleKey(servoKey))) { this->nodeHandle.declare_parameter(generateSecondPointAngleKey(servoKey), calibrationPoints.secondPointRotateAngle); }
    else { this->nodeHandle.set_parameter(rclcpp::Parameter(generateSecondPointAngleKey(servoKey), calibrationPoints.secondPointRotateAngle)); }
}

servo::CalibrationTable::CalibrationPoints servo::CalibrationTable::loadCalibrationPoints(std::string servoKey)
{
    RCLCPP_DEBUG(rclcpp::get_logger("servo_node"), "Calibration table: load calibration points by '%s' key", servoKey.c_str());

    CalibrationPoints calibrationPoints;
    if (this->nodeHandle.get_parameter(generateFirstPointPercentageKey(servoKey), calibrationPoints.firstPointSignalStrength) &&
        this->nodeHandle.get_parameter(generateFirstPointAngleKey(servoKey), calibrationPoints.firstPointRotateAngle) &&
        this->nodeHandle.get_parameter(generateSecondPointPercentageKey(servoKey), calibrationPoints.secondPointSignalStrength) &&
        this->nodeHandle.get_parameter(generateSecondPointAngleKey(servoKey), calibrationPoints.secondPointRotateAngle))
    {
        return calibrationPoints;
    }

    RCLCPP_ERROR(rclcpp::get_logger("servo_node"), "Calibration table: can't load calibration points by '%s' key from ROS", servoKey.c_str());
    return CalibrationPoints{};
}

void servo::CalibrationTable::loadAllLimits()
{
    RCLCPP_DEBUG(rclcpp::get_logger("servo_node"), "Calibration table: load all calibration limits");

    for (size_t i = 0; i < this->tableOutput.size(); ++i)
    {
        const auto servoKey = generateServoKey(i);
        if (!this->nodeHandle.has_parameter(generateLowerLimitKey(servoKey)) ||
            !this->nodeHandle.has_parameter(generateUpperLimitKey(servoKey)))
        {
            RCLCPP_DEBUG(rclcpp::get_logger("servo_node"), "Calibration table: initialize parameter storage by default limits for '%s' key", servoKey.c_str());
            storeLowerLimit(servoKey, SIGNAL_STRENGTH_MINIMUM_DEFAULT);
            storeUpperLimit(servoKey, SIGNAL_STRENGTH_MAXIMUM_DEFAULT);
        }
        else
        {
            this->tableOutput[i].signalStrengthMinimum = loadLowerLimit(servoKey);
            this->tableOutput[i].signalStrengthMaximum = loadUpperLimit(servoKey);
        }
    }
}

void servo::CalibrationTable::storeLowerLimit(std::string servoKey, double lowerLimit)
{
    RCLCPP_DEBUG(rclcpp::get_logger("servo_node"), "Calibration table: load lower limit by '%s' key", servoKey.c_str());

    if (!this->nodeHandle.has_parameter(generateLowerLimitKey(servoKey))) { this->nodeHandle.declare_parameter(generateLowerLimitKey(servoKey), lowerLimit); }
    else { this->nodeHandle.set_parameter(rclcpp::Parameter(generateLowerLimitKey(servoKey), lowerLimit)); }
}

double servo::CalibrationTable::loadLowerLimit(std::string servoKey)
{
    RCLCPP_DEBUG(rclcpp::get_logger("servo_node"), "Calibration table: load lower limit by '%s' key", servoKey.c_str());

    double lowerLimit = SIGNAL_STRENGTH_MINIMUM_DEFAULT;
    if (this->nodeHandle.get_parameter(generateLowerLimitKey(servoKey), lowerLimit))
    {
        RCLCPP_DEBUG(rclcpp::get_logger("servo_node"), "Calibration table: lower limit value %f%% loaded", lowerLimit);
    }
    else
    {
        RCLCPP_ERROR(rclcpp::get_logger("servo_node"), "Calibration table: can't load lower limit by '%s' key from ROS. Return %f%% value by default",
            servoKey.c_str(), lowerLimit);
    }

    return lowerLimit;
}

void servo::CalibrationTable::storeUpperLimit(std::string servoKey, double upperLimit)
{
    RCLCPP_DEBUG(rclcpp::get_logger("servo_node"), "Calibration table: load upper limit by '%s' key", servoKey.c_str());

    if (!this->nodeHandle.has_parameter(generateUpperLimitKey(servoKey))) { this->nodeHandle.declare_parameter(generateUpperLimitKey(servoKey), upperLimit); }
    else { this->nodeHandle.set_parameter(rclcpp::Parameter(generateUpperLimitKey(servoKey), upperLimit)); }
}

double servo::CalibrationTable::loadUpperLimit(std::string servoKey)
{
    RCLCPP_DEBUG(rclcpp::get_logger("servo_node"), "Calibration table: load upper limit by '%s' key", servoKey.c_str());

    double upperLimit = SIGNAL_STRENGTH_MAXIMUM_DEFAULT;
    if (this->nodeHandle.get_parameter(generateUpperLimitKey(servoKey), upperLimit))
    {
        RCLCPP_DEBUG(rclcpp::get_logger("servo_node"), "Calibration table: upper limit value %f%% loaded", upperLimit);
    }
    else
    {
        RCLCPP_ERROR(rclcpp::get_logger("servo_node"), "Calibration table: can't load upper limit by key '%s'. Return %f%% value by default",
            servoKey.c_str(), upperLimit);
    }

    return upperLimit;
}

void servo::CalibrationTable::notifyServoParameters(size_t index)
{
    if (this->tableListeners[index] == nullptr)
    {
        RCLCPP_WARN(rclcpp::get_logger("servo_node"), "Calibration table: can't notify listener by index '%zu' as it is not available", index);
        return;
    }

    this->tableListeners[index]->setParameters(tableOutput[index]);
}
