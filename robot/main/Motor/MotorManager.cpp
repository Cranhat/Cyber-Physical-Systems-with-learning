#include "MotorManager.hpp"
#include "esp_log.h"

#include "Config.hpp"
#include "Motor/Pid.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <algorithm>
#include <bit>
#include <stdio.h>

static const char *TAG = "MotorManager";

using namespace config;

namespace
{
    uint8_t toDuty(float duty)
    {
        return static_cast<uint8_t>(std::clamp(duty, 0.0f, 255.0f));
    }
    class Ramp
    {
    public:
        Ramp(PowerMode powerMode, int rampSteps)
            : maxDuty(static_cast<float>(powerMode)), rampSteps(rampSteps), lastStepTime(xTaskGetTickCount())
        {
        }

        float duty()
        {
            if (step < rampSteps && xTaskGetTickCount() - lastStepTime >= rampStepDelay)
            {
                step++;
                lastStepTime = xTaskGetTickCount();
            }
            return maxDuty * static_cast<float>(std::max(step, 1)) / static_cast<float>(rampSteps);
        }

    private:
        const float maxDuty;
        const int rampSteps;
        int step{0};
        TickType_t lastStepTime;
    };
}

MotorManager::MotorManager(MotionEstimator &motionEstimator, ConfigurationReader &configReader)
    : motionEstimator(motionEstimator),
      rampSteps(static_cast<int>(configReader.get("rampSteps"))),
      Kp_sync(std::bit_cast<float>(configReader.get("Kp_sync"))),
      Ki_sync(std::bit_cast<float>(configReader.get("Ki_sync"))),
      Kd_sync(std::bit_cast<float>(configReader.get("Kd_sync"))),
      maxSyncDuty(std::bit_cast<float>(configReader.get("maxSyncDuty"))),
      Kp_position(std::bit_cast<float>(configReader.get("Kp_position"))),
      Kp_rotationBrake(std::bit_cast<float>(configReader.get("Kp_rotBrake"))),
      Kp_rotation(std::bit_cast<float>(configReader.get("Kp_rotation"))),
      Ki_rotation(std::bit_cast<float>(configReader.get("Ki_rotation"))),
      Kd_rotation(std::bit_cast<float>(configReader.get("Kd_rotation"))),
      Kp_balance(std::bit_cast<float>(configReader.get("Kp_balance"))),
      maxBalanceDuty(std::bit_cast<float>(configReader.get("maxBalanceDuty")))
{
}

void MotorManager::addMotor(const int motorNumber, Motor &motor)
{
    motors.insert({motorNumber, motor});
    targetTicks[motorNumber] = motor.getEncoderTicks();
}

void MotorManager::stop()
{
    for (auto &[motorNumber, motor] : motors)
    {
        motor.stop();
    }
}

void MotorManager::cancel()
{
    cancelRequested.store(true);
}

void MotorManager::clearCancel()
{
    cancelRequested.store(false);
}

void MotorManager::setTargetsToCurrentPosition()
{
    for (auto &[motorNumber, motor] : motors)
    {
        targetTicks[motorNumber] = motor.getEncoderTicks();
    }
    targetHeading = motionEstimator.getHeading();
}

int64_t MotorManager::distanceToTicks(int motorNumber, float distanceInMeters)
{
    const Encoder &encoder = motors.at(motorNumber).encoder;
    return std::lround(distanceInMeters / encoder.getCorrectedDistanceInMeters(1));
}

bool MotorManager::moveForDistance(float distanceInMeters, PowerMode powerMode)
{
    targetTicks[leftMotor] += distanceToTicks(leftMotor, distanceInMeters);
    targetTicks[rightMotor] += distanceToTicks(rightMotor, distanceInMeters);
    return driveToTargets(powerMode);
}

bool MotorManager::rotateForAngle(float angleInDegrees, PowerMode powerMode)
{
    // Positive angle turns clockwise: left wheel forward, right wheel backward.
    targetHeading += angleInDegrees * degToRad;
    if (std::abs(targetHeading - motionEstimator.getHeading()) < minRotation)
    {
        return true;
    }

    motionEstimator.setMotion(Motion::rotating);
    const float maxDuty = static_cast<float>(powerMode);

    Motor &left = motors.at(leftMotor);
    Motor &right = motors.at(rightMotor);
    const int64_t leftStart = left.getEncoderTicks();
    const int64_t rightStart = right.getEncoderTicks();

    Pid headingPid{Kp_rotation, Ki_rotation, Kd_rotation, maxDuty, controlDt};
    bool settling = false;
    Ramp ramp{powerMode, rampSteps};
    int settledSamples = 0;
    float elapsed = 0.0f;
    bool cancelled = false;

    while (true)
    {
        if (cancelRequested.load())
        {
            ESP_LOGI(TAG, "Rotation cancelled");
            cancelled = true;
            break;
        }

        motionEstimator.waitForEstimate();
        const float turnRate = motionEstimator.getTurnRate();
        const float error = targetHeading - motionEstimator.getHeading();

        if (std::abs(error) < headingTolerance && std::abs(turnRate) < settledTurnRate)
        {
            settledSamples++;
        }
        else
        {
            settledSamples = 0;
        }
        if (settledSamples >= settledSamplesNeeded)
        {
            break;
        }
        if (elapsed > maxRotationTime)
        {
            ESP_LOGE(TAG, "Rotation timeout, robot stuck?");
            break;
        }

        const float rampDuty = ramp.duty();
        float rotationDuty = 0.0f;
        if (std::abs(error) >= headingTolerance)
        {
            if (std::abs(error) < settleZone)
            {
                if (!settling)
                {
                    headingPid.reset();
                    settling = true;
                }
                const float pid = headingPid.update(error);
                const float dutyLimit = std::max(minRotationDuty, rampDuty);
                rotationDuty = std::copysign(std::clamp(std::abs(pid), minRotationDuty, dutyLimit), pid);
            }
            else
            {
                settling = false;
                const float brakeDuty = std::max(minRotationDuty, Kp_rotationBrake * std::abs(error));
                rotationDuty = std::copysign(std::min(rampDuty, brakeDuty), error);
            }
        }

        const int64_t translation = (left.getEncoderTicks() - leftStart) + (right.getEncoderTicks() - rightStart);
        const float balanceDuty = rotationDuty == 0.0f
                                      ? 0.0f
                                      : std::clamp(Kp_balance * static_cast<float>(translation), -maxBalanceDuty, maxBalanceDuty);

        const float leftDuty = rotationDuty - balanceDuty;
        const float rightDuty = -rotationDuty - balanceDuty;
        left.setDuty(leftDuty >= 0.0f, toDuty(std::abs(leftDuty)));
        right.setDuty(rightDuty >= 0.0f, toDuty(std::abs(rightDuty)));

        elapsed += controlDt;
    }

    stop();

    vTaskDelay(pdMS_TO_TICKS(200));
    motionEstimator.setMotion(Motion::still);
    if (cancelled)
    {
        setTargetsToCurrentPosition();
        return false;
    }
    targetTicks[leftMotor] = left.getEncoderTicks();
    targetTicks[rightMotor] = right.getEncoderTicks();
    return true;
}

bool MotorManager::driveToTargets(PowerMode powerMode)
{
    Motor &left = motors.at(leftMotor);
    Motor &right = motors.at(rightMotor);
    const int64_t leftStart = left.getEncoderTicks();
    const int64_t rightStart = right.getEncoderTicks();
    motionEstimator.setMotion(Motion::straight);

    std::map<int, bool> forward;
    std::map<int, bool> reached;
    for (auto &[motorNumber, motor] : motors)
    {
        const int64_t remaining = targetTicks.at(motorNumber) - motor.getEncoderTicks();
        forward[motorNumber] = remaining > 0;
        reached[motorNumber] = remaining == 0;
    }

    Pid syncPid{Kp_sync, Ki_sync, Kd_sync, maxSyncDuty, moveDt};

    Ramp ramp{powerMode, rampSteps};
    float elapsed = 0.0f;
    TickType_t lastWakeTime = xTaskGetTickCount();
    bool cancelled = false;

    while (true)
    {
        if (cancelRequested.load())
        {
            ESP_LOGI(TAG, "Move cancelled");
            stop();
            cancelled = true;
            break;
        }

        const float rampDuty = ramp.duty();

        bool allReached = true;
        float remainingSum = 0.0f;
        int movingCount = 0;
        for (auto &[motorNumber, motor] : motors)
        {
            if (reached.at(motorNumber))
            {
                continue;
            }
            const int64_t remaining = targetTicks.at(motorNumber) - motor.getEncoderTicks();
            if (forward.at(motorNumber) ? remaining <= 0 : remaining >= 0)
            {
                motor.stop();
                reached[motorNumber] = true;
            }
            else
            {
                remainingSum += std::abs(motor.encoder.getDistanceInMeters(remaining));
                movingCount++;
                allReached = false;
            }
        }

        if (allReached)
        {
            break;
        }
        if (elapsed > maxMoveTime)
        {
            ESP_LOGE(TAG, "Move timeout, robot stuck?");
            stop();
            break;
        }

        const float brakeDuty = std::max(minDriveDuty, Kp_position * remainingSum / static_cast<float>(movingCount));
        const float baseDuty = std::min(rampDuty, brakeDuty);

        const float leftProgress = std::abs(left.encoder.getDistanceInMeters(left.getEncoderTicks() - leftStart));
        const float rightProgress = std::abs(right.encoder.getDistanceInMeters(right.getEncoderTicks() - rightStart));
        const float syncDuty = syncPid.update(leftProgress - rightProgress);

        if (!reached.at(leftMotor))
        {
            left.setDuty(forward.at(leftMotor), toDuty(baseDuty - syncDuty));
        }
        if (!reached.at(rightMotor))
        {
            right.setDuty(forward.at(rightMotor), toDuty(baseDuty + syncDuty));
        }

        elapsed += moveDt;
        vTaskDelayUntil(&lastWakeTime, moveLoopDelay);
    }

    vTaskDelay(pdMS_TO_TICKS(200));
    motionEstimator.setMotion(Motion::still);
    if (cancelled)
    {
        setTargetsToCurrentPosition();
    }
    return !cancelled;
}
