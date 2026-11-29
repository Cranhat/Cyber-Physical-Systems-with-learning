#include "Accelerometer.hpp"
#include "esp_log.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cstdint>
#include <stdio.h>

static const char *TAG = "Accelerometer";

namespace
{
    constexpr uint8_t i2cAddress = 0x69;
    constexpr uint8_t cmdRegister = 0x7E;
    constexpr uint8_t dataRegister = 0x0C;
    constexpr int gyroscopeAxisCount = 3;
    constexpr int gyroscopeCalibrationSamples = 300;
    constexpr TickType_t gyroscopeCalibrationDelayTicks = pdMS_TO_TICKS(5);
    constexpr int gyroscopeZIndex = 4;
    constexpr float gyroscopeLsbPerDps = 65.6f; // range +-500 deg/s
    constexpr float degToRad = 3.14159265f / 180.0f;

    // Accelerometer axis pointing to robot front: 0 - x, 1 - y.
    // Set sign to -1 if pushing robot forward gives negative acceleration.
    constexpr int accelerationForwardAxis = 0;
    constexpr float accelerationForwardSign = 1.0f;
    constexpr int accelerationForwardIndex = 6 + accelerationForwardAxis * 2;
    constexpr float accelerationLsbPerMps2 = 16384.0f / 9.81f; // default range +-2 g

    int16_t readInt16(const uint8_t *buffer, int index)
    {
        return static_cast<int16_t>((static_cast<uint16_t>(buffer[index + 1]) << 8) | buffer[index]);
    }
}

Accelerometer::Accelerometer(I2c &i2c) : i2c(i2c)
{
    initializeI2c();
}

Accelerometer::~Accelerometer()
{
    isMeasuring = false;
}

void Accelerometer::initializeI2c()
{
    slave = i2c.createSlave(i2cAddress);
    calibrate();
}

void Accelerometer::calibrate()
{
    constexpr uint8_t calibrateCommands[3] = {0xB6, 0x11, 0x15};
    constexpr uint8_t calibrateCommandsSize = 3;

    for (int i = 0; i < calibrateCommandsSize; i++)
    {
        uint8_t currentReg[2] = {cmdRegister, calibrateCommands[i]};
        i2c.transmit(slave, cmdRegister, currentReg, 2);
        vTaskDelay(pdMS_TO_TICKS(200));
    }

    uint8_t gyroscopeRange[2] = {0x43, 0x02}; // +-500 deg/s
    i2c.transmit(slave, gyroscopeRange[0], gyroscopeRange, 2);

    // Read back, wrong range would make every angle wrong by a constant factor
    uint8_t gyroscopeRangeRead = 0xFF;
    i2c.transmitReceive(slave, gyroscopeRange[0], &gyroscopeRangeRead, 1);
    ESP_LOGI(TAG, "Gyroscope range register: 0x%02X (expected 0x%02X)", gyroscopeRangeRead, gyroscopeRange[1]);

    calibrateGyroscopeOffset();
}

void Accelerometer::calibrateGyroscopeOffset()
{
    std::array<int64_t, gyroscopeAxisCount> offsetSum{};
    int64_t accelerationForwardSum = 0;
    int validSamples = 0;

    for (int sample = 0; sample < gyroscopeCalibrationSamples; sample++)
    {
        if (!i2c.transmitReceive(slave, dataRegister, receiveBuffer, 12))
        {
            vTaskDelay(gyroscopeCalibrationDelayTicks);
            continue;
        }
        validSamples++;

        for (int axis = 0; axis < gyroscopeAxisCount; axis++)
        {
            offsetSum[axis] += readInt16(receiveBuffer, axis * 2);
        }
        // Robot stands still, so forward acceleration is only sensor offset and tilt
        accelerationForwardSum += readInt16(receiveBuffer, accelerationForwardIndex);

        vTaskDelay(gyroscopeCalibrationDelayTicks);
    }

    if (validSamples == 0)
    {
        ESP_LOGE(TAG, "Gyroscope calibration failed, no valid samples");
        return;
    }
    for (int axis = 0; axis < gyroscopeAxisCount; axis++)
    {
        gyroscopeOffset[axis] = static_cast<int16_t>(offsetSum[axis] / validSamples);
    }
    accelerationForwardOffset = static_cast<int16_t>(accelerationForwardSum / validSamples);
    ESP_LOGI(TAG, "Gyroscope calibration: %d of %d samples valid", validSamples, gyroscopeCalibrationSamples);

    ESP_LOGI(TAG, "Gyroscope offset: x=%d y=%d z=%d",
           gyroscopeOffset[0],
           gyroscopeOffset[1],
           gyroscopeOffset[2]);
    ESP_LOGI(TAG, "Acceleration forward offset: %d", accelerationForwardOffset);
}

bool Accelerometer::readMotion(float &gyroZ, float &accelForward)
{
    uint8_t buffer[12];
    if (!i2c.transmitReceive(slave, dataRegister, buffer, 12))
    {
        gyroZ = lastGyroZ;
        accelForward = lastAccelForward;
        return false;
    }

    const int correctedGyroscope = readInt16(buffer, gyroscopeZIndex) - gyroscopeOffset[2];
    const int correctedAcceleration = readInt16(buffer, accelerationForwardIndex) - accelerationForwardOffset;

    gyroZ = static_cast<float>(correctedGyroscope) / gyroscopeLsbPerDps * degToRad;
    accelForward = accelerationForwardSign * static_cast<float>(correctedAcceleration) / accelerationLsbPerMps2;
    lastGyroZ = gyroZ;
    lastAccelForward = accelForward;
    return true;
}
