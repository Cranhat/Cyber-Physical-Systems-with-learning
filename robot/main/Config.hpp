#pragma once

#include "freertos/FreeRTOS.h"
#include <cstdint>

// Duty is PWM duty in x/255, the same scale as PowerMode
namespace config
{
    constexpr float degToRad = 3.14159265f / 180.0f;

    constexpr int leftMotor = 1;
    constexpr int rightMotor = 2;

    // Straight moves
    constexpr TickType_t rampStepDelay = pdMS_TO_TICKS(50);
    constexpr TickType_t moveLoopDelay = 1; // 1 tick = 10 ms
    constexpr float moveDt = 0.010f;
    constexpr float minDriveDuty = 100.0f;
    constexpr float maxMoveTime = 20.0f; // s

    // Rotations
    constexpr float controlDt = 0.020f;
    constexpr float minRotation = 0.5f * degToRad;
    constexpr float minRotationDuty = 80.0f;
    constexpr float settleZone = 5.0f * degToRad;
    constexpr float headingTolerance = 1.0f * degToRad;
    constexpr float settledTurnRate = 5.0f * degToRad; // rad/s
    constexpr int settledSamplesNeeded = 5;
    constexpr int settleSamples = 10;
    constexpr float maxRotationTime = 10.0f; // s
    constexpr float gyroSaturationWarning = 450.0f * degToRad;

    // Motion estimation
    constexpr TickType_t estimationDelay = pdMS_TO_TICKS(20); // Kalman noise below is per step
    constexpr UBaseType_t estimationTaskPriority = 7;
    constexpr uint32_t estimationTaskStackSize = 4096;
    constexpr float gyroDirection = -1.0f; // heading is clockwise positive

    constexpr float q_angle = 0.000001f;
    constexpr float q_gyroBias = 0.0f;
    constexpr float r_angle = 0.25f;
    constexpr float p_gyroBias = 0.0f;
    constexpr float gyroBiasAveraging = 0.1f;

    constexpr float q_velocity = 0.0001f;
    constexpr float q_accelBias = 0.000001f;
    constexpr float r_velocity = 0.0004f;
    constexpr float p_accelBias = 0.01f;

    constexpr uint8_t velocityPacketType = 0x56;
    constexpr uint8_t anglePacketType = 0x41;
}
