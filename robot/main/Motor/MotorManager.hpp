#pragma once

#include <atomic>
#include <cmath>
#include <cstdint>
#include <map>
#include "driver/gpio.h"
#include "ConfigurationReader/ConfigurationReader.hh"
#include "Kalman/MotionEstimator.hpp"
#include "Motor/Motor.hpp"
#include "Motor/Encoder.hpp"

/*
Drives robot with two motors (1 – left, 2 – right), only straight or rotating in place.
Straight moves use encoders: each wheel drives to its absolute target in ticks,
sync PID keeps wheels together, duty ramps up and goes down close to target.
Rotations use MotionEstimator heading, heading PID corrects overshoot in the last degrees.
Target heading is kept across rotations, so errors are corrected in the next one.
cancel() is safe from other tasks, move stops at its next control step and returns false.
Both encoders must count up when robot drives forward.
*/
class MotorManager
{
public:
    MotorManager(MotionEstimator &motionEstimator, ConfigurationReader &configReader);

    Motor operator[](const int motorNumber)
    {
        return motors.at(motorNumber);
    }

    void addMotor(const int motorNumber, Motor &motor);

    bool moveForDistance(float distanceInMeters, PowerMode powerMode);
    bool rotateForAngle(float angleInDegrees, PowerMode powerMode);

    void stop();

    void cancel();
    void clearCancel();

private:
    MotionEstimator &motionEstimator;
    const int rampSteps;
    const float Kp_sync;
    const float Ki_sync;
    const float Kd_sync;
    const float maxSyncDuty;
    const float Kp_position;
    const float Kp_rotationBrake;
    const float Kp_rotation;
    const float Ki_rotation;
    const float Kd_rotation;
    const float Kp_balance;
    const float maxBalanceDuty;
    std::map<int, Motor> motors;
    std::map<int, int64_t> targetTicks; 
    float targetHeading{0.0f};
    std::atomic<bool> cancelRequested{false};

    int64_t distanceToTicks(int motorNumber, float distanceInMeters);
    bool driveToTargets(PowerMode powerMode);
    void setTargetsToCurrentPosition();
};
