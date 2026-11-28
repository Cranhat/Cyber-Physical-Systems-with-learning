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
Drives robot with two motors: 1 – left, 2 – right.
Robot only moves straight (forward/backward) or rotates in place.

Straight moves use only encoders, every wheel has absolute target position
in encoder ticks since boot. A straight move shifts targets of both wheels by
the same number of ticks, each wheel drives toward its target and stops on
its own when it reaches it. Targets are moved from previous targets, not from
where wheels stopped, so overshoot of one move is taken back in the next one.
While driving straight:
  - duty ramps up at start and goes down close to target (not below minDriveDuty),
  - sync PID on progress difference between wheels slows down the wheel that is ahead,
    so robot drives straight and both wheels reach their targets together.

MotionEstimator is told which move is done (setMotion).
Rotations use its heading and turn rate, control loop runs after every estimate:
  - duty ramps up and goes down close to target like in straight moves (not below minRotationDuty),
    so PowerMode sets rotation duty the same way,
  - in the last degrees (settleZone) heading PID takes over, negative output turns back,
    so overshoot is corrected, output smaller than minRotationDuty is raised to it,
  - wheels turn in opposite directions, forward/backward drift of the robot is pushed back,
  - rotation is finished when heading stays within tolerance and robot almost stopped turning.
Target heading is kept across rotations, so error of one rotation and heading
drift of straight moves are corrected in the next rotation.
After rotation, wheel targets are set to where wheels stopped.

cancel() can be called from another task, move stops at its next control step
and returns false. Wheel targets and target heading are then set to where robot
stopped, so next move starts from there and does not finish the cancelled one.
Flag stays set until clearCancel(), so it is cleared before every new move.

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

    // Return false when move was cancelled
    bool moveForDistance(float distanceInMeters, PowerMode powerMode);
    bool rotateForAngle(float angleInDegrees, PowerMode powerMode);

    void stop();

    // Safe to call from other tasks
    void cancel();
    void clearCancel();

private:
    MotionEstimator &motionEstimator;
    const int rampSteps; // steps of duty ramp at move start
    // Controller gains, see defaultConfig.hh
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
    float targetHeading{0.0f}; // heading robot should have, since boot (rad, clockwise positive)
    std::atomic<bool> cancelRequested{false};

    int64_t distanceToTicks(int motorNumber, float distanceInMeters);
    bool driveToTargets(PowerMode powerMode);
    void setTargetsToCurrentPosition();
};
