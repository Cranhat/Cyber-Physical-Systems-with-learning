#pragma once

#include <atomic>
#include <cstdint>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "Accelerometer/Accelerometer.hpp"
#include "ConfigurationReader/ConfigurationReader.hh"
#include "Kalman/KalmanFilter.hpp"
#include "Motor/Encoder.hpp"

enum class Motion
{
    still,
    straight,
    rotating
};

struct __attribute__((packed)) KalmanFrame
{
    uint8_t type;
    float value;
    int64_t timeUs;
};
static_assert(sizeof(KalmanFrame) == 13);

/*
Estimates robot heading and velocity with two independent Kalman filters in own task (50 Hz).
Heading: gyroscope corrected slowly by encoders, kept across moves (rad, clockwise positive).
Gyroscope bias is learned only while robot stands still.
Velocity: accelerometer corrected by encoders, from 0 each move, accelerometer unused while rotating.
Estimates are sent to computer as VELOCITY 0x56 and ANGLE 0x41 packets.
*/
class MotionEstimator
{
public:
    MotionEstimator(Accelerometer &accelerometer, Encoder &leftEncoder, Encoder &rightEncoder, ConfigurationReader &configReader);

    void setMotion(Motion newMotion);
    void waitForEstimate();

    float getHeading() const;
    float getTurnRate() const;
    float getVelocity() const;

    int sendVelocity();
    int sendAngle();

    static constexpr int frameSize = sizeof(KalmanFrame);
    uint8_t velocityData[frameSize];
    uint8_t angleData[frameSize];

private:
    Accelerometer &accelerometer;
    Encoder &leftEncoder;
    Encoder &rightEncoder;
    const float wheelTrack;
    KalmanFilter headingFilter;
    KalmanFilter velocityFilter;
    std::atomic<Motion> motion{Motion::still};

    std::atomic<float> heading{0.0f};
    std::atomic<float> turnRate{0.0f};
    std::atomic<float> velocity{0.0f};
    std::atomic<int64_t> estimateTimeUs{0};
    SemaphoreHandle_t newEstimate;

    static void task(void *arg);
    void run();
};
