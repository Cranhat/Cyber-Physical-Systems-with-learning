#pragma once

#include <atomic>
#include <cstdint>
#include "Accelerometer/Accelerometer.hpp"
#include "DataExchanger/DataExchanger.hpp"
#include "Led/Leds.hpp"
#include "Lidar/Lidar.hpp"
#include "Motor/MotorManager.hpp"

enum State : uint32_t
{
    Idle,
    Calibrating,
    Ready,
    Processing,
    Failure,
    Debug
};
static_assert(sizeof(State) == 4);

/*
Robot itself.
*/
class Robot
{
public:
    Robot(DataExchanger &dataExchanger, Accelerometer &accelerometer, Leds &leds, Lidar &lidar, MotorManager &motorManager);
    ~Robot();

    bool moveForDistance(float distanceInMeters, PowerMode powerMode = slow);
    bool rotateForAngle(float angleInDegrees, PowerMode powerMode = slow);
    void stopMotors();
    void cancelMove();
    void clearCancel();
    void setState(State newState);
    State getState() const;

    DataExchanger &dataExchanger;

private:
    void start();
    void stop();

    Accelerometer &accelerometer;
    Leds &leds;
    Lidar &lidar;
    MotorManager &motorManager;
    std::atomic<State> state{Calibrating};
};
