#pragma once

#include <bit>
#include <cstdint>
#include <map>
#include <string>

// Floats are stored as float bits, keys are at most 15 characters (NVS limit)
const std::map<std::string, uint32_t> defaultConfig = {
    {"minDriveDuty", 50},
    {"minRotationDuty", 50},
    {"leftWheelRad", std::bit_cast<uint32_t>(static_cast<float>(0.016))},
    {"rightWheelRad", std::bit_cast<uint32_t>(static_cast<float>(0.016))},
    {"wheelTrack", std::bit_cast<uint32_t>(static_cast<float>(0.162))},
    {"rampSteps", 10},

    {"motorPwmFreq", 1000}, // Hz
    {"ledPwmFreq", 1000},    // Hz

    {"Kp_sync", std::bit_cast<uint32_t>(3000.0f)},
    {"Ki_sync", std::bit_cast<uint32_t>(500.0f)},
    {"Kd_sync", std::bit_cast<uint32_t>(50.0f)},
    {"maxSyncDuty", std::bit_cast<uint32_t>(60.0f)},

    {"Kp_position", std::bit_cast<uint32_t>(5000.0f)},
    {"Kp_rotBrake", std::bit_cast<uint32_t>(200.0f)},

    {"Kp_rotation", std::bit_cast<uint32_t>(300.0f)},
    {"Ki_rotation", std::bit_cast<uint32_t>(200.0f)},
    {"Kd_rotation", std::bit_cast<uint32_t>(30.0f)},

    {"Kp_balance", std::bit_cast<uint32_t>(0.05f)},
    {"maxBalanceDuty", std::bit_cast<uint32_t>(40.0f)},
};
