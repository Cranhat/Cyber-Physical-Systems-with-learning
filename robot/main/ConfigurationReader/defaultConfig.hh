#pragma once

#include <bit>
#include <cstdint>
#include <map>
#include <string>

const std::map<std::string, uint32_t> defaultConfig = {
    {"minDriveDuty", 100},
    {"minRotationDuty", 80},
    {"leftWheelRad", std::bit_cast<uint32_t>(static_cast<float>(0.016))},  // wheel radius (m)
    {"rightWheelRad", std::bit_cast<uint32_t>(static_cast<float>(0.016))}, // wheel radius (m)
    {"wheelTrack", std::bit_cast<uint32_t>(static_cast<float>(0.162))}, // distance between wheels (m)
    {"rampSteps", 20},                                                  // steps of duty ramp at move start

    // Floats below are stored as float bits. Keys are at most 15 characters (NVS limit)

    // Sync PID: duty difference between wheels from difference of their progress (m).
    // Wheel that is ahead is slowed down, the one behind sped up, so robot drives straight
    {"Kp_sync", std::bit_cast<uint32_t>(3000.0f)},  // 1 cm difference → 30 duty
    {"Ki_sync", std::bit_cast<uint32_t>(500.0f)},   // 1 cm held for 1 s → 5 duty more
    {"Kd_sync", std::bit_cast<uint32_t>(50.0f)},    // 1 cm/s difference → 0.5 duty, damps weaving
    {"maxSyncDuty", std::bit_cast<uint32_t>(60.0f)}, // limit of sync PID output

    // Braking close to target: duty per meter of remaining distance,
    // 2 cm left → 100 duty, at fast (220) braking starts ~4.4 cm before target
    {"Kp_position", std::bit_cast<uint32_t>(5000.0f)},

    // Braking close to target heading: duty per rad of remaining heading (like Kp_position),
    // at fast (220) braking starts ~42 deg before target
    {"Kp_rotBrake", std::bit_cast<uint32_t>(300.0f)},

    // Heading PID (duty per rad of heading error), only inside settleZone. Output is limited to PowerMode
    {"Kp_rotation", std::bit_cast<uint32_t>(300.0f)}, // 5 deg error → ~26 duty
    {"Ki_rotation", std::bit_cast<uint32_t>(200.0f)}, // pushes through friction in the last degrees
    {"Kd_rotation", std::bit_cast<uint32_t>(30.0f)},  // duty per rad/s of turn rate, brakes harder when approaching fast

    // Wheel balance: duty from sum of signed wheel distances (ticks). Pure rotation has sum 0,
    // otherwise robot also moves forward/backward, both wheels are pushed back against it
    {"Kp_balance", std::bit_cast<uint32_t>(0.05f)},       // ~400 ticks (1 cm) → 20 duty
    {"maxBalanceDuty", std::bit_cast<uint32_t>(40.0f)},   // limit of balance duty
};