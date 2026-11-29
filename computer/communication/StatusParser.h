#pragma once

#include "Socket.h"
#include <cstdint>
#include <string>

// RESPONSE packet (0x52, 1 + 12 B)
struct ResponseFrame
{
    uint32_t id;
    uint32_t status;   // 0 = succeeded, 1 = failed
    uint32_t time_ms;
};

// STATE packet (0x53, 1 + 4 B): robot state, on every change and every 10 s.
enum class RobotState : uint32_t
{
    Idle = 0,
    Calibrating = 1,
    Ready = 2,
    Processing = 3,
    Failure = 4,
    Debug = 5,  // left only by reboot
};

const char* toString(RobotState state);

// SETTING packet (0x55, 1 + 21 B): one robot setting, sent after an ENTER DEBUG request.
struct SettingFrame
{
    static constexpr int KEY_SIZE = 16;

    std::string key;     // at most 16 characters (no '\0' on the wire when it takes all 16)
    uint32_t value = 0;  // floats are sent as their IEEE-754 bits
    bool is_last = false;
};

class ResponseData
{
 public:
    explicit ResponseData(socket_t cfd);
    bool get_output() const { return output; }
    bool is_valid() const { return valid; }
    ResponseFrame get_data() const { return data; }

 private:
    ResponseFrame data{};
    bool output = false;
    bool valid = false;
};

class StateData
{
 public:
    explicit StateData(socket_t cfd);
    bool get_output() const { return output; }
    bool is_valid() const { return valid; }
    RobotState get_data() const { return data; }

 private:
    RobotState data = RobotState::Idle;
    bool output = false;
    bool valid = false;
};

class SettingData
{
 public:
    explicit SettingData(socket_t cfd);
    bool get_output() const { return output; }
    bool is_valid() const { return valid; }
    SettingFrame get_data() const { return data; }

 private:
    SettingFrame data{};
    bool output = false;
    bool valid = false;
};
