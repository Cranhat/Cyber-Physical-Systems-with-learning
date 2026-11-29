#pragma once

#include "TCPserver.h"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace robot_bridge
{

// RequestType from robot/main/RobotAPI.hpp
enum class CommandType : uint32_t
{
    Move = 0,        // value in meters
    Rotate = 1,      // value in degrees
    Cancel = 2,      // robot stops the current move and drops its queue
    Reboot = 3,      // cancels, robot restarts ~1 s after the response (only way out of DEBUG)
    EnterDebug = 4,  // cancels, robot goes to DEBUG and sends all settings
    Configure = 5,   // only in DEBUG: robot stores `setting` under `key`, used after reboot
};

const char *toString(CommandType type);

// Move and rotate go through the PC queue one at a time, the other types are sent at once.
inline bool isMotion(CommandType type) { return type == CommandType::Move || type == CommandType::Rotate; }

struct Command
{
    CommandType type = CommandType::Move;
    float value = 0.0F;
    uint32_t id = 0;     // request id, given by RobotLink::enqueue()
    uint8_t power = 0;   // PWM duty x/255 (robot PowerMode), 0 = LinkConfig::power_mode
    std::string key{};   // Configure: setting name
    uint32_t setting = 0;  // Configure: new value (floats as their IEEE-754 bits)
};

// PowerMode values from robot/main/Motor/Motor.hpp; the robot rejects requests below kMinPower.
constexpr uint8_t kMinPower = 100;  // ultraSlow (slow = 150, normal = 180, fast = 220, overdrive = 255)

// Robot settings (robot/main/ConfigurationReader/defaultConfig.hh): key -> raw uint32.
using Settings = std::map<std::string, uint32_t>;

// Settings carry no type on the wire. Integers in defaultConfig are small, floats are stored as their
// bits, which are >= 2^23 for every float that is not tiny or zero.
bool looksLikeFloat(uint32_t bits);
std::string formatSetting(uint32_t bits);     // "2500", "0.016", "20"
std::string formatSettingRaw(uint32_t bits);  // "2500 (0x451c4000)", exact value for programs

// Outcome of one command: the robot's RESPONSE, or a failure detected on the PC side.
struct CommandResult
{
    Command command;
    bool ok = false;
    std::string reason;           // empty when ok
    std::optional<uint32_t> robot_time_ms;  // from the RESPONSE, if there was one
};

enum class LinkState
{
    WaitingForConnection,
    Idle,
    Executing,
    Unresponsive,
};

const char *toString(LinkState state);

struct LinkConfig
{
    uint16_t port = 3000;
    double idle_timeout_s = 1.0;      // no data for this long -> UNRESPONSIVE
    double drop_after_s = 5.0;        // UNRESPONSIVE this long -> close the connection
    // The robot ends a move / rotation itself after maxMoveTime / maxRotationTime
    // (robot/main/Config.hpp) and answers, so no RESPONSE after this + margin = robot fault.
    double max_move_time_s = 20.0;
    double max_rotation_time_s = 10.0;
    double response_margin_s = 3.0;   // added to the response timeout, also the timeout of cancel/reboot/...
    std::size_t max_queue = 32;
    uint8_t power_mode = 150;          // default duty of a command (robot `slow`)
};

struct LinkStatus
{
    LinkState state = LinkState::WaitingForConnection;
    std::optional<RobotState> robot_state;  // last STATE packet of this connection
    std::string peer;
    double seconds_since_last_packet = -1.0;
    std::size_t queue_length = 0;
    std::optional<Command> current_command;
    std::size_t pending_requests = 0;  // cancel/reboot/enter debug/configure waiting for a RESPONSE
    bool rebooting = false;            // reboot accepted, waiting for the robot to reconnect
    Settings settings;                 // last full set of SETTING packets
    uint64_t commands_sent = 0, commands_completed = 0, commands_failed = 0;
    uint64_t connections = 0, faults = 0;
    std::string last_error;
};

// Sends motion commands to the robot one at a time: the next `Request` goes out only after the
// RESPONSE with the id of the previous one (or after it failed on the PC side).
// Cancel, reboot, enter debug and configure skip the queue and are sent at once.
class RobotLink
{
public:
    explicit RobotLink(LinkConfig config);
    ~RobotLink();

    // Set before start(). Sensor callbacks run on the receiving thread. `log`, `onResult` and
    // `onSettings` may be called while the internal lock is held, so they must not call back into RobotLink.
    std::function<void(const LiData &)> onLidar;
    std::function<void(const MotionFrame &)> onMotion;  // robot velocity + heading estimate, every loop
    std::function<void(const CommandResult &)> onResult;
    std::function<void(const Settings &)> onSettings;   // all settings, after an ENTER DEBUG request
    std::function<void(bool isWarning, const std::string &)> log;

    void start();
    void stop();

    // Thread-safe. Return the request id, 0 when the command was rejected.
    // Cancel / reboot / enter debug also drop the PC queue (answered as failed).
    uint32_t enqueue(const Command &command, std::string *error = nullptr);
    // Configure with a value given as text: parsed as float or integer depending on the current
    // value of the setting, so ENTER DEBUG must have been answered first. "0x..." = raw bits.
    uint32_t configure(const std::string &key, const std::string &value, std::string *error = nullptr);
    std::size_t clearQueue();
    LinkStatus status() const;

    // 38-byte packed `Request` from robot/main/RobotAPI.hpp:
    // uint8 0x51, uint32 type, float distanceInM, float rotationAngle, uint32 id, uint8 powerMode,
    // char key[16], uint32 value
    static constexpr uint8_t kRequestType = 0x51;
    static constexpr std::size_t kKeySize = 16;
    static constexpr std::size_t kMaxKeyLength = 15;  // NVS key limit on the robot
    static constexpr std::size_t kRequestSize = 38;
    static void encodeRequest(const Command &c, uint8_t out[kRequestSize]);
    static std::string describe(const Command &c);

private:
    using Clock = std::chrono::steady_clock;

    static constexpr float kMaxDistanceM = 2.0F;
    static constexpr float kMaxAngleDeg = 360.0F;
    // The robot restarts ~1 s after answering reboot without closing the socket, so it is closed here.
    static constexpr double kRebootCloseAfterS = 1.5;

    struct Pending
    {
        Command command;
        Clock::time_point sentAt;
    };

    static double seconds(Clock::duration d);

    void receiveLoop();
    void controlLoop();
    void onConnected();
    void onDisconnected();
    void onPacket();
    void onResponse(const ResponseFrame &response);
    void onState(RobotState state);
    void onSetting(const SettingFrame &setting);
    void tick();
    bool sendUrgent(Clock::time_point now);
    void fault(const std::string &reason);
    void complete(const Command &command, bool ok, const std::string &reason, std::optional<uint32_t> robotTimeMs);
    void finish(bool ok, const std::string &reason, std::optional<uint32_t> robotTimeMs = std::nullopt);
    void dropQueue(const std::string &reason);
    void failUnanswered(const std::string &reason);
    void setState(LinkState state);
    void say(bool isWarning, const std::string &message);
    uint32_t takeId();

    LinkConfig config_;
    std::string portString_;  // TCPserver keeps a pointer to it
    TCPserver server_;
    std::thread receiver_, controller_;
    std::atomic<bool> running_{false};
    std::atomic<bool> receiverDone_{false};

    mutable std::mutex mutex_;  // guards everything below
    LinkStatus status_;
    std::deque<Command> queue_;    // move / rotate, sent one at a time
    std::deque<Command> urgent_;   // cancel / reboot / enter debug / configure, sent on the next tick
    std::deque<Pending> pending_;  // urgent requests sent, waiting for their RESPONSE
    Settings incomingSettings_;
    uint32_t nextId_ = 1;
    uint32_t cancelledId_ = 0;     // motion request stopped by cancel/reboot/enter debug, its failure is expected
    std::string dropReason_;
    bool havePacket_ = false;
    bool sawProcessing_ = false;  // robot reported PROCESSING since the current command was sent
    double timeout_s_ = 0.0;
    Clock::time_point lastPacket_, sentAt_, stateSince_, rebootAt_;
};

}  // namespace robot_bridge
