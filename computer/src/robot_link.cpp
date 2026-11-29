#include "robot_bridge/robot_link.hpp"

#include <algorithm>
#include <cerrno>
#include <charconv>
#include <cinttypes>
#include <cstdio>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <sstream>

namespace robot_bridge
{

double RobotLink::seconds(Clock::duration d) { return std::chrono::duration<double>(d).count(); }

const char *toString(CommandType type)
{
    switch (type)
    {
    case CommandType::Move:
        return "move";
    case CommandType::Rotate:
        return "rotate";
    case CommandType::Cancel:
        return "cancel";
    case CommandType::Reboot:
        return "reboot";
    case CommandType::EnterDebug:
        return "enter_debug";
    case CommandType::Configure:
        return "configure";
    }
    return "unknown";
}

bool looksLikeFloat(uint32_t bits) { return bits >= (1U << 23); }

std::string formatSetting(uint32_t bits)
{
    if (!looksLikeFloat(bits))
        return std::to_string(bits);
    float value;
    std::memcpy(&value, &bits, sizeof(value));
    char text[32];
    const auto end = std::to_chars(text, text + sizeof(text), value).ptr;  // shortest text giving the same float
    return std::string(text, end);
}

std::string formatSettingRaw(uint32_t bits)
{
    char raw[16];
    std::snprintf(raw, sizeof(raw), "0x%08" PRIx32, bits);
    return formatSetting(bits) + " (" + raw + ")";
}

std::string RobotLink::describe(const Command &c)
{
    std::ostringstream out;
    out << "#" << c.id << " " << toString(c.type);
    switch (c.type)
    {
    case CommandType::Move:
    case CommandType::Rotate:
        out << "(" << c.value << (c.type == CommandType::Move ? " m" : " deg");
        if (c.power != 0)
            out << ", power " << static_cast<int>(c.power);
        out << ")";
        break;
    case CommandType::Configure:
        out << "(" << c.key << " = " << formatSetting(c.setting) << ")";
        break;
    default:
        break;
    }
    return out.str();
}

void RobotLink::encodeRequest(const Command &c, uint8_t out[kRequestSize])
{
    const uint32_t type = static_cast<uint32_t>(c.type);
    const float distance = c.type == CommandType::Move ? c.value : 0.0F;
    const float angle = c.type == CommandType::Rotate ? c.value : 0.0F;
    const uint32_t value = c.type == CommandType::Configure ? c.setting : 0;
    std::memset(out, 0, kRequestSize);
    out[0] = kRequestType;
    std::memcpy(out + 1, &type, 4);
    std::memcpy(out + 5, &distance, 4);
    std::memcpy(out + 9, &angle, 4);
    std::memcpy(out + 13, &c.id, 4);
    out[17] = isMotion(c.type) ? c.power : 0;
    if (c.type == CommandType::Configure)
        std::memcpy(out + 18, c.key.data(), std::min(c.key.size(), kKeySize));  // rest stays '\0'
    std::memcpy(out + 34, &value, 4);
}

const char *toString(LinkState state)
{
    switch (state)
    {
    case LinkState::WaitingForConnection:
        return "WAITING_FOR_ROBOT";
    case LinkState::Idle:
        return "IDLE";
    case LinkState::Executing:
        return "EXECUTING";
    case LinkState::Unresponsive:
        return "UNRESPONSIVE";
    }
    return "UNKNOWN";
}

RobotLink::RobotLink(LinkConfig config)
    : config_(config), portString_(std::to_string(config.port)), server_(portString_.c_str())
{
    server_.onLidar = [this](const LiData &d) {
        onPacket();
        if (onLidar)
            onLidar(d);
    };
    server_.onMotion = [this](const MotionFrame &m) {
        onPacket();
        if (onMotion)
            onMotion(m);
    };
    server_.onResponse = [this](const ResponseFrame &r) { onResponse(r); };
    server_.onState = [this](RobotState s) { onState(s); };
    server_.onSetting = [this](const SettingFrame &s) { onSetting(s); };
}

RobotLink::~RobotLink() { stop(); }

void RobotLink::start()
{
    if (running_.exchange(true))
        return;
    receiver_ = std::thread(&RobotLink::receiveLoop, this);
    controller_ = std::thread(&RobotLink::controlLoop, this);
}

void RobotLink::stop()
{
    if (!running_.exchange(false))
        return;
    // wake the receiver if it is blocked in accept()/recv(); repeat in case it was between calls
    while (receiver_.joinable())
    {
        server_.shutdownSock();
        if (receiverDone_)
            receiver_.join();
        else
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    controller_.join();
}

uint32_t RobotLink::takeId()
{
    const uint32_t id = nextId_;
    nextId_ = nextId_ == UINT32_MAX ? 1 : nextId_ + 1;  // 0 is never used
    return id;
}

uint32_t RobotLink::enqueue(const Command &command, std::string *error)
{
    std::string why;
    const uint8_t power = command.power != 0 ? command.power : config_.power_mode;
    if (isMotion(command.type))
    {
        const float limit = command.type == CommandType::Move ? kMaxDistanceM : kMaxAngleDeg;
        if (!std::isfinite(command.value) || command.value == 0.0F || std::fabs(command.value) > limit)
            why = "value must be non-zero and within +/-" + std::to_string(limit);
        else if (power < kMinPower)
            why = "power must be at least " + std::to_string(kMinPower) + " (the robot does not move below it)";
    }
    else if (command.type == CommandType::Configure)
    {
        if (command.key.empty() || command.key.size() > kMaxKeyLength)
            why = "setting key must have 1.." + std::to_string(kMaxKeyLength) + " characters";
    }
    else if (command.type != CommandType::Cancel && command.type != CommandType::Reboot &&
             command.type != CommandType::EnterDebug)
    {
        why = "unknown command type";
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (why.empty())
    {
        if (isMotion(command.type))
        {
            if (status_.robot_state == RobotState::Debug)
                why = "robot is in DEBUG, only reboot leaves it";
            else if (status_.rebooting)
                why = "robot is rebooting";
            else if (queue_.size() >= config_.max_queue)
                why = "command buffer is full";
        }
        else if (status_.state == LinkState::WaitingForConnection)
            why = "robot is not connected";
        else if (status_.rebooting)
            why = "robot is rebooting";
        else if (command.type == CommandType::Configure && status_.robot_state != RobotState::Debug)
            why = "configure works only in DEBUG, send enter_debug first";
    }
    if (!why.empty())
    {
        if (error)
            *error = why;
        return 0;
    }

    Command queued = command;
    queued.id = takeId();
    if (isMotion(queued.type))
    {
        queued.power = power;
        queue_.push_back(queued);
        return queued.id;
    }
    queued.power = 0;
    if (queued.type != CommandType::Configure)
        dropQueue(std::string(toString(queued.type)) + " requested");  // the robot drops its queue too
    urgent_.push_back(queued);
    return queued.id;
}

uint32_t RobotLink::configure(const std::string &key, const std::string &value, std::string *error)
{
    auto reject = [error](const std::string &why) {
        if (error)
            *error = why;
        return 0U;
    };

    std::optional<uint32_t> current;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto it = status_.settings.find(key);
        if (it != status_.settings.end())
            current = it->second;
    }
    if (!current)
        return reject("unknown setting '" + key + "' (settings come with enter_debug)");

    const char *text = value.c_str();
    char *end = nullptr;
    errno = 0;
    Command command{CommandType::Configure};
    command.key = key;
    if (value.size() > 2 && value[0] == '0' && (value[1] == 'x' || value[1] == 'X'))
    {
        // raw bits, for clients that know the type of the setting better than looksLikeFloat()
        const unsigned long long n = std::strtoull(text + 2, &end, 16);
        if (*end != '\0' || errno == ERANGE || n > UINT32_MAX)
            return reject("'" + value + "' is not a 32-bit hex value");
        command.setting = static_cast<uint32_t>(n);
    }
    else if (looksLikeFloat(*current))
    {
        const float f = std::strtof(text, &end);
        if (end == text || *end != '\0' || errno == ERANGE || !std::isfinite(f))
            return reject("'" + key + "' is a float setting, '" + value + "' is not a float");
        std::memcpy(&command.setting, &f, sizeof(f));
    }
    else
    {
        const bool negative = value.find('-') != std::string::npos;
        const unsigned long long n = std::strtoull(text, &end, 10);
        if (negative || end == text || *end != '\0' || errno == ERANGE || n > UINT32_MAX)
            return reject("'" + key + "' is an integer setting (now " + std::to_string(*current) + "), '" + value +
                          "' is not a non-negative integer");
        command.setting = static_cast<uint32_t>(n);
    }
    return enqueue(command, error);
}

std::size_t RobotLink::clearQueue()
{
    std::lock_guard<std::mutex> lock(mutex_);
    const std::size_t count = queue_.size();
    for (const Command &c : queue_)
        if (onResult)
            onResult({c, false, "not sent: buffer cleared", std::nullopt});
    queue_.clear();
    return count;
}

LinkStatus RobotLink::status() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    LinkStatus s = status_;
    s.queue_length = queue_.size();
    s.pending_requests = urgent_.size() + pending_.size();
    s.seconds_since_last_packet = havePacket_ ? seconds(Clock::now() - lastPacket_) : -1.0;
    return s;
}

// ---------------------------------------------------------------------------
// Receiving thread
// ---------------------------------------------------------------------------

void RobotLink::receiveLoop()
{
    while (running_)
    {
        if (!server_.connectSock())  // bind + listen + accept (blocks until the robot connects)
        {
            server_.closeSock();
            if (running_)
            {
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    say(true, "cannot accept the robot on port " + portString_ + ", retrying");
                }
                std::this_thread::sleep_for(std::chrono::seconds(1));
            }
            continue;
        }

        onConnected();
        server_.receiveData();  // parses packets until the connection drops
        server_.closeSock();
        onDisconnected();
    }
    receiverDone_ = true;
}

void RobotLink::onConnected()
{
    std::lock_guard<std::mutex> lock(mutex_);
    status_.peer = server_.peer();
    status_.robot_state.reset();
    ++status_.connections;
    havePacket_ = false;
    lastPacket_ = Clock::now();
    setState(LinkState::Idle);
    say(false, "robot connected from " + status_.peer);
}

void RobotLink::onDisconnected()
{
    std::lock_guard<std::mutex> lock(mutex_);
    const bool isFault = running_ && !status_.rebooting;
    const std::string reason = !dropReason_.empty() ? dropReason_
                               : status_.rebooting  ? "robot is rebooting"
                               : isFault            ? "robot closed the connection or receive error"
                                                    : "bridge stopped";
    dropReason_.clear();
    status_.peer.clear();
    status_.robot_state.reset();
    status_.rebooting = false;
    havePacket_ = false;
    incomingSettings_.clear();
    if (status_.current_command)
        finish(false, "connection lost");
    failUnanswered("connection lost");
    if (isFault)
    {
        ++status_.faults;
        status_.last_error = reason;
    }
    if (running_)
        dropQueue("connection lost");
    say(isFault, "robot disconnected: " + reason);
    setState(LinkState::WaitingForConnection);
}

void RobotLink::onPacket()
{
    std::lock_guard<std::mutex> lock(mutex_);
    havePacket_ = true;
    lastPacket_ = Clock::now();

    if (status_.state == LinkState::Unresponsive)
    {
        say(false, "robot is sending data again - recovered");
        setState(LinkState::Idle);
    }
}

void RobotLink::onResponse(const ResponseFrame &response)
{
    onPacket();
    std::lock_guard<std::mutex> lock(mutex_);
    const bool ok = response.status == 0;

    if (status_.current_command && status_.current_command->id == response.id)
    {
        if (ok)
        {
            finish(true, "", response.time_ms);
        }
        else if (response.id == cancelledId_)
        {
            finish(false, "cancelled", response.time_ms);  // stopped on request, not a fault
        }
        else
        {
            ++status_.faults;
            status_.last_error = "robot rejected or failed " + describe(*status_.current_command);
            finish(false, "robot reported failure", response.time_ms);
            dropQueue("previous command failed");  // the next commands assume this one was done
        }
        return;
    }

    for (auto it = pending_.begin(); it != pending_.end(); ++it)
    {
        if (it->command.id != response.id)
            continue;
        const Command command = it->command;
        pending_.erase(it);
        std::string reason;
        if (!ok)
            reason = command.type == CommandType::Configure    ? "robot rejected it (unknown key or not in DEBUG)"
                     : command.type == CommandType::EnterDebug ? "replaced by a newer enter_debug"
                                                               : "robot reported failure";
        complete(command, ok, reason, response.time_ms);
        if (ok && command.type == CommandType::Reboot)
        {
            status_.rebooting = true;
            rebootAt_ = Clock::now();
        }
        return;
    }

    // e.g. the answer to a command that already failed here (timeout, reconnect)
    say(true, "response for request #" + std::to_string(response.id) + " that is not executing - ignored");
}

void RobotLink::onState(RobotState state)
{
    onPacket();
    std::lock_guard<std::mutex> lock(mutex_);
    if (status_.robot_state == state)
        return;
    status_.robot_state = state;
    say(state == RobotState::Failure, std::string("robot state: ") + ::toString(state));

    // The firmware sends the RESPONSE before the state change, so PROCESSING -> READY
    // without a RESPONSE means it was lost - no need to wait for the timeout.
    if (status_.state != LinkState::Executing)
        return;
    if (state == RobotState::Processing)
        sawProcessing_ = true;
    else if (sawProcessing_ && (state == RobotState::Ready || state == RobotState::Idle))
    {
        ++status_.faults;
        status_.last_error = "robot finished " + describe(*status_.current_command) + " without a response";
        finish(false, "robot is READY but sent no response");
        dropQueue("previous command has an unknown result");
    }
}

// All SETTING packets come before the RESPONSE of the enter debug request.
void RobotLink::onSetting(const SettingFrame &setting)
{
    onPacket();
    std::lock_guard<std::mutex> lock(mutex_);
    incomingSettings_[setting.key] = setting.value;
    if (!setting.is_last)
        return;
    status_.settings = incomingSettings_;
    incomingSettings_.clear();
    say(false, "received " + std::to_string(status_.settings.size()) + " robot settings");
    if (onSettings)
        onSettings(status_.settings);
}

// ---------------------------------------------------------------------------
// Control thread - sending commands + watchdog
// ---------------------------------------------------------------------------

void RobotLink::controlLoop()
{
    while (running_)
    {
        tick();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

// Sends cancel / reboot / enter debug / configure. Returns false when sending failed.
bool RobotLink::sendUrgent(Clock::time_point now)
{
    while (!urgent_.empty())
    {
        const Command command = urgent_.front();
        urgent_.pop_front();
        uint8_t request[kRequestSize];
        encodeRequest(command, request);
        ++status_.commands_sent;
        if (!server_.sendData(request, sizeof(request)))
        {
            complete(command, false, "send failed", std::nullopt);
            status_.last_error = "send failed";
            dropReason_ = "sending " + describe(command) + " failed";
            return false;
        }
        if (command.type == CommandType::EnterDebug)
            incomingSettings_.clear();
        if (command.type != CommandType::Configure && status_.current_command)
            cancelledId_ = status_.current_command->id;  // the robot answers it as failed
        pending_.push_back({command, now});
        say(false, "sent " + describe(command));
    }
    return true;
}

void RobotLink::tick()
{
    bool drop = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now = Clock::now();
        const double silence = seconds(now - lastPacket_);
        const double elapsed = seconds(now - sentAt_);

        if (status_.state != LinkState::WaitingForConnection && !sendUrgent(now))
        {
            if (status_.current_command)
                finish(false, "send failed");
            drop = true;
        }

        while (!pending_.empty() && seconds(now - pending_.front().sentAt) > config_.response_margin_s)
        {
            const Command command = pending_.front().command;
            pending_.pop_front();
            ++status_.faults;
            status_.last_error = "no response to " + describe(command);
            complete(command, false, "no response after " + std::to_string(config_.response_margin_s) + " s",
                     std::nullopt);
        }

        if (status_.rebooting)
        {
            // the robot stops sending without closing the socket - close it and wait for the reconnect
            if (!drop && seconds(now - rebootAt_) > kRebootCloseAfterS && dropReason_.empty())
            {
                dropReason_ = "robot is rebooting";
                drop = true;
            }
        }
        else if (!drop)
        {
            switch (status_.state)
            {
            case LinkState::WaitingForConnection:
                break;

            case LinkState::Idle:
                if (silence > config_.idle_timeout_s)
                {
                    fault("no data from the robot for " + std::to_string(silence) + " s");
                }
                else if (status_.robot_state == RobotState::Failure || status_.robot_state == RobotState::Debug)
                {
                    if (!queue_.empty())
                    {
                        status_.last_error = std::string("robot is in ") + ::toString(*status_.robot_state) + " state";
                        dropQueue(status_.last_error);
                    }
                }
                else if (status_.robot_state == RobotState::Processing ||
                         status_.robot_state == RobotState::Calibrating)
                {
                    // robot still busy (e.g. a request from before a reconnect) - wait for READY
                }
                else if (havePacket_ && pending_.empty() && !queue_.empty())
                {
                    const Command command = queue_.front();
                    queue_.pop_front();
                    uint8_t request[kRequestSize];
                    encodeRequest(command, request);
                    status_.current_command = command;
                    ++status_.commands_sent;
                    if (!server_.sendData(request, sizeof(request)))
                    {
                        finish(false, "send failed");
                        status_.last_error = "send failed";
                        dropReason_ = "sending " + describe(command) + " failed";
                        drop = true;
                        break;
                    }
                    timeout_s_ = (command.type == CommandType::Move ? config_.max_move_time_s
                                                                    : config_.max_rotation_time_s) +
                                 config_.response_margin_s;
                    sentAt_ = now;
                    sawProcessing_ = false;
                    setState(LinkState::Executing);
                    say(false,
                        "sent " + describe(command) + ", " + std::to_string(queue_.size()) + " more in buffer");
                }
                break;

            case LinkState::Executing:
                if (silence > config_.idle_timeout_s)
                    fault("robot stopped sending data during " + describe(*status_.current_command));
                else if (elapsed > timeout_s_)
                    fault("no response to " + describe(*status_.current_command) + " after " +
                          std::to_string(elapsed) + " s");
                break;

            case LinkState::Unresponsive:
                if (seconds(now - stateSince_) > config_.drop_after_s && dropReason_.empty())
                {
                    dropReason_ = "robot unresponsive - closing the connection, waiting for reconnect";
                    drop = true;
                }
                break;
            }
        }
    }
    if (drop)
        server_.shutdownSock();  // receiveData() returns, the receiving thread reconnects
}

void RobotLink::fault(const std::string &reason)
{
    ++status_.faults;
    status_.last_error = reason;
    say(true, "FAULT: " + reason + (queue_.empty() ? "" : " (buffer cleared)"));
    if (status_.current_command)
        finish(false, reason);
    dropQueue(reason);
    setState(LinkState::Unresponsive);
}

// Reports the result of a command that was sent to the robot.
void RobotLink::complete(const Command &command, bool ok, const std::string &reason,
                         std::optional<uint32_t> robotTimeMs)
{
    ++(ok ? status_.commands_completed : status_.commands_failed);
    std::string message = describe(command) + (ok ? " completed" : " FAILED: " + reason);
    if (robotTimeMs)
        message += " (robot: " + std::to_string(*robotTimeMs) + " ms)";
    say(!ok && reason != "cancelled", message);
    if (onResult)
        onResult({command, ok, ok ? "" : reason, robotTimeMs});
}

void RobotLink::finish(bool ok, const std::string &reason, std::optional<uint32_t> robotTimeMs)
{
    if (!status_.current_command)
        return;
    const Command command = *status_.current_command;
    status_.current_command.reset();
    complete(command, ok, reason, robotTimeMs);
    if (status_.state == LinkState::Executing)
        setState(LinkState::Idle);
}

// Commands that were never sent are reported as failed (not counted in commands_failed).
void RobotLink::dropQueue(const std::string &reason)
{
    if (queue_.empty())
        return;
    say(true, "dropping " + std::to_string(queue_.size()) + " buffered command(s): " + reason);
    for (const Command &c : queue_)
        if (onResult)
            onResult({c, false, "not sent: " + reason, std::nullopt});
    queue_.clear();
}

// Cancel / reboot / enter debug / configure that will not get a RESPONSE any more.
void RobotLink::failUnanswered(const std::string &reason)
{
    for (const Command &c : urgent_)
        if (onResult)
            onResult({c, false, "not sent: " + reason, std::nullopt});
    urgent_.clear();
    for (const Pending &p : pending_)
        complete(p.command, false, reason, std::nullopt);
    pending_.clear();
}

void RobotLink::setState(LinkState state)
{
    if (status_.state != state)
    {
        status_.state = state;
        stateSince_ = Clock::now();
    }
}

void RobotLink::say(bool isWarning, const std::string &message)
{
    if (log)
        log(isWarning, message);
}

}  // namespace robot_bridge
