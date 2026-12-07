#pragma once

#include "ConfigurationReader/ConfigurationReader.hh"
#include "Robot/Robot.hpp"
#include "freertos/queue.h"
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

enum RequestType : uint32_t
{
    move,
    rotate,
    cancel,
    reboot,
    enterDebug,
    configure   // only in Debug: stores value of key in NVS, used after reboot
};
static_assert(sizeof(RequestType) == 4);

enum ResponseStatus : uint32_t
{
    succeded,
    failed
};
static_assert(sizeof(ResponseStatus) == 4);

constexpr std::size_t settingKeySize = 16;

struct __attribute__((packed)) Request
{
    uint8_t header;            // 1 byte, always 0x51
    RequestType type;
    float distanceInM;
    float rotationAngle;
    uint32_t id;
    uint8_t powerMode;
    char key[settingKeySize];
    uint32_t value;
};
static_assert(sizeof(Request) == 38);

struct __attribute__((packed)) Response
{
    uint32_t id;
    ResponseStatus status;
    uint32_t time;
};
static_assert(sizeof(Response) == 12);

struct __attribute__((packed)) StateFrame
{
    uint8_t type; // 1 byte, always 0x53
    State state;
};
static_assert(sizeof(StateFrame) == 5);

struct __attribute__((packed)) SettingFrame
{
    uint8_t type;             // 1 byte, always 0x55
    char key[settingKeySize];
    uint32_t value;
    uint8_t isLast;
};
static_assert(sizeof(SettingFrame) == 22);

/*
Driving interface via computer connection (DataExchanger).
Requests are queued and executed one at a time by own task, so sensor data is sent during moves.
Cancel, reboot and enter debug are handled at once, cancel drops queued requests and stops current move.
In Debug only configure works (stored in NVS, used after reboot), Debug is left only by reboot.
Received: REQUEST 0x51. Sent: RESPONSE 0x52, STATE 0x53, SETTING 0x55 (little-endian).
*/
class RobotAPI
{
public:
    RobotAPI(Robot &robot, ConfigurationReader &configurationReader);
    ~RobotAPI();

    void onRequest();

    int sendStatus();

private:
    static constexpr int maxQueuedRequests = 8;
    static constexpr int maxPendingResponses = maxQueuedRequests + 2;
    static constexpr int responsePacketSize = 1 + sizeof(Response);
    static constexpr int statePacketSize = sizeof(StateFrame);
    static constexpr int settingPacketSize = sizeof(SettingFrame);
    static constexpr int maxSettingsPerSend = 8;

    Robot &robot;
    DataExchanger &dataExchanger;
    ConfigurationReader &configurationReader;
    Request request{};
    uint8_t receiveBuffer[sizeof(Request)]{};
    uint8_t sendBuffer[maxSettingsPerSend * settingPacketSize + maxPendingResponses * responsePacketSize + statePacketSize]{};

    QueueHandle_t requestQueue;
    QueueHandle_t responseQueue;

    std::mutex cancelMutex;

    bool stateSent{false};
    State lastSentState{Calibrating};
    std::chrono::steady_clock::time_point lastStateSendTime{};

    std::vector<std::pair<std::string, uint32_t>> pendingSettings;
    std::size_t nextSetting{0};
    bool debugResponsePending{false};
    uint32_t debugRequestId{0};

    static void requestTask(void *arg);
    void processRequests();
    bool executeRequest(const Request &currentRequest);
    void cancelRequests();
    void scheduleReboot();
    void enterDebugMode(uint32_t id);
    bool configureSetting(const Request &configureRequest);
    int writeSettings(int length);
    void queueResponse(uint32_t id, ResponseStatus status, uint32_t timeInMs);
};
