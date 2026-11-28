#pragma once

#include "freertos/FreeRTOS.h"
#include <string>
#include "esp_event_base.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include <cstddef>
#include <cstdint>
#include <functional>
#include <utility>
#include <vector>

/*
TCP sender, receiver
*/

class DataExchanger
{
public:
    DataExchanger(const std::string ip, const uint16_t port, const std::string ssid, const std::string password);
    ~DataExchanger();

    static void wifiEventHandler(void *event_handler_arg, esp_event_base_t event_base, int32_t event_id, void *event_data);
    void connectToWifi();
    int createSocketAndConnect();
    void startTcpClient();
    void appendToSending(std::function<int()> method, uint8_t *bufferPointer);
    // Packet starts with header, bytes before it are skipped
    void appendToReceiving(std::function<void()> method, uint8_t *bufferPointer, std::size_t bufferSize, uint8_t header);
    void sendData(std::function<int()> method, uint8_t *bufferPointer);
    bool receiveData();

private:
    struct ReceivingEntry
    {
        std::function<void()> method;
        uint8_t *bufferPointer;
        std::size_t bufferSize;
        std::size_t bytesReceived;
        uint8_t header;
    };

    std::vector<std::pair<std::function<int()>, uint8_t *>> sendingVector;
    std::vector<ReceivingEntry> receivingVector;
    const std::string ip;
    const uint16_t port;
    const std::string ssid;
    const std::string password;

    int sock;
};
