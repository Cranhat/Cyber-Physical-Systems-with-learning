#pragma once

#include "Uart/Uart.hpp"
#include <cstdint>

/*
Gets data from LiDAR sensor and converts it into packets sent further.
*/
class Lidar
{
public:
    Lidar(uint16_t TxPin, uint16_t RxPin, int baudRate);
    ~Lidar();

    uint8_t data[2048];

    int receiveData();

private:
    Uart uart;
    bool isReceiving = false;
};
