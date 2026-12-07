#pragma once

#include <cstdint>
#include "driver/ledc.h"
#include "driver/gpio.h"

class PwmChannel
{
public:
    PwmChannel(gpio_num_t portNumber, ledc_timer_t timer, uint8_t duty);
    ~PwmChannel();

    void changeDuty(uint8_t duty);

    ledc_channel_t reserveNextChannel();

private:
    ledc_channel_t channel;
};
