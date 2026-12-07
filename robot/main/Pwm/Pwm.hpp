#pragma once

#include "driver/ledc.h"
#include "driver/gpio.h"
#include <map>
#include "PwmChannel.hpp"

/*
Controls one LEDC timer and its channels, all of them share its frequency.
Devices needing different frequencies use separate Pwm objects with different timers.
*/
class Pwm
{
public:
    Pwm(ledc_timer_t timer, uint32_t pwmFrequency);
    ~Pwm();

    void addChannel(gpio_num_t portNumber, uint8_t duty);
    void changeFrequency(uint32_t frequency);
    uint32_t getFrequency() const { return pwmFrequency; }

    PwmChannel &operator[](gpio_num_t portNumber)
    {
        return pwmChannels.at(portNumber);
    }

private:
    const ledc_timer_t timer;
    uint32_t pwmFrequency;
    std::map<gpio_num_t, PwmChannel> pwmChannels;
};
