#include "Pwm.hpp"
#include "esp_log.h"

static const char *TAG = "Pwm";

Pwm::Pwm(ledc_timer_t timer, uint32_t pwmFrequency)
    : timer(timer), pwmFrequency(pwmFrequency)
{
    ledc_timer_config_t config = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_8_BIT,
        .timer_num = timer,
        .freq_hz = pwmFrequency,
        .clk_cfg = LEDC_USE_RC_FAST_CLK,
        .deconfigure = false,
    };
    esp_err_t esp_ret = ledc_timer_config(&config);
    if (esp_ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to initialize pwm timer %d: %s", static_cast<int>(timer), esp_err_to_name(esp_ret));
        abort();
    }
}

Pwm::~Pwm() = default;

void Pwm::addChannel(gpio_num_t portNumber, uint8_t duty)
{
    if (pwmChannels.find(portNumber) != pwmChannels.end())
    {
        return;
    }
    pwmChannels.insert({portNumber, PwmChannel(portNumber, timer, duty)});
}

void Pwm::changeFrequency(uint32_t frequency)
{
    esp_err_t esp_ret = ledc_set_freq(LEDC_LOW_SPEED_MODE, timer, frequency);
    if (esp_ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to set frequency %lu Hz on timer %d: %s",
                 static_cast<unsigned long>(frequency), static_cast<int>(timer), esp_err_to_name(esp_ret));
        return;
    }
    pwmFrequency = frequency;
}
