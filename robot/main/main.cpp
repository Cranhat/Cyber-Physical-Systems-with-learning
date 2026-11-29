#include "ConfigurationReader/ConfigurationReader.hh"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "driver/i2c_master.h"

#include <chrono>
#include <cstdint>
#include <thread>
#include <stdio.h>

#include "Robot/Robot.hpp"
#include "RobotAPI.hpp"
#include "Motor/MotorManager.hpp"
#include "Pwm/Pwm.hpp"
#include "DataExchanger/DataExchanger.hpp"
#include "Config.hpp"
#include "Env.hpp"
#include "Tests/Tests.hpp"
#include <cmath>

static const char *TAG = "main";

constexpr bool wifiEnabled = true;
constexpr bool sensorTest = false;
constexpr bool motorTest = false;
constexpr bool drivingTest = false;
constexpr bool rotationTest = false;

extern "C"
{
    void app_main(void);
}

namespace 
{

float to_float(uint32_t value)
{
    return std::bit_cast<float>(value);
}

uint16_t to_uint16t(uint32_t value)
{
    return static_cast<uint16_t>(value);
}

uint8_t to_uint8t(uint32_t value)
{
    return static_cast<uint8_t>(value);
}


}
void app_main()
{
    vTaskDelay(5000 / portTICK_PERIOD_MS);
    ESP_LOGI(TAG, "---initialize device---");

    static I2c i2c{0, 0, GPIO_NUM_8, GPIO_NUM_9};
    static Accelerometer accelerometer{i2c};

    static Lidar lidar{GPIO_NUM_43, GPIO_NUM_44, 230400};
    static DataExchanger dataExchanger(env::SERVER_IP, env::SERVER_PORT, env::WIFI_SSID, env::WIFI_PASSWORD);
    if (wifiEnabled)
    {
        dataExchanger.connectToWifi();
    }

    static Pwm pwm{10000};
    static Leds leds{pwm}; // empty for now

    gpio_install_isr_service(0);

    static ConfigurationReader reader;
    reader.readConfig();

    const auto leftWheelRadius = to_float(reader.get("leftWheelRad"));
    static Encoder encoderLeft(1, 7, GPIO_NUM_1, GPIO_NUM_2, leftWheelRadius, 50.0F / 50.0F); // motor 1 {10, 11}, encoders A - 1, B - 2
    static Motor motorLeft(GPIO_NUM_11, GPIO_NUM_10, encoderLeft, pwm);             // Motor 1

    const auto rightWheelRadius = to_float(reader.get("rightWheelRad"));
    // Right motor is mirrored, so channels are swapped to count positive when driving forward
    static Encoder encoderRight(2, 7, GPIO_NUM_5, GPIO_NUM_4, rightWheelRadius, 50.0F / 50.0F); // motor 2 {12, 13}, encoders A - 5, B - 4
    static Motor motorRight(GPIO_NUM_12, GPIO_NUM_13, encoderRight, pwm);            // Motor 2

    static MotionEstimator motionEstimator{accelerometer, encoderLeft, encoderRight, reader};
    static MotorManager motorManager{motionEstimator, reader};
    motorManager.addMotor(config::leftMotor, motorLeft);
    motorManager.addMotor(config::rightMotor, motorRight);

    static Robot robot{dataExchanger, accelerometer, leds, lidar, motorManager};
    static RobotAPI robotAPI{robot, reader};

    dataExchanger.appendToSending(std::bind(&Lidar::receiveData, &lidar), lidar.data);
    dataExchanger.appendToSending(std::bind(&MotionEstimator::sendVelocity, &motionEstimator), motionEstimator.velocityData);
    dataExchanger.appendToSending(std::bind(&MotionEstimator::sendAngle, &motionEstimator), motionEstimator.angleData);

    // Gyroscope bias is calibrated while robot stands still during delay below
    vTaskDelay(5000 / portTICK_PERIOD_MS);

    if (drivingTest){
        tests::driving(motorManager);
        return;
    }
    if (motorTest)
    {
        tests::motors(motorLeft, motorRight);
        return;
    }
    if (sensorTest)
    {
        tests::sensors(accelerometer, encoderLeft, encoderRight, reader);
    }
    if (rotationTest)
    {
        tests::rotation(motorManager);
        return;
    }

    ESP_LOGI(TAG, "---start tcp client---");

    xTaskCreate(
        [](void *arg)
        {
            static_cast<DataExchanger *>(arg)->startTcpClient();
            vTaskDelete(nullptr);
        },
        "tcp_client",
        8192,
        &dataExchanger,
        5,
        nullptr);

    ESP_LOGI(TAG, "---end ---");
};
