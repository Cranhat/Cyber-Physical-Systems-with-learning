idf_component_register(SRCS 
    "Accelerometer/Accelerometer.cpp"
    "ConfigurationReader/ConfigurationReader.cc"
    "DataExchanger/DataExchanger.cpp" 
    "I2c/I2c.cpp"
    "I2c/I2cSlave.cpp"
    "Kalman/KalmanFilter.cpp"
    "Kalman/MotionEstimator.cpp"
    "Led/Led.cpp"
    "Led/Leds.cpp"
    "Lidar/Lidar.cpp"
    "Motor/Encoder.cpp"
    "Motor/Motor.cpp"
    "Motor/MotorManager.cpp"
    "Pwm/Pwm.cpp"
    "Pwm/PwmChannel.cpp"
    "Robot/Robot.cpp"
    "Uart/Uart.cpp"
    "RobotAPI.cpp"
    "main.cpp"
    REQUIRES esp_driver_uart
    REQUIRES esp_driver_i2c
    REQUIRES esp_driver_gpio
    REQUIRES esp_driver_ledc
    REQUIRES esp_wifi
    REQUIRES esp_http_server
    REQUIRES esp_http_client
    REQUIRES esp_eth
    REQUIRES esp_event
    REQUIRES nvs_flash
    REQUIRES esp_timer
    INCLUDE_DIRS ".")


# ---------- Environment (.env) ----------
set(ENV_FILE "${PROJECT_DIR}/.env")
if(NOT EXISTS "${ENV_FILE}")
    message(WARNING "${ENV_FILE} not found, using .env.example. Copy it to .env and fill in WiFi credentials")
    set(ENV_FILE "${PROJECT_DIR}/.env.example")
endif()

# Rerun CMake when the file changes
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${ENV_FILE}")

set(ENV_CONSTANTS "")
file(STRINGS "${ENV_FILE}" ENV_LINES)
foreach(line IN LISTS ENV_LINES)
    if(line MATCHES "^[ \t]*([A-Za-z_][A-Za-z0-9_]*)[ \t]*=[ \t]*(.*)$")
        set(key "${CMAKE_MATCH_1}")
        string(STRIP "${CMAKE_MATCH_2}" value)
        if(value MATCHES "^\"(.*)\"$" OR value MATCHES "^'(.*)'$")
            set(value "${CMAKE_MATCH_1}")
        endif()
        if(value MATCHES "^-?[0-9]+$")
            string(APPEND ENV_CONSTANTS "    constexpr int ${key} = ${value};\n")
        else()
            string(REPLACE "\\" "\\\\" value "${value}")
            string(REPLACE "\"" "\\\"" value "${value}")
            string(APPEND ENV_CONSTANTS "    constexpr const char *${key} = \"${value}\";\n")
        endif()
    endif()
endforeach()

set(ENV_HEADER_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")
# Written only when content changes, so unchanged .env does not trigger recompilation
file(CONFIGURE OUTPUT "${ENV_HEADER_DIR}/Env.hpp"
     CONTENT "#pragma once\n\n// Generated from .env by main/CMakeLists.txt, do not edit\nnamespace env\n{\n@ENV_CONSTANTS@}\n"
     @ONLY)
target_include_directories(${COMPONENT_LIB} PRIVATE "${ENV_HEADER_DIR}")
