#pragma once

#include "esp_err.h"
#include <map>
#include <string>
#include <cstdint>

/*
Keeps robot configuration (key -> uint32_t) in NVS, so values tuned on the robot survive reboot.
readConfig() loads stored values on top of defaults. When nothing is stored yet, defaults are saved.
Keys are at most NVS_KEY_NAME_MAX_SIZE - 1 (15) characters.
*/
class ConfigurationReader
{
public:
    ConfigurationReader();

    esp_err_t readConfig();
    esp_err_t saveConfig();
    esp_err_t eraseConfigFromNVS();
    std::map<std::string, uint32_t> &getConfigRef();
    uint32_t get(const std::string key);
    esp_err_t set(const std::string &key, uint32_t value);

private:
    esp_err_t initNVS();
    esp_err_t loadAndSaveDefaultConfig();

    static constexpr auto nvsNamespace = "robot_config";

    std::map<std::string, uint32_t> config;
    std::map<std::string, std::string> wifiConfig;
};
