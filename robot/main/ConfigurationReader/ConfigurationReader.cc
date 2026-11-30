#include "ConfigurationReader.hh"

#include "esp_log.h"
#include "nvs_flash.h"
#include "defaultConfig.hh"

static const char *TAG = "ConfigurationReader";


ConfigurationReader::ConfigurationReader()
    : config(defaultConfig)
{
}

uint32_t ConfigurationReader::get(const std::string key)
{
    const auto entry = config.find(key);
    if (entry == config.end())
    {
        ESP_LOGE(TAG, "Unknown key '%s', returning 0", key.c_str());
        return 0;
    }
    return entry->second;
}

esp_err_t ConfigurationReader::set(const std::string &key, uint32_t value)
{
    const auto entry = config.find(key);
    if (entry == config.end())
    {
        ESP_LOGW(TAG, "Unknown key '%s'", key.c_str());
        return ESP_ERR_NOT_FOUND;
    }
    if (key.size() >= NVS_KEY_NAME_MAX_SIZE)
    {
        ESP_LOGE(TAG, "Invalid key '%s' (1-%d characters allowed)", key.c_str(), NVS_KEY_NAME_MAX_SIZE - 1);
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = initNVS();
    if (err != ESP_OK)
    {
        return err;
    }

    nvs_handle_t handle;
    err = nvs_open(nvsNamespace, NVS_READWRITE, &handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "nvs_open failed: %s", esp_err_to_name(err));
        return err;
    }

    err = nvs_set_u32(handle, key.c_str(), value);
    if (err == ESP_OK)
    {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Storing %s failed: %s", key.c_str(), esp_err_to_name(err));
        return err;
    }

    entry->second = value;
    return ESP_OK;
}

esp_err_t ConfigurationReader::initNVS()
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_LOGW(TAG, "NVS partition needs erase (%s)", esp_err_to_name(err));
        err = nvs_flash_erase();
        if (err != ESP_OK)
        {
            return err;
        }
        err = nvs_flash_init();
    }

    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "NVS init failed: %s", esp_err_to_name(err));
    }

    return err;
}

esp_err_t ConfigurationReader::readConfig()
{
    esp_err_t err = initNVS();
    
    if (err != ESP_OK)
    {
        return err;
    }

    config = defaultConfig;

    nvs_handle_t handle;
    err = nvs_open(nvsNamespace, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND)
    {
        ESP_LOGI(TAG, "No stored config, saving defaults");
        return loadAndSaveDefaultConfig();
    }
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "nvs_open failed: %s", esp_err_to_name(err));
        return err;
    }

    nvs_iterator_t it = nullptr;
    esp_err_t res = nvs_entry_find_in_handle(handle, NVS_TYPE_U32, &it);
    while (res == ESP_OK)
    {
        nvs_entry_info_t info;
        nvs_entry_info(it, &info);

        // Keys not in defaults are left from older firmware, they are ignored
        if (config.find(info.key) == config.end())
        {
            ESP_LOGW(TAG, "Ignoring unknown stored key '%s'", info.key);
            res = nvs_entry_next(&it);
            continue;
        }

        uint32_t value = 0;
        err = nvs_get_u32(handle, info.key, &value);
        if (err == ESP_OK)
        {
            config[info.key] = value;
            ESP_LOGI(TAG, "%s = %lu", info.key, (unsigned long)value);
        }
        else
        {
            ESP_LOGW(TAG, "Failed to read %s: %s", info.key, esp_err_to_name(err));
        }
        res = nvs_entry_next(&it);
    }
    nvs_release_iterator(it);
    nvs_close(handle);

    if (res != ESP_ERR_NVS_NOT_FOUND)
    {
        ESP_LOGE(TAG, "Iterating config failed: %s", esp_err_to_name(res));
        return res;
    }
    return ESP_OK;
}

esp_err_t ConfigurationReader::saveConfig()
{
    esp_err_t err = initNVS();
    if (err != ESP_OK)
    {
        return err;
    }

    nvs_handle_t handle;
    err = nvs_open(nvsNamespace, NVS_READWRITE, &handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "nvs_open failed: %s", esp_err_to_name(err));
        return err;
    }

    for (const auto &[key, value] : config)
    {
        if (key.empty() || key.size() >= NVS_KEY_NAME_MAX_SIZE)
        {
            ESP_LOGE(TAG, "Invalid key '%s' (1-%d characters allowed)", key.c_str(), NVS_KEY_NAME_MAX_SIZE - 1);
            nvs_close(handle);
            return ESP_ERR_INVALID_ARG;
        }
        err = nvs_set_u32(handle, key.c_str(), value);
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to write %s: %s", key.c_str(), esp_err_to_name(err));
            nvs_close(handle);
            return err;
        }
    }

    err = nvs_commit(handle);
    nvs_close(handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "nvs_commit failed: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t ConfigurationReader::eraseConfigFromNVS()
{
    esp_err_t err = initNVS();
    if (err != ESP_OK)
    {
        return err;
    }

    nvs_handle_t handle;
    err = nvs_open(nvsNamespace, NVS_READWRITE, &handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "nvs_open failed: %s", esp_err_to_name(err));
        return err;
    }

    err = nvs_erase_all(handle);
    if (err == ESP_OK)
    {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Erasing config failed: %s", esp_err_to_name(err));
    }
    return err;
}

std::map<std::string, uint32_t> &ConfigurationReader::getConfigRef()
{
    return config;
}

esp_err_t ConfigurationReader::loadAndSaveDefaultConfig()
{
    config = defaultConfig;
    return saveConfig();
}
