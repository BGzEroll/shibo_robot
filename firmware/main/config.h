#ifndef CONFIG_H
#define CONFIG_H

#include "board.h"
#include "controller/balance.h"
#include "hw/wheel.h"
#include "cJSON.h"

namespace config
{
    struct settings
    {
        balance::config balance;
        wheel::config motor;

        float max_linear_m_s = 0.40f;
        float max_yaw_rad_s = 2.0f;

        float arm_pitch_rad = 0.15f;
        // 固定腿前侧无挡板。后撑位置另由控制层按实测角度区分。
        float trip_pitch_rad = 0.66f;

        float battery_low_V = 7.4f;
        float battery_recover_V = 7.5f;

        char wifi_ssid[33] = {};
        char wifi_password[65] = {};

    };

    bool init();
    const settings &get();
    cJSON *to_json(const settings &value);
    bool from_json(const cJSON *json, settings &value);
    bool save(const settings &value);
}

#endif
