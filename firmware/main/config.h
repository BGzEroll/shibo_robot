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

        float max_linear_m_s = board::drive_servos ? 0.60f : 0.40f;
        float max_yaw_rad_s = 2.0f;

        float arm_pitch_rad = 0.15f;
        // 固定腿前侧无挡板。后撑位置另由控制层按实测角度区分。
        float trip_pitch_rad = board::drive_servos ? 0.50f : 0.66f;

        float battery_low_V = 7.4f;
        float battery_recover_V = 7.5f;

        float roll_p = 8.0f;
        float roll_i = 30.0f;
        float roll_d = 0.0f;
        float roll_limit_count = 450.0f;

        float height_poly[4] =
        {
            4.6289047954e-12f, -9.3936274976e-08f, 1.5357902969e-04f, 0.042041568108f
        };

        // 舵机几何拟合表示腿长；质心到轮轴距离必须通过实测修正。
        float height_com_scale = 1.0f;
        float height_com_offset_m = 0.0f;
        bool height_feedback = false;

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
