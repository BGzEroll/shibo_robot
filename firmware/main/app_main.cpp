#include "config.h"
#include "board.h"
#include "hw/wheel.h"
#include "hw/sensor.h"
#include "controller/leg.h"
#include "hw/aux_servo.h"
#include "hw/battery.h"
#include "hw/gamepad.h"
#include "controller/control.h"
#include "controller/input.h"
#include "io/web.h"
#include "esp_log.h"
#include "io/monitor.h"
#include "sys_time.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/**
 * @brief 初始化固定硬件和应用任务，硬件失败时保留参数网页
 */
extern "C" void app_main(void)
{
    if(!config::init())
    {
        ESP_LOGE("app", "NVS initialization failed");
        return;
    }

    ESP_LOGI("app", "LQI left velocity constant %.9f", config::get().balance.gain_poly[0][2][3]);
    const bool web_ready = web::init();
    const bool battery_ready = battery::init();
    const bool legs_ready = leg::init();
    const bool aux_ready = aux_servo::init();
    bool sensors_ready = sensor::init({3,0,900,500});
    sensor::package sample{};
    if(sensors_ready)
    {
        // Keep both wheels off while the DMP converges on gravity.
        const uint64_t deadline = sys_time::get_us_tick() + 22000000;
        while(!(sensors_ready = sensor::get_package(sample)) && sys_time::get_us_tick() < deadline)
        {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
    const float pitch = sample.imu.angle[1] - config::get().balance.pitch_offset_rad;
    const float roll = sample.imu.angle[0];
    const bool alignment_allowed = board::drive_servos || control::alignment_pose(pitch, roll);
    const bool motors_ready = battery_ready && sensors_ready && legs_ready && alignment_allowed &&
        wheel::init(config::get().motor);
    const bool host_ready = host::init();
    if(sensors_ready && !alignment_allowed)
    {
        ESP_LOGW("app", "Alignment blocked: pitch %.3f roll %.3f. Reposition and restart.", pitch, roll);
    }
    const bool gamepad_ready = gamepad::init();
    const bool control_ready = control::init(motors_ready && (board::drive_servos || aux_ready));

    ESP_LOGI("app", "web=%d battery=%d leg=%d aux=%d sensor=%d motor=%d host=%d gamepad=%d control=%d",
        web_ready, battery_ready, legs_ready, aux_ready, sensors_ready, motors_ready,
        host_ready, gamepad_ready, control_ready);

    monitor::init();
}
