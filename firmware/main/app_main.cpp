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
    bool sensors_ready = sensor::init();
    if(sensors_ready)
    {
        // The first five seconds of MPU samples measure gyro bias. Keep both wheel drivers off.
        sensor::package sample{};
        const uint64_t deadline = sys_time::get_us_tick() + 8000000;
        while(!(sensors_ready = sensor::get_package(sample)) && sys_time::get_us_tick() < deadline)
        {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
    const bool motors_ready = battery_ready && sensors_ready && legs_ready && wheel::init(config::get().motor);
    const bool host_ready = host::init();
    const bool gamepad_ready = gamepad::init();
    const bool control_ready = control::init(motors_ready && (board::drive_servos || aux_ready));

    ESP_LOGI("app", "web=%d battery=%d leg=%d aux=%d sensor=%d motor=%d host=%d gamepad=%d control=%d",
        web_ready, battery_ready, legs_ready, aux_ready, sensors_ready, motors_ready,
        host_ready, gamepad_ready, control_ready);

    monitor::init();
}
