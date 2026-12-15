#include "config.h"
#include "board.h"
#include "hw/wheel.h"
#include "hw/sensor.h"
#include "controller/leg.h"
#include "driver/gpio.h"
#include "driver/uart_vfs.h"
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

    ESP_LOGI("app", "双轮速度 PI %u kHz", wheel::pi_khz);
    const bool web_ready = web::init();
    const bool battery_ready = battery::init();
    // UART 驱动在安装所在核分配中断。舵机和上位机都由 core 1 安装。
    struct uart_setup { TaskHandle_t caller; bool legs, host; } io{xTaskGetCurrentTaskHandle(), false, false};
    if(xTaskCreatePinnedToCore([](void *arg){
        auto &ports = *static_cast<uart_setup *>(arg);
        ports.legs = leg::init();
        ports.host = host::init();
        xTaskNotifyGive(ports.caller);
        vTaskDelete(nullptr);
    }, "ports", 4096, &io, 2, nullptr, 1) != pdPASS){return;}
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    const bool legs_ready = io.legs, host_ready = io.host;
    // 不驱动前挡板，信号脚保持低电平。
    gpio_config_t front{};
    front.pin_bit_mask = 1ULL << GPIO_NUM_15;
    front.mode = GPIO_MODE_OUTPUT;
    ESP_ERROR_CHECK(gpio_set_level(GPIO_NUM_15, 0));
    ESP_ERROR_CHECK(gpio_config(&front));
    bool sensors_ready = sensor::init();
    sensor::package sample{};
    if(sensors_ready)
    {
        // 静止校准陀螺零偏后才允许电角对齐。
        const uint64_t deadline = sys_time::get_us_tick() + 3000000;
        while(!(sensors_ready = sensor::get_package(sample)) && sys_time::get_us_tick() < deadline)
        {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
    const float pitch = sample.imu.pitch - config::get().balance.pitch_offset_rad;
    const float roll = sample.imu.roll;
    const bool alignment_allowed = control::alignment_pose(pitch, roll);
    const bool motors_ready = battery_ready && sensors_ready && legs_ready && alignment_allowed &&
        wheel::init(config::get().motor);
    if(sensors_ready && !alignment_allowed)
    {
        ESP_LOGW("app", "Alignment blocked: pitch %.3f roll %.3f. Reposition and restart.", pitch, roll);
    }
    const bool gamepad_ready = gamepad::init();
    const bool control_ready = control::init(motors_ready);

    ESP_LOGI("app", "web=%d battery=%d leg=%d sensor=%d motor=%d host=%d gamepad=%d control=%d",
        web_ready, battery_ready, legs_ready, sensors_ready, motors_ready,
        host_ready, gamepad_ready, control_ready);

    // 让蓝牙日志和监视帧共用 UART 发送队列，避免轮询写入打断遥测帧。
    if(host_ready){uart_vfs_dev_use_driver(0);}
    monitor::init();
}
