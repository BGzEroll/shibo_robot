// 台架专用入口。轮子悬空后，通过 UART 发送 RUN 才开始上电对齐和扫压。
#include "board.h"
#include "config.h"
#include "controller/leg.h"
#include "hw/battery.h"
#include "hw/sensor.h"
#include "hw/wheel.h"
#include "sys_time.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cstdio>
#include <initializer_list>
#include <cinttypes>

namespace
{
    void sample(int left_mV, int right_mV, bool enable, unsigned duration_ms)
    {
        TickType_t wake = xTaskGetTickCount();
        for(unsigned ms = 0; ms < duration_ms; ms += 10)
        {
            const auto bus = battery::get();
            wheel::set_target(left_mV, right_mV, enable && bus.valid && !bus.low, bus.q15_per_mV);
            const auto enc = sensor::get_encoders();
            const auto p = wheel::forward_pair(enc.left_encoder.full_count, enc.right_encoder.full_count);
            const auto w = wheel::forward_pair(enc.left_encoder.speed_mrad_s, enc.right_encoder.speed_mrad_s);
            printf("W,%" PRIu64 ",%d,%d,%d,%.3f,%" PRId32 ",%" PRId32 ",%" PRId32 ",%" PRId32 "\n",
                sys_time::get_us_tick(), left_mV, right_mV, enable && bus.valid && !bus.low,
                bus.voltage_V, p.left, p.right, w.left, w.right);
            vTaskDelayUntil(&wake, pdMS_TO_TICKS(10));
        }
    }
}

extern "C" void app_main()
{
    if(!config::init() || !battery::init() || !leg::init() || !sensor::init()){return;}
    if(uart_driver_install(UART_NUM_0, 256, 0, 0, nullptr, 0) != ESP_OK){return;}
    puts("BENCH READY");
    constexpr char start[] = "RUN\n";
    unsigned pos = 0;
    while(start[pos])
    {
        char c;
        if(uart_read_bytes(UART_NUM_0, &c, 1, portMAX_DELAY) == 1)
        {
            pos = c == start[pos] ? pos + 1 : 0;
        }
    }
    sensor::package feedback{};
    const uint64_t deadline = sys_time::get_us_tick() + 22000000;
    while(!sensor::get_package(feedback))
    {
        if(sys_time::get_us_tick() >= deadline){puts("SENSOR FAILED");return;}
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if(!wheel::init(config::get().motor)){puts("ALIGN FAILED");return;}
    for(int side = 0; side < 2; ++side)
    {
        for(int mV : {100, 200, 350, 400, 450, 500, 550, 600, 1000})
        {
            for(int sign : {1, -1})
            {
                // 两次从静止开始的相同脉冲，分别观察零电压制动和卸力滑行。
                for(bool brake : {true, false})
                {
                    sample(side == 0 ? sign * mV : 0, side == 1 ? sign * mV : 0, true, 500);
                    sample(0, 0, brake, 600);
                    sample(0, 0, true, 350);
                }
            }
        }
    }
    wheel::set_target(0, 0, false, 0.0f);
    puts("BENCH DONE");
}
