// 双轮悬空。收到 RUN 后对齐，每条单字节指令只采一段，关驱动后再传数据。
#include "config.h"
#include "controller/wheel_speed.h"
#include "hw/battery.h"
#include "hw/sensor.h"
#include "hw/wheel_math.h"
#include "sys_time.h"
#include "driver/uart.h"
#include "esp_rom_crc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace
{
    struct sample
    {
        uint32_t time_us;
        int32_t left_count, right_count;
        int16_t left_speed, right_speed, left_ref, right_ref;
        int16_t left_mV, right_mV, left_request, right_request;
        uint16_t bus_mV, limit_mV;
    };
    static_assert(sizeof(sample) == 32);
    constexpr int samples = 1500;
    sample trace[samples];
    constexpr int block_size = 480;
    uint32_t left_age_us, right_age_us;

    wheel::speed_target reference(char test, int ms, bool right)
    {
        if(ms < 100 || ms >= 1200){return {};}
        switch(test)
        {
            case 'l': return {ms < 650 ? 1000 : -1000};
            case 'x': return {(right ? -1 : 1) * (ms < 650 ? 2500 : -12000)};
            case 's': return {ms < 650 ? 5000 : -5000};
            case 'f': return {ms < 650 ? 15000 : -15000};
            case 'd': return {(right ? -1 : 1) * (ms < 650 ? -8000 : 8000)};
            case 'r':
            {
                const int t = ms - 100;
                if(t < 250){return {t * 60, 60};}
                if(t < 750){return {(500 - t) * 60, -60};}
                if(t < 1000){return {(t - 1000) * 60, 60};}
                return {};
            }
            default:
            {
                // 在 8 rad/s 工作点注入正弦，单独测量纯轮速指令的闭环响应。
                const int hz = test == 'a' ? 5 : test == 'b' ? 10 : test == 'c' ? 20 : 40;
                return {8000 + int32_t(lroundf(3000 * sinf(0.0062831853f * hz * (ms - 100))))};
            }
        }
    }

    int16_t milli(float value){return static_cast<int16_t>(lroundf(1000.0f * value));}

    bool run(char test)
    {
        wheel::speed_loop left(wheel::side::left), right(wheel::side::right);
        const int32_t ceiling = milli(config::get().motor.voltage_limit_V);
        TickType_t wake = xTaskGetTickCount();
        uint64_t last = sys_time::get_us_tick();
        left_age_us = right_age_us = 0;
        for(int i = 0; i < samples; ++i)
        {
            vTaskDelayUntil(&wake, pdMS_TO_TICKS(1));
            const auto enc = sensor::get_encoders();
            const auto bus = battery::get();
            const auto now = sys_time::get_us_tick();
            if(!bus.valid || bus.low || now - last > 5000 ||
               now - enc.left_encoder.timestamp_us > 5000 || now - enc.right_encoder.timestamp_us > 5000)
            {
                return false;
            }
            left_age_us = std::max<uint32_t>(left_age_us, now - enc.left_encoder.timestamp_us);
            right_age_us = std::max<uint32_t>(right_age_us, now - enc.right_encoder.timestamp_us);
            const uint32_t dt = now - last;
            last = now;
            const auto count = wheel::forward_pair(enc.left_encoder.full_count, enc.right_encoder.full_count);
            const auto speed = wheel::forward_pair(enc.left_encoder.speed_mrad_s, enc.right_encoder.speed_mrad_s);
            const auto l = reference(test, i, false);
            const auto r = reference(test, i, true);
            const int32_t limit = std::min(ceiling, bus.bus_mV * wheel::OUTPUT_LIMIT / wheel::Q15_ONE);
            const auto u = left.step(l, speed.left, count.left, dt, limit);
            const auto v = right.step(r, speed.right, count.right, dt, limit);
            wheel::set_target(u.applied_mV, v.applied_mV, true, bus.bus_mV);
            trace[i] = {static_cast<uint32_t>(now), count.left, count.right,
                static_cast<int16_t>(speed.left), static_cast<int16_t>(speed.right), int16_t(l.mrad_s), int16_t(r.mrad_s),
                int16_t(u.applied_mV), int16_t(v.applied_mV), int16_t(u.requested_mV), int16_t(v.requested_mV),
                static_cast<uint16_t>(bus.bus_mV), static_cast<uint16_t>(limit)};
        }
        return true;
    }

    uint8_t receive()
    {
        uint8_t c;
        uart_read_bytes(UART_NUM_0, &c, 1, portMAX_DELAY);
        return c;
    }
}

extern "C" void app_main()
{
    if(!config::init() || !battery::init() || !sensor::init()){return;}
    if(uart_driver_install(UART_NUM_0, 256, 0, 0, nullptr, 0) != ESP_OK){return;}
    puts("SPEED READY");
    for(char c : {'R','U','N','\n'})
    {
        if(receive() != c){return;}
    }
    if(!wheel::init(config::get().motor)){puts("ALIGN FAILED");return;}
    vTaskPrioritySet(nullptr, 24);
    printf("SPEED ALIGNED %.3f V\n", battery::get().voltage_V);
    for(;;)
    {
        const auto test = receive();
        // USB/IP 下长传输会丢字节。按块读取同一段静态记录，不重复执行动作。
        if(test >= 128 && test < 128 + sizeof(trace) / block_size)
        {
            const auto block = reinterpret_cast<const uint8_t *>(trace) + (test - 128) * block_size;
            const uint32_t crc = esp_rom_crc32_le(0, block, block_size);
            uart_write_bytes(UART_NUM_0, block, block_size);
            uart_write_bytes(UART_NUM_0, &crc, sizeof(crc));
            continue;
        }
        if(test == 'q'){break;}
        if(!test || !std::strchr("lsfdrabcex", test)){continue;}
        const bool done = run(test);
        wheel::set_target(0, 0, false, 0);
        if(!done){puts("SAMPLE FAILED");return;}
        vTaskDelay(pdMS_TO_TICKS(1));
        const auto stats = wheel::get_timing();
        const auto data = reinterpret_cast<const uint8_t *>(trace);
        printf("DATA %u %lu %lu %lu %ld %lu %lu %lu %lu %lu %lu\n", unsigned(sizeof(trace)),
            static_cast<unsigned long>(esp_rom_crc32_le(0, data, sizeof(trace))),
            static_cast<unsigned long>(stats.updates), static_cast<unsigned long>(stats.late_updates),
            static_cast<long>(stats.min_margin_us),
            static_cast<unsigned long>(stats.max_interval_us),
            static_cast<unsigned long>(stats.total_cycles / stats.updates),
            static_cast<unsigned long>(stats.max_cycles),
            static_cast<unsigned long>(sensor::right_max_interval_us()),
            static_cast<unsigned long>(left_age_us), static_cast<unsigned long>(right_age_us));
    }
    puts("SPEED DONE");
}
