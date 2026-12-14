#include "controller/input.h"
#include "driver/uart.h"
#include "freertos/task.h"
#include <cassert>
#include <cstdio>
#include <cstring>

namespace {
    void (*receiver)(void *);
    int reads = 0;
    struct finished {};
}
namespace sys_time { uint64_t get_us_tick(){return 0x100000005ULL;} }

int uart_param_config(int, const uart_config_t *cfg){assert(cfg->baud_rate == 115200); return ESP_OK;}
int uart_set_pin(int, int tx, int rx, int, int){assert(tx == 1 && rx == 3); return ESP_OK;}
int uart_driver_install(int, int, int, int, void *, int){return ESP_OK;}
BaseType_t xTaskCreatePinnedToCore(void (*task)(void *), const char *, uint32_t, void *, int, TaskHandle_t *, int)
{
    receiver = task;
    return pdPASS;
}

int uart_read_bytes(int, uint8_t *data, size_t capacity, unsigned wait)
{
    control::remote_input report;
    uint8_t frame[17] = {'S', 'R', 0, 2, 0, 0, 0, 0, 0, 0, 0x18, 0xfc}; // RB, right Y=-1000
    for(size_t i = 2; i < 16; ++i){frame[16] += frame[i];}
    if(capacity == 1)
    {
        assert(wait == portMAX_DELAY);
        *data = reads == 0 ? 0xff : reads == 1 ? frame[0] : frame[6];
        return 1;
    }
    assert(wait == 0 && capacity >= 33);
    switch(reads++)
    {
        case 0:
            std::memset(data, 0, 19);
            data[0] = 0xff; data[1] = 0xaa; data[2] = 1; data[3] = 14;
            return 19;
        case 1:
            assert(!host::get_input(report));
            std::memcpy(data, frame + 1, 16);
            ++data[15];
            std::memcpy(data + 16, frame, 6);
            return 22;
        case 2:
            assert(!host::get_input(report));
            std::memcpy(data, frame + 7, 10);
            std::memcpy(data + 10, frame, 17);
            return 27;
        default:
            assert(host::get_input(report) && report.timestamp_us == 0x100000005ULL);
            assert(report.buttons == control::buttons::RB && report.press_count[9] == 1);
            assert(report.axes[3] == -1.0f);
            throw finished{};
    }
}
int main()
{
    assert(host::init());
    try{receiver(nullptr);}
    catch(const finished &){puts("UART tests passed: partial frames, checksum, resync, edges"); return 0;}
    return 1;
}
