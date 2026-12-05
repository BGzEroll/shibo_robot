#include "hw/sensor.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "freertos/task.h"
#include "soc/i2c_struct.h"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstring>

struct Bus {
    int address = 0;
    bool selected = false;
    uint8_t *data = nullptr;
    size_t length = 0;
    uint64_t due = 0;
    int encoder_reads = 0;
    i2c_master_event_callbacks_t callbacks{};
    void *context = nullptr;
};
i2c_dev_t I2C0{}, I2C1{};
namespace {
    Bus buses[2];
    uint64_t clock_us = 10000;
    uint32_t bits = 0;
    unsigned levels[40] = {}, rising[40] = {};
    int imu_reads = 0;
    int setup_writes = 0;
    bool missed_imu = false;
    uint64_t imu_completed = 0;
    bool injected = false;
    int selects = 0;
    void (*sampler)(void *);
    struct finished {};
}

namespace sys_time {
    uint64_t get_us_tick(){return clock_us;}
    void delay_us(uint32_t us){clock_us += us;}
}

int gpio_set_level(gpio_num_t pin, unsigned level)
{
    if(level && !levels[pin]){++rising[pin];}
    levels[pin] = level;
    return 0;
}
int gpio_reset_pin(gpio_num_t pin){assert(levels[pin] == 1); return 0;}
int gpio_config(const gpio_config_t *pins)
{
    assert(pins->mode == GPIO_MODE_INPUT_OUTPUT_OD);
    return 0;
}
int i2c_new_master_bus(const i2c_master_bus_config_t *c, Bus **out)
{
    assert(c->sda_io_num == (c->i2c_port ? 23 : 19));
    assert(c->scl_io_num == (c->i2c_port ? 5 : 18));
    assert(rising[c->scl_io_num] == 11 && rising[c->sda_io_num] == 2);
    assert(levels[c->scl_io_num] && levels[c->sda_io_num]);
    *out = &buses[c->i2c_port];
    return 0;
}
int i2c_master_bus_add_device(Bus *b, const i2c_device_config_t *c, Bus **out)
{
    assert(c->scl_speed_hz == 400000 && c->device_address == 0x36);
    *out = b;
    b->address = c->device_address;
    return 0;
}
int i2c_master_register_event_callbacks(Bus *b, const i2c_master_event_callbacks_t *c, void *arg)
{
    b->callbacks = *c;
    b->context = arg;
    return 0;
}
int i2c_master_device_change_address(Bus *b, uint16_t address, int)
{
    assert(b == &buses[1] && b->due == 0);
    b->address = address;
    return 0;
}
int i2c_master_transmit(Bus *b, const uint8_t *data, size_t size, int)
{
    assert(!b->due && b->address == 0x68 && size == 2);
    // First wake write gets no completion. Both wheels must keep sampling.
    static const uint8_t registers[] = {0x6b, 0x6b, 0x1a, 0x19, 0x1b, 0x1c};
    assert(setup_writes < 6 && data[0] == registers[setup_writes]);
    assert(buses[0].encoder_reads > 0 && buses[1].encoder_reads > 0);
    if(++setup_writes == 1){return 0;}
    b->due = clock_us + 80;
    return 0;
}
int i2c_master_receive(Bus *b, uint8_t *data, size_t size, int)
{
    assert(!b->due && b->address == 0x36 && b->selected && size == 2);
    b->data = data;
    b->length = size;
    b->due = clock_us + 70;
    return 0;
}
int i2c_master_transmit_receive(Bus *b, const uint8_t *reg, size_t n, uint8_t *data, size_t size, int)
{
    assert(n == 1 && !b->due);
    if(b->address == 0x36)
    {
        assert(*reg == 0x0c);
        ++selects;
        b->selected = true;
        return i2c_master_receive(b, data, size, 0);
    }
    assert(b == &buses[1] && *reg == 0x3b && size == 14);
    b->data = data;
    b->length = size;
    if(imu_reads == 7 && !missed_imu)
    {
        missed_imu = true;
        b->length = 0;
        return 0;
    }
    b->due = clock_us + 390;
    return 0;
}
TaskHandle_t xTaskGetCurrentTaskHandle(){return &buses;}
void xTaskNotifyFromISR(TaskHandle_t, uint32_t bit, int, BaseType_t *){bits |= bit;}
BaseType_t xTaskCreatePinnedToCore(void (*task)(void *), const char *, uint32_t, void *, int priority, TaskHandle_t *, int core)
{
    assert(core == 1 && priority == 5);
    sampler = task;
    return pdPASS;
}

BaseType_t xTaskNotifyWait(uint32_t, uint32_t clear, uint32_t *notifications, TickType_t timeout)
{
    if(imu_reads >= 1002)
    {
        sensor::package sample;
        assert(sensor::get_package(sample) && sample.imu.timestamp_us == imu_completed);
        assert(buses[1].due && buses[1].address == 0x36);
        assert(sample.left_encoder.full_count > sample.right_encoder.full_count);
        assert(sample.right_encoder.speed_mrad_s > 0);
        assert(setup_writes == 6 && missed_imu);
        assert(selects == 3 && sensor::right_max_interval_us() >= 1000 && sensor::right_max_interval_us() < 2500);
        throw finished{};
    }
    uint64_t next = clock_us + timeout * 1000;
    for(auto &b : buses){if(b.due){next = std::min(next, b.due);}}
    clock_us = next;
    for(auto &b : buses)
    {
        if(b.due != next){continue;}
        b.due = 0;
        if(b.length == 2)
        {
            if(&b == &buses[1] && b.encoder_reads == 10 && !injected)
            {
                injected = true;
                b.selected = false;
                b.length = 0;
                continue; // emulate a NACK with no completion callback
            }
            const unsigned raw = (4090 + b.encoder_reads++) % 4096;
            b.data[0] = raw >> 8;
            b.data[1] = raw & 255;
        }
        if(b.length == 14)
        {
            ++imu_reads;
            std::memset(b.data, 0, 14);
            b.data[4] = 0x40; // 1 g on Z
            imu_completed = clock_us;
        }
        b.length = 0;
        const i2c_master_event_data_t event{I2C_EVENT_DONE};
        b.callbacks.on_trans_done(&b, &event, b.context);
    }
    *notifications = bits;
    bits &= ~clear;
    return *notifications != 0;
}
int main()
{
    assert(sensor::init());
    try{sampler(nullptr);}
    catch(const finished &){puts("sensor tests passed: parallel reads, wrap, pointer recovery, IMU timestamps"); return 0;}
    return 1;
}
