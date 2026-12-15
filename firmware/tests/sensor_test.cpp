#include "hw/sensor.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "freertos/task.h"
#include "soc/i2c_struct.h"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <cmath>

struct Bus {
    int address = 0;
    uint8_t conf[2]{0x20, 0xaf};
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
    bool missed_imu = false;
    uint64_t imu_completed = 0;
    bool injected = false;
    bool busy = false;
    unsigned resets = 0;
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
int i2c_master_bus_reset(Bus *b)
{
    assert(b==&buses[1] && I2C1.status_reg.bus_busy);
    I2C1.status_reg.bus_busy=0;
    ++resets;
    return 0;
}
int i2c_master_transmit(Bus *b, const uint8_t *data, size_t size, int)
{
    if(b->address==0x36)
    {
        assert(size==3 && data[0]==7 && data[1]==3 && data[2]==0xa0);
        memcpy(b->conf,data+1,2);
        b->due=clock_us+110;
        return 0;
    }
    assert(!b->due && b->address == 0x68);
    if(data[0]==0x19){assert(size==5 && data[1]==1 && data[2]==1 && data[3]==0x18);}
    if(data[0]==0x38){assert(size==2 && data[1]==1);}
    b->due=clock_us+80;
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
        if(*reg != 0x0c)
        {
            if(*reg==7){memcpy(data,b->conf,2);}
            else if(*reg==11){data[0]=32;}
            else{assert(*reg==26);memset(data,1,3);}
            b->due=clock_us+125;
            return 0;
        }
        assert(*reg == 0x0c);
        ++selects;
        b->selected = true;
        return i2c_master_receive(b, data, size, 0);
    }
    assert(b == &buses[1]);
    assert(*reg==0x3a && size==15);
    b->data = data;
    b->length = size;
    if(imu_reads == 7 && !missed_imu)
    {
        missed_imu = true;
        b->length = 0;
        return 0;
    }
    b->due = clock_us + 420;
    return 0;
}
void vTaskDelay(TickType_t ms){clock_us += ms*1000;}
void vTaskDelete(TaskHandle_t){assert(false);}
TaskHandle_t xTaskGetCurrentTaskHandle(){return &buses;}
void xTaskNotifyFromISR(TaskHandle_t, uint32_t bit, int, BaseType_t *){bits |= bit;}
BaseType_t xTaskCreatePinnedToCore(void (*task)(void *), const char *, uint32_t, void *, int priority, TaskHandle_t *, int core)
{
    assert(core == 1 && priority == 24);
    sampler = task;
    return pdPASS;
}

BaseType_t xTaskNotifyWait(uint32_t, uint32_t clear, uint32_t *notifications, TickType_t timeout)
{
    if(imu_reads >= 3700)
    {
        sensor::package sample;
        assert(sensor::get_package(sample) && sample.imu.timestamp_us == imu_completed);
        assert(buses[1].due && buses[1].address == 0x36);
        assert(sample.left_encoder.full_count > sample.right_encoder.full_count);
        assert(sample.right_encoder.speed_mrad_s > 0);
        // 左总线每 70 us 前进一码，连续跨圈后仍应收敛到物理换算值。
        assert(std::abs(sample.left_encoder.speed_mrad_s - 1533981.0 / 70) < 2);
        assert(missed_imu && injected && selects>=3);
        assert(resets==1 && sensor::get_counters().retries==3);
        assert(sensor::right_max_interval_us()>=5000 && sensor::right_max_interval_us()<6000);
        assert(std::abs(sample.imu.rate[1]-16*0.0174533f/16.4f)<.0001f);
        assert(std::abs(sample.imu.rate[0])<.0001f);
        assert(sample.imu.angle[1]>.005f && sample.imu.angle[1]<.02f);
        throw finished{};
    }
    uint64_t next = clock_us + timeout * 1000;
    for(auto &b : buses){if(b.due){next = std::min(next, b.due);}}
    clock_us = next;
    for(auto &b : buses)
    {
        if(b.due != next){continue;}
        b.due = 0;
        if(b.length == 2 && b.address == 0x36)
        {
            if(&b == &buses[1] && b.encoder_reads == 10 && !injected)
            {
                injected = true;
                b.selected = false;
                b.length = 0;
                continue; // emulate a NACK with no completion callback
            }
            if(&b==&buses[1] && b.encoder_reads==100 && !busy)
            {
                busy=true;
                b.selected=false;
                b.length=0;
                I2C1.status_reg.bus_busy=1;
                continue;
            }
            const unsigned raw = (4090 + b.encoder_reads++) % 4096;
            b.data[0] = raw >> 8;
            b.data[1] = raw & 255;
        }
        if(b.address == 0x68 && b.length)
        {
            std::memset(b.data,0,b.length);
            ++imu_reads;
            b.data[0]=imu_reads==1010 ? 0 : 1;
            b.data[5]=0x40;
            b.data[10]=11;
            b.data[12]=imu_reads<=500 ? 4 : 20;
            if(b.data[0]){imu_completed=clock_us;}
            else
            {
                sensor::package p;
                assert(sensor::get_package(p) && p.imu.timestamp_us==imu_completed);
            }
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
