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
#include "hw/mpu6050_image.h"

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
    uint64_t fifo_start = 0;
    unsigned fifo_index = 0, count_reads = 0;
    size_t image_bytes = 0;
    int fifo_resets = 0;
    float last_pitch = 0;
    uint8_t imu_reg = 0;
    bool missed_imu = false;
    bool overflow = false;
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
    if(b->address==0x36)
    {
        assert(size==3 && data[0]==7 && data[1]==0 && data[2]==0xa0);
        memcpy(b->conf,data+1,2);
        b->due=clock_us+110;
        return 0;
    }
    assert(!b->due && b->address == 0x68);
    if(!fifo_start)
    {
        if(data[0] == 0x6d){assert(size == 3 && ((data[1]<<8) | data[2]) == int(image_bytes));}
        if(data[0] == 0x6f){
            assert(!memcmp(data+1, dmp_image+image_bytes, size-1));
            image_bytes += size-1;
        }
        if(data[0] == 0x6a && data[1] == 0xc0){fifo_start = clock_us;}
        b->due = clock_us + 250;
        return 0;
    }
    assert(data[0] == 0x6a && size == 2);
    if(data[1] == 4){++fifo_resets;}
    else{assert(data[1] == 0xc0); fifo_start = clock_us; fifo_index = 0;}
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
    imu_reg = *reg;
    assert((imu_reg == 0x72 && size == 2) || (imu_reg == 0x74 && size == 22));
    b->data = data;
    b->length = size;
    if(imu_reg == 0x74 && imu_reads == 7 && !missed_imu)
    {
        missed_imu = true;
        b->length = 0;
        return 0;
    }
    b->due = clock_us + (imu_reg == 0x74 ? 570 : 120);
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
        assert(image_bytes == sizeof dmp_image && missed_imu && overflow && fifo_resets == 2);
        assert(count_reads < unsigned(imu_reads)/4);
        assert(std::abs(sample.imu.angle[1] - last_pitch) < 0.00001f);
        // Independent of the generated attitude: verify signed XYZ and rad/s.
        const float deg_s_to_rad_s = std::acos(-1.0f) / 180.0f;
        assert(std::abs(sample.imu.rate[0] - 10 * deg_s_to_rad_s) < .00001f);
        assert(std::abs(sample.imu.rate[1] + 20 * deg_s_to_rad_s) < .00001f);
        assert(std::abs(sample.imu.rate[2] - 100 * deg_s_to_rad_s) < .00001f);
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
        if(b.length == 2 && b.address == 0x36)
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
        if(b.address == 0x68 && b.length)
        {
            const unsigned available = (clock_us - fifo_start) / 4998 - fifo_index;
            if(imu_reg == 0x72)
            {
                unsigned bytes = available*22;
                if(imu_reads >= 100 && !overflow){bytes = 1024; overflow = true;}
                b.data[0] = bytes>>8;
                b.data[1] = bytes;
                ++count_reads;
            }
            else
            {
                assert(available >= 1 && available <= 2);
                ++imu_reads;
                ++fifo_index;
                const float t = fifo_index * .005f;
                last_pitch = .2f + .02f * std::sin(t);
                const float cp = std::cos(last_pitch/2), sp = std::sin(last_pitch/2);
                const float cy = std::cos(.2f*t), sy = std::sin(.2f*t);
                const float q[4] = {cy*cp, -sy*sp, cy*sp, sy*cp};
                for(unsigned i = 0; i < 4; ++i)
                {
                    const uint32_t v = int32_t(q[i] * (fifo_index%2 ? 1073741824.0f : -1073741824.0f));
                    for(unsigned j = 0; j < 4; ++j){b.data[4*i+j] = v >> (24 - 8*j);}
                }
                const uint8_t gyro[] = {0x00,0xa4, 0xfe,0xb8, 0x06,0x68}; // +164, -328, +1640
                std::memcpy(b.data + 16, gyro, sizeof gyro);
                imu_completed = clock_us;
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
    const uint8_t fifo_fields[] = {0xa3, 0xa3, 0xa3, 0xa3, 0xc4, 0xcc, 0xc6, 0xa3, 0xa3, 0xa3};
    assert(std::memcmp(dmp_image + 2727, fifo_fields, sizeof fifo_fields) == 0);
    assert(sensor::init());
    try{sampler(nullptr);}
    catch(const finished &){puts("sensor tests passed: parallel reads, wrap, pointer recovery, IMU timestamps"); return 0;}
    return 1;
}
