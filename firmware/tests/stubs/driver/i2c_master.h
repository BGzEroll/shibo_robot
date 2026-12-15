#pragma once
#include <cstdint>
#include <cstddef>
struct Bus;
using i2c_master_bus_handle_t = Bus *;
using i2c_master_dev_handle_t = Bus *;
using i2c_port_num_t = int;
enum { I2C_CLK_SRC_DEFAULT, I2C_ADDR_BIT_LEN_7, I2C_EVENT_DONE };
struct i2c_master_bus_config_t {
    int i2c_port, sda_io_num, scl_io_num, clk_source, glitch_ignore_cnt, trans_queue_depth;
};
struct i2c_device_config_t { int dev_addr_length, device_address, scl_speed_hz; };
struct i2c_master_event_data_t { int event; };
struct i2c_master_event_callbacks_t {
    bool (*on_trans_done)(Bus *, const i2c_master_event_data_t *, void *);
};
int i2c_new_master_bus(const i2c_master_bus_config_t *, Bus **);
int i2c_master_bus_add_device(Bus *, const i2c_device_config_t *, Bus **);
int i2c_master_register_event_callbacks(Bus *, const i2c_master_event_callbacks_t *, void *);
int i2c_master_device_change_address(Bus *, uint16_t, int);
int i2c_master_transmit(Bus *, const uint8_t *, size_t, int);
int i2c_master_receive(Bus *, uint8_t *, size_t, int);
int i2c_master_transmit_receive(Bus *, const uint8_t *, size_t, uint8_t *, size_t, int);
int i2c_master_bus_reset(Bus *);
