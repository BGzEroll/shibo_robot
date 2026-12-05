#pragma once
struct i2c_dev_t {
    struct { unsigned bus_busy; } status_reg;
    struct { unsigned val; } int_status;
};
extern i2c_dev_t I2C0, I2C1;
