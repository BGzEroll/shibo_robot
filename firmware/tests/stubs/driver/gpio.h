#pragma once
using gpio_num_t = int;
enum { GPIO_NUM_5=5, GPIO_NUM_12=12, GPIO_NUM_14=14, GPIO_NUM_16=16,
       GPIO_NUM_17, GPIO_NUM_18, GPIO_NUM_19, GPIO_NUM_22=22, GPIO_NUM_23,
       GPIO_NUM_25=25, GPIO_NUM_26, GPIO_NUM_27, GPIO_NUM_32=32, GPIO_NUM_33 };


#include <cstdint>
enum {GPIO_MODE_INPUT_OUTPUT_OD};
struct gpio_config_t { uint64_t pin_bit_mask; int mode; };
int gpio_set_level(gpio_num_t pin, unsigned level);
int gpio_reset_pin(gpio_num_t pin);
int gpio_config(const gpio_config_t *pins);
