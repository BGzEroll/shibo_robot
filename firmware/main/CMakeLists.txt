idf_component_register(SRCS "app_main.cpp" "config.cpp"
                             "sys_time.cpp"
                             "hw/sensor.cpp" "hw/wheel.cpp" "hw/wheel_math.cpp"
                             "hw/leg_servo.cpp"
                             "hw/battery.cpp"
                             "hw/gamepad.cpp"
                             "controller/control.cpp" "controller/wheel_speed.cpp" "controller/leg.cpp"
                             "controller/balance.cpp"
                             "controller/action.cpp" "controller/input.cpp"
                             "io/web.cpp" "io/remote_uart.cpp" "hw/gamepad_report.cpp"
                             "io/monitor.cpp"
                    LDFRAGMENTS "timing.lf"
                    INCLUDE_DIRS "."
                    REQUIRES esp_adc esp_driver_gpio esp_driver_i2c esp_driver_uart
                             esp_driver_mcpwm
                             esp_timer esp_http_server esp_wifi esp_netif esp_event
                             esp_hid bt nvs_flash espressif__cjson
                    EMBED_FILES "io/index.html")

# GCC 的 IPA-SRA 会给静态读写函数改名，导致 IDF 6.1.1 的 noflash 精确匹配失效。
# BLE 初始化期间 Flash 缓存会短暂停用，此时异步 I2C 中断仍在运行。
idf_component_get_property(i2c_driver esp_driver_i2c COMPONENT_LIB)
target_compile_options(${i2c_driver} PRIVATE -fno-ipa-sra)
