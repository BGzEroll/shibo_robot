option(SHIBO_WHEEL_BENCH "Build the suspended-wheel voltage test entry point" OFF)
option(SHIBO_SPEED_BENCH "Build the suspended-wheel speed test entry point" OFF)
if(SHIBO_SPEED_BENCH)
    set(app_entry "../tests/speed_bench.cpp")
elseif(SHIBO_WHEEL_BENCH)
    set(app_entry "../tests/wheel_bench.cpp")
else()
    set(app_entry "app_main.cpp")
endif()

idf_component_register(SRCS "${app_entry}" "config.cpp"
                             "sys_time.cpp"
                             "hw/sensor.cpp" "hw/wheel.cpp" "hw/wheel_math.cpp"
                             "hw/leg_servo.cpp"
                             "hw/aux_servo.cpp" "hw/battery.cpp"
                             "hw/gamepad.cpp"
                             "controller/control.cpp" "controller/wheel_speed.cpp" "controller/leg.cpp"
                             "controller/balance.cpp"
                             "controller/action.cpp" "controller/input.cpp"
                             "io/web.cpp" "io/remote_uart.cpp" "hw/gamepad_report.cpp"
                             "io/monitor.cpp"
                    INCLUDE_DIRS "."
                    REQUIRES esp_adc esp_driver_gpio esp_driver_i2c esp_driver_uart
                             esp_driver_mcpwm esp_driver_ledc
                             esp_timer esp_http_server esp_wifi esp_netif esp_event
                             esp_hid bt nvs_flash espressif__cjson
                    EMBED_FILES "io/index.html")

if(SHIBO_SPEED_BENCH)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE SHIBO_SPEED_BENCH=1)
endif()

option(SHIBO_DRIVE_SERVOS "Enable the leg bus and camera servo for the wheel-legged configuration" OFF)
if(SHIBO_DRIVE_SERVOS)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE SHIBO_DRIVE_SERVOS=1)
endif()
