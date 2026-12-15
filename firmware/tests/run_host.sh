#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
shibo_test_dir=$(mktemp -d)
trap 'rm -rf "$shibo_test_dir"' EXIT
shibo_sources="main/controller/action.cpp main/controller/balance.cpp main/controller/wheel_speed.cpp"
shibo_includes="-Imain -Imanaged_components/espressif__cjson/cJSON -Itests/stubs"
g++ -std=c++17 -Wall -Wextra -Werror $shibo_includes -DSHIBO_DRIVE_SERVOS=1 tests/control_test.cpp \
    $shibo_sources main/controller/input.cpp main/hw/gamepad_report.cpp -o "$shibo_test_dir/control_test"
"$shibo_test_dir/control_test"
for servo_flags in "" "-DSHIBO_DRIVE_SERVOS=1"; do
    g++ -std=c++17 -Wall -Wextra -Werror $shibo_includes $servo_flags tests/safety_test.cpp \
        $shibo_sources main/controller/input.cpp main/controller/control.cpp -o "$shibo_test_dir/safety_test"
    "$shibo_test_dir/safety_test"
done
g++ -std=c++17 -Wall -Wextra -Werror $shibo_includes tests/leg_test.cpp \
    main/controller/leg.cpp -o "$shibo_test_dir/leg_test"
"$shibo_test_dir/leg_test"
g++ -std=c++17 -Wall -Wextra -Werror $shibo_includes  \
    tests/motor_test.cpp main/hw/wheel_math.cpp -o "$shibo_test_dir/motor_test"
"$shibo_test_dir/motor_test"
g++ -std=c++17 -Wall -Wextra -Werror $shibo_includes tests/speed_test.cpp \
    main/controller/wheel_speed.cpp -o "$shibo_test_dir/speed_test"
"$shibo_test_dir/speed_test"
g++ -std=c++17 -Wall -Wextra -Werror $shibo_includes -DSHIBO_SPEED_BENCH=1 tests/experiment_test.cpp main/controller/wheel_speed.cpp -o "$shibo_test_dir/experiment_test"
"$shibo_test_dir/experiment_test"
g++ -std=c++17 -Wall -Wextra -Werror $shibo_includes tests/speed_balance_test.cpp \
    main/controller/balance.cpp main/controller/wheel_speed.cpp -o "$shibo_test_dir/speed_balance_test"
"$shibo_test_dir/speed_balance_test"
g++ -std=c++17 -Wall -Wextra -Werror $shibo_includes tests/handling_test.cpp \
    main/controller/balance.cpp main/controller/wheel_speed.cpp -o "$shibo_test_dir/handling_test"
"$shibo_test_dir/handling_test" --extended
gcc -std=c11 -Imanaged_components/espressif__cjson/cJSON -c \
    managed_components/espressif__cjson/cJSON/cJSON.c -o "$shibo_test_dir/cjson.o"
g++ -std=c++17 -Wall -Wextra -Werror $shibo_includes tests/config_test.cpp \
    main/config.cpp "$shibo_test_dir/cjson.o" -o "$shibo_test_dir/config_test"
"$shibo_test_dir/config_test"
g++ -std=c++17 -Wall -Wextra -Werror $shibo_includes tests/sensor_test.cpp \
    main/hw/sensor.cpp -o "$shibo_test_dir/sensor_test"
"$shibo_test_dir/sensor_test"
g++ -std=c++17 -Wall -Wextra -Werror $shibo_includes tests/remote_test.cpp \
    main/io/remote_uart.cpp -o "$shibo_test_dir/remote_test"
"$shibo_test_dir/remote_test"
g++ -std=c++17 -O2 -pthread -Wall -Wextra -Werror $shibo_includes tests/rotor_test.cpp -o "$shibo_test_dir/rotor_test"
"$shibo_test_dir/rotor_test"
