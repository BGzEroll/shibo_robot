#include "controller/action.h"
#include "controller/balance.h"
#include "controller/input.h"
#include "config.h"
#include "hw/gamepad.h"
#include "controller/leg.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <initializer_list>

namespace
{
    config::settings settings;
    uint64_t clock_us = 1000000;
    bool gamepad_connected = false;
    control::remote_input gamepad_input;
    control::remote_input host_input;
}

namespace config
{
    /**
     * @brief 提供测试配置
     *
     * @return 测试配置的只读引用
     */
    const settings &get()
    {
        return ::settings;
    }
}

namespace sys_time
{
    /**
     * @brief 获取测试时钟
     *
     * @return 测试时钟，单位 us
     */
    uint64_t get_us_tick()
    {
        return clock_us;
    }
}

namespace gamepad
{
    /**
     * @brief 提供测试用手柄连接状态
     *
     * @return true 已连接；false 未连接
     */
    bool connected()
    {
        return gamepad_connected;
    }

    /**
     * @brief 提供测试用遥控输入
     *
     * @param[out] out 遥控输入快照
     *
     * @return true 输入有效；false 输入无效
     */
    bool get(control::remote_input &out)
    {
        out = gamepad_input;
        return out.valid;
    }
}

namespace host
{
    /**
     * @brief 提供测试用遥控输入
     *
     * @param[out] out 遥控输入快照
     *
     * @return true 输入有效；false 输入无效
     */
    bool get_input(control::remote_input &out)
    {
        out = host_input;
        return out.valid;
    }
}

/**
 * @brief 验证动作阶段、LQR 力矩、手柄报告和输入边沿
 *
 * @return 0 全部断言通过
 */
int32_t main()
{
    static_assert(control::alignment_pose(-0.51f, 0.02f));
    static_assert(control::alignment_pose(0.52f, 0.0f));
    static_assert(!control::alignment_pose(1.06f, 0.0f));
    static_assert(!control::alignment_pose(0.0f, -0.40f));
    using namespace control;
    control_input input;
    uint8_t report[16] = {};
    for(uint32_t i = 0; i < 4; i++){report[i * 2 + 1] = 128;}
    report[3] = 64;  // 左纵上推半程
    report[5] = 192; // 右横右推半程
    report[13] = 0x41; // A + LB
    report[14] = 0x08; // Start
    report[12] = 2;    // Up + Right
    remote_input decoded;
    assert(gamepad::parse_report(report, sizeof(report), decoded));
    assert(decoded.buttons == (buttons::A | buttons::LB | buttons::START | buttons::UP | buttons::RIGHT));
    assert(decoded.press_count[0] == 1 && decoded.axes[0] == 0);
    assert(gamepad::parse_report(report, sizeof(report), decoded) && decoded.press_count[0] == 1);
    assert(!gamepad::parse_report(report, 15, decoded));

    // 新连接按住 LB 不产生边沿；来源切换和重连也不能重放历史按键。
    input_router::init();
    gamepad_connected = true;
    gamepad_input = decoded;
    gamepad_input.timestamp_us = static_cast<uint32_t>(clock_us);
    gamepad_input.stream_id = 1;
    input_router::update(input);
    assert(input.fresh && input.pressed == 0);
    assert(input.linear > 0.18f && input.linear < 0.20f && input.yaw < -0.9f && input.yaw > -1.0f);
    gamepad_input.press_count[8]++;
    input_router::update(input);
    assert(input.pressed == buttons::LB);
    gamepad_input.stream_id++;
    gamepad_input.press_count[5]++;
    input_router::update(input);
    assert(input.pressed == 0);
    gamepad_connected = false;
    host_input = gamepad_input;
    input_router::update(input);
    assert(input.source == input_source::HOST && input.pressed == 0);
    host_input.press_count[5]++;
    input_router::update(input);
    assert(input.pressed == buttons::START);
    clock_us += 250001;
    input_router::update(input);
    assert(!input.fresh && input.pressed == 0);
    puts("control tests passed: Xbox axes, reconnect, input edges and timeout");
}
