#include "controller/input.h"

#include "sys_time.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace host
{
    namespace
    {
        portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
        control::remote_input latest_input;

        /**
         * @brief 读取上位机帧中的小端有符号 16 位值
         *
         * @param[in] data 数据首地址
         *
         * @return 解码后的有符号数值
         */
        int16_t word(const uint8_t *data)
        {
            return static_cast<int16_t>(data[0] | static_cast<uint16_t>(data[1]) << 8);
        }

        /**
         * @brief 从 UART0 提取完整校验帧，错误时逐字节重新同步
         */
        void task(void *)
        {
            uint8_t buffer[256];
            size_t used = 0;
            control::remote_input input;
            input.stream_id = 1;

            while(true)
            {
                // IDF 会为未填满的部分再等一次。只阻塞等首字节，随后取出已到达的数据。
                if(uart_read_bytes(UART_NUM_0, buffer + used, 1, portMAX_DELAY) != 1){continue;}
                ++used;
                const int received = uart_read_bytes(UART_NUM_0, buffer + used, sizeof(buffer) - used, 0);
                if(received > 0){used += received;}

                size_t offset = 0;
                constexpr size_t size = 17; // "SR", 14-byte remote payload, 8-bit sum
                while(used - offset >= size)
                {
                    const uint8_t *frame = buffer + offset;
                    uint8_t checksum = 0;
                    for(size_t i = 2; i < size - 1; ++i){checksum += frame[i];}
                    if(frame[0] != 'S' || frame[1] != 'R' || checksum != frame[size - 1])
                    {
                        ++offset;
                        continue;
                    }
                    const uint8_t *payload = frame + 2;
                    const uint16_t buttons = static_cast<uint16_t>(word(payload));
                    const uint16_t pressed = buttons & ~input.buttons;
                    for(uint32_t i = 0; i < 16; i++)
                    {
                        if(pressed & (1 << i)){input.press_count[i]++;}
                    }

                    for(uint32_t i = 0; i < 6; i++)
                    {
                        input.axes[i] = std::clamp(word(payload + 2 + i * 2) * 0.001f,
                            i < 4 ? -1.0f : 0.0f, 1.0f);
                    }

                    input.buttons = buttons;
                    input.timestamp_us = sys_time::get_us_tick();
                    input.valid = true;
                    portENTER_CRITICAL(&lock);
                    latest_input = input;
                    portEXIT_CRITICAL(&lock);
                    offset += size;
                }

                memmove(buffer, buffer + offset, used - offset);
                used -= offset;
            }
        }
    }

    /**
     * @brief 初始化上位机 UART0 并启动遥控接收任务
     *
     * @return true 串口和接收任务初始化成功
     * @return false UART 配置或任务创建失败
     */
    bool init()
    {
        uart_config_t uart{};
        uart.baud_rate = 115200;
        uart.data_bits = UART_DATA_8_BITS;
        uart.parity = UART_PARITY_DISABLE;
        uart.stop_bits = UART_STOP_BITS_1;
        uart.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
        uart.source_clk = UART_SCLK_DEFAULT;
        return uart_param_config(UART_NUM_0, &uart) == ESP_OK &&
            uart_set_pin(UART_NUM_0, 1, 3, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) == ESP_OK &&
            uart_driver_install(UART_NUM_0, 512, 0, 0, nullptr, 0) == ESP_OK &&
            xTaskCreatePinnedToCore(task, "host", 3072, nullptr, 2, nullptr, 0) == pdPASS;
    }

    /**
     * @brief 获取最新上位机遥控输入
     *
     * @param[out] out 遥控输入快照
     *
     * @return true 已收到有效遥控帧
     * @return false 尚无有效遥控帧
     */
    bool get_input(control::remote_input &out)
    {
        portENTER_CRITICAL(&lock);
        out = latest_input;
        portEXIT_CRITICAL(&lock);
        return out.valid;
    }

}
