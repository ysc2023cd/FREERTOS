// RC.hpp
#ifndef RC_HPP
#define RC_HPP

#include "main.h"  // 包含 HAL 库
#include <stdint.h>
#include <string.h>

// 遥控器数据结构
typedef struct {
    struct {
        float ch0;     // 摇杆通道 0
        float ch1;     // 摇杆通道 1
        float ch2;     // 摇杆通道 2
        float ch3;     // 摇杆通道 3
        uint8_t  s1;      // 开关 S1
        uint8_t  s2;      // 开关 S2
    } rc;

    struct {
        int16_t  x;       // 鼠标 X
        int16_t  y;       // 鼠标 Y
        int16_t  z;       // 鼠标 Z
        uint8_t  press_l; // 左键
        uint8_t  press_r; // 右键
    } mouse;

    struct {
        uint16_t v;       // 按键位图
    } key;
} RC_Data_t;

class RC {
public:
    RC(UART_HandleTypeDef* huart,uint32_t tick):huart_(huart),last_tick_(tick) {
        memset(&rc_data_, 0, sizeof(rc_data_));
        memset(rx_buf_, 0, sizeof(rx_buf_));
    }

    void init();                    // 初始化 UART + DMA + 中断
    void handle();                  // 解包数据，更新状态
    bool is_connected();

    uint8_t rx_buf_[32],rx_data_[32];
    RC_Data_t rc_data_;
    uint32_t last_tick_;            // 上次收到数据的时间
private:
    UART_HandleTypeDef* huart_;     // 串口句柄
    float linearMapping(int in, int in_min, int in_max, float out_min, float out_max);
};

#endif //RC_H