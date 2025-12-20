#include "rc.h"
#include "stm32f4xx_hal.h"

void RC::handle() {
    uint16_t temp;
    uint8_t* pData = rx_data_;
    temp = ((pData[0] | (pData[1] << 8)) & 0x07FF);
    rc_data_.rc.ch0 = linearMapping(temp,364,1684,-1,1);
    temp = (((pData[1] >> 3) | (pData[2] << 5)) & 0x07FF);
    rc_data_.rc.ch1 = linearMapping(temp,364,1684,-1,1);
    temp = (((pData[2] >> 6) | (pData[3] << 2) | (pData[4] << 10)) & 0x07FF);
    rc_data_.rc.ch2 = linearMapping(temp,364,1684,-1,1);
    temp = (((pData[4] >> 1) | (pData[5] << 7)) & 0x07FF);
    rc_data_.rc.ch3 = linearMapping(temp,364,1684,-1,1);

    rc_data_.rc.s1 = (pData[5] >> 4) & 0x03;
    rc_data_.rc.s2 = (pData[5] >> 6) & 0x03;

    rc_data_.mouse.x = pData[6] | (pData[7] << 8);
    rc_data_.mouse.y = pData[8] | (pData[9] << 8);
    rc_data_.mouse.z = pData[10] | (pData[11] << 8);

    rc_data_.mouse.press_l = pData[12];
    rc_data_.mouse.press_r = pData[13];

    rc_data_.key.v = pData[14] | (pData[15] << 8);
}// 解包数据

bool RC::is_connected() {
    return (HAL_GetTick() - last_tick_ < 1000) ;
}

float RC::linearMapping(int in, int in_min, int in_max, float out_min, float out_max) {
    return (in - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}