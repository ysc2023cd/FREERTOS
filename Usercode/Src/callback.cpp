#include "main.h"
#include "can.h"
#include "cmsis_os2.h"
#include "Motor.h"

extern CAN_RxHeaderTypeDef rx_header;
extern uint32_t can_tx_mail_box_;
extern uint8_t rx_data[8];
extern osMessageQueueId_t can_Rx_queue_yaw;
extern osMessageQueueId_t can_Rx_queue_pitch;

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1)
    {
        HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &rx_header, rx_data);

        switch (rx_header.StdId)
        {
            case 0x205:   // yaw
                osMessageQueuePut(can_Rx_queue_yaw, rx_data, 0, 0);
                break;

            case 0x208:   // pitch
                osMessageQueuePut(can_Rx_queue_pitch, rx_data, 0, 0);
                break;

            default:
                break;
        }
    }
}
