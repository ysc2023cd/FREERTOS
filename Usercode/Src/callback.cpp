#include "main.h"
#include "can.h"
#include "cmsis_os2.h"
#include "Motor.h"

extern uint8_t tx_data[8];
extern CAN_RxHeaderTypeDef rx_header;
extern CAN_TxHeaderTypeDef tx_header;
extern uint32_t can_tx_mail_box_;
extern uint8_t rx_data[8];
extern osMessageQueueId_t can_Rx_queue1_handle;;
osStatus_t status;
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1)
    {
        HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &rx_header, rx_data);
        if (rx_header.StdId == 0x205) {
            status = osMessageQueuePut(can_Rx_queue1_handle, &rx_data, 0, 0);
        }
    }
}