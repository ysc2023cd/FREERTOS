#include "main.h"
#include "can.h"
#include "cmsis_os2.h"
#include "Motor.h"
#include "usart.h"
#include "rc.h"

extern CAN_RxHeaderTypeDef rx_header;
extern uint32_t can_tx_mail_box_;
extern uint8_t rx_data[8];
extern osMessageQueueId_t can_Rx_queue_yaw;
extern osMessageQueueId_t can_Rx_queue_pitch;
extern osSemaphoreId_t Ctrl_Semaphore;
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

extern uint8_t recieve_data[];

RC dji(&huart3,HAL_GetTick());
uint16_t global_size;
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    if (huart->Instance == USART3) {
        global_size = Size;
        dji.last_tick_ = HAL_GetTick();
        memcpy(dji.rx_buf_, recieve_data, 32);
        memcpy(dji.rx_data_,dji.rx_buf_,32);
        dji.handle();
        osSemaphoreRelease(Ctrl_Semaphore);
        HAL_UARTEx_ReceiveToIdle_DMA(&huart3,recieve_data,32);
    }
}