#include "user_task.h"
#include "cmsis_os2.h"
#include "imu.h"
#include "bmi088.h"
#include "can.h"
#include "cmsis_os.h"
#include "rc.h"
#include "Motor.h"

uint32_t cnt=0;
uint32_t send = 0;
uint32_t recv = 0;
const auto flag1 = 1U << 0;
const auto flag2 = 1U << 1;

//IMU线程
osThreadId_t IMUTaskHandle;
const osThreadAttr_t IMU_Task_attributes = {
    .name = "IMU_Task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

const float dt = 0.001f,kg = 0.5f,g_thres = 0.0f;
const float R_imu[3][3]={{1.0f,0.0f,0.0f},{0.0f,1.0f,0.0f},{0.0f,0.0f,1.0f}};
const float gyro_bias[3]={0.0f,0.0f,0.0f};

EulerAngle_t euler_deg_init;
IMU imu_sensor(dt,kg,g_thres,R_imu,gyro_bias);

void imu_task(void *pvParameters) {
    bmi088_init();
    imu_sensor.init(euler_deg_init,0x01,0x01);

    while (true) {
        const auto tick = osKernelGetTickCount();
        imu_sensor.readSensor();
        imu_sensor.update_lineaer();
        osDelayUntil(tick+1);
    }
}

//电机控制配置
uint8_t stop_flag = 0;

CAN_RxHeaderTypeDef rx_header;

CAN_TxHeaderTypeDef tx_header = {
    .StdId = 0x1FE,
    .ExtId = 0,
    .IDE = CAN_ID_STD,
    .RTR = CAN_RTR_DATA,
    .DLC = 8,
    .TransmitGlobalTime = DISABLE
  };

CAN_FilterTypeDef filter_config = {
    .FilterMode = CAN_FILTERMODE_IDMASK,
    .FilterScale = CAN_FILTERSCALE_32BIT,
    .FilterActivation = ENABLE,
    .FilterBank = 0,
    .FilterFIFOAssignment = CAN_FILTER_FIFO0,
    .FilterIdHigh = 0x0000,
    .FilterIdLow = 0x0000,
    .FilterMaskIdHigh = 0x0000,
    .FilterMaskIdLow = 0x0000
  };

uint8_t rx_data_buf[8];
uint8_t rx_data[8];

uint8_t tx_data[8] = {0x00,0xC0,0x00,0xD0,0x00,0xD0,0x00,0xD0};

uint32_t can_tx_mail_box_;

PID pos_pid(.0f, .0f, 0.0f, 0.0f, 0.0f,0.0f);
PID spd_pid(1.7f, 0.0f, 0.016f, 0.0f, 10.0f,0.08f);
Motor pitch_motor(1,Motor::SPEED,pos_pid,spd_pid);
//Motor yaw_motor(1,Motor::SPEED,pos_pid,spd_pid);
//电机接收反馈处理

osMessageQueueId_t can_Rx_queue1_handle;
osMessageQueueAttr_t can_Rx_queue1_attr_ = {.name = "can_Rx_queue1_attr",};

// osMessageQueueId_t can_Rx_queue2_handle;
// osMessageQueueAttr_t can_Rx_queue2_attr_ = {.name = "can_Rx_queue2_attr",};

osThreadId_t CanRxTaskHandle;
const osThreadAttr_t CANRx_Task_attributes = {
    .name = "CAN_Rx_Task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

void canRx_task(void *pvParameters) {
    while (true) {
        osMessageQueueGet(can_Rx_queue1_handle, &rx_data_buf,nullptr,osWaitForever);
        pitch_motor.canRxMsgCallback(rx_data_buf);
    }
}

//can发包
osThreadId_t CanTxTaskHandle;
const osThreadAttr_t CANTx_Task_attributes = {
    .name = "CAN_Rx_Task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

void canTx_task(void *pvParameters) {
    pitch_motor.SetSpeed(1);
    while (true) {
        const auto tick = osKernelGetTickCount();

        pitch_motor.Handle();
        send++;
        HAL_CAN_AddTxMessage(&hcan1, &tx_header, pitch_motor.tx_data, &can_tx_mail_box_);
        osDelayUntil(tick+1);
    }
}

void user_task_init(void) {
    IMUTaskHandle = osThreadNew(imu_task, NULL, &IMU_Task_attributes);

    can_Rx_queue1_handle = osMessageQueueNew(8,8,NULL);
    CanRxTaskHandle = osThreadNew(canRx_task, NULL, &CANRx_Task_attributes);

    CanTxTaskHandle = osThreadNew(canTx_task, NULL, &CANTx_Task_attributes);

    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO0_MSG_PENDING);
}
