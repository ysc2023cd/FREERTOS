#include "user_task.h"

#include <cmath>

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
uint8_t tx_data[8] = {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00};

uint32_t can_tx_mail_box_;

PID pos_pid_yaw(20.0f, 0.0f, 1.0f, 5.0f, 40.0f,0.1f);
PID spd_pid_yaw(0.04f, 0.0f, 0.0f, 0.0f, 3.0f,0.08f);
// PID pos_pid_yaw(1, 0, 0.1, 0, 100, 0.05);
// PID spd_pid_yaw(0.04, 0.003, 0.03, 0.177, 0.6, 0.2);
Motor yaw_motor(1,Motor::SPEED,pos_pid_yaw,spd_pid_yaw);

PID pos_pid_pitch(7 ,0.1, 1 ,10, 100, 0.05);
PID spd_pid_pitch(0.0119, 0, 0.0089, 0, 2.2, 0.2);
Motor pitch_motor(1,Motor::SPEED,pos_pid_pitch,spd_pid_pitch);
//电机接收反馈处理

osMessageQueueId_t can_Rx_queue_yaw;
osMessageQueueAttr_t can_Rx_queue_yaw_attr_ = {.name = "can_Rx_queue_yaw_attr",};

osMessageQueueId_t can_Rx_queue_pitch;
osMessageQueueAttr_t can_Rx_queue_pitch_attr_ = {.name = "can_Rx_queue_pitch_attr",};

osThreadId_t CanRxTask1Handle;
const osThreadAttr_t CANRx_Task1_attributes = {
    .name = "CAN_Rx_Task1",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

void canRx_task1(void *pvParameters) {
    while (true) {
        osMessageQueueGet(can_Rx_queue_pitch, &rx_data_buf,nullptr,osWaitForever);
        pitch_motor.canRxMsgCallback(rx_data_buf);
    }
}

osThreadId_t CanRxTask2Handle;
const osThreadAttr_t CANRx_Task2_attributes = {
    .name = "CAN_Rx_Task2",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

void canRx_task2(void *pvParameters) {
    while (true) {
        osMessageQueueGet(can_Rx_queue_yaw, &rx_data_buf,nullptr,osWaitForever);
        yaw_motor.canRxMsgCallback(rx_data_buf);
    }
}

float feedforwardcal(float current_angle) {
    float i[11] = {0.525,0.515,0.507,0.41,0.40,0.383,0.335,0.323,0.281,0.206,0.102};
    float angle[11] = {112,113,118,128,138,143,148,153,158,165,170};
    float feed_i=0;
    int index;
    if (current_angle < angle[0]) {
        feed_i=i[0] / 3 * 16384;
        return feed_i;
    }
    for (index = 1;index<11;index++) {
        if (angle[index]>=current_angle&&angle[index-1]<current_angle) {
            feed_i = (i[index] - i[index-1])/(angle[index] - angle[index-1])*(current_angle - angle[index-1])+i[index-1];
            break;
        }
    }
    if (current_angle > angle[10]) feed_i = i[10];
    feed_i = feed_i / 3 * 16384;
    return feed_i;
}
//can发包
osThreadId_t CanTxTaskHandle;
const osThreadAttr_t CANTx_Task_attributes = {
    .name = "CAN_Rx_Task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

void canTx_task(void *pvParameters) {
    yaw_motor.SetPosition(0);
    pitch_motor.SetPosition(138);

    int16_t pitch_i,yaw_i;
    while (true) {
        const auto tick = osKernelGetTickCount();
        yaw_i = yaw_motor.Handle();
        pitch_i = pitch_motor.Handle() + (int16_t)(feedforwardcal(pitch_motor.fdb_angle_));

        tx_data[0] = yaw_motor.tx_data[0];
        tx_data[1] = yaw_motor.tx_data[1];
        tx_data[6] = (uint8_t)(pitch_i >> 8 & 0xFF);
        tx_data[7] = (uint8_t)(pitch_i);

        HAL_CAN_AddTxMessage(&hcan1, &tx_header, tx_data, &can_tx_mail_box_);
        osDelayUntil(tick+1);
    }
}

extern RC dji;
osThreadId_t CtrlTask;
const osThreadAttr_t Ctrl_Task_attributes = {
    .name = "Ctrl_Rx_Task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

osSemaphoreId_t Ctrl_Semaphore;
const osSemaphoreAttr_t Ctrl_Semaphore_attr = {.name = "Ctrl_Semaphore",};

void ctrl_task(void *pvParameters) {
    while (true) {
        osSemaphoreAcquire(Ctrl_Semaphore,osWaitForever);

        if (fabs(dji.rc_data_.rc.ch0)>0.5) {
            yaw_motor.SetPosition(yaw_motor.target_angle_+dji.rc_data_.rc.ch0);
        }

        if (fabs(dji.rc_data_.rc.ch3)>0.5) {
            pitch_motor.SetPosition(pitch_motor.target_angle_+dji.rc_data_.rc.ch3);
        }
    }
}
void user_task_init(void) {
    IMUTaskHandle = osThreadNew(imu_task, NULL, &IMU_Task_attributes);

    Ctrl_Semaphore = osSemaphoreNew(1, 0, &Ctrl_Semaphore_attr);
    CtrlTask = osThreadNew(ctrl_task, NULL, &Ctrl_Task_attributes);

    can_Rx_queue_yaw = osMessageQueueNew(8,8,NULL);
    can_Rx_queue_pitch = osMessageQueueNew(8,8,NULL);
    CanRxTask1Handle = osThreadNew(canRx_task1, NULL, &CANRx_Task1_attributes);
    CanRxTask2Handle = osThreadNew(canRx_task2, NULL, &CANRx_Task2_attributes);

    CanTxTaskHandle = osThreadNew(canTx_task, NULL, &CANTx_Task_attributes);

    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO0_MSG_PENDING);
}
