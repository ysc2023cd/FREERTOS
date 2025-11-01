//
// Created by Lenovo on 2025/11/1.
//

#include "user_task.h"
#include "cmsis_os.h"

uint32_t cnt=0;
uint32_t send = 0;
uint32_t recv = 0;

osMessageQueueId_t message_queue_handle;

osSemaphoreId_t UserSemaphoreHandle;
const osSemaphoreAttr_t User_Semaphore_attributes = {.name = "User_Semaphore",};

osThreadId_t UserTaskHandle;
const osThreadAttr_t User_Task_attributes = {
    .name = "User_Task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

void user_task(void *pvParameters) {
    while (true) {
        const auto tick = osKernelGetTickCount();
        send++;
        osSemaphoreRelease(UserSemaphoreHandle);
        osDelayUntil(tick+1);
    }
}

osThreadId_t UserTask1Handle;
const osThreadAttr_t User_Task1_attributes = {
    .name = "User_Task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

void user_task1(void *pvParameters) {
    while (true) {
        osSemaphoreAcquire(UserSemaphoreHandle, osWaitForever);
        recv++;
    }
}

void user_task_init(void) {
    UserTaskHandle = osThreadNew(user_task, NULL, &User_Task_attributes);

    UserTask1Handle = osThreadNew(user_task1, NULL, &User_Task1_attributes);

    UserSemaphoreHandle = osSemaphoreNew(1, 0, &User_Semaphore_attributes);
}