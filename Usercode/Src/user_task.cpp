//
// Created by Lenovo on 2025/11/1.
//

#include "user_task.h"
#include "cmsis_os.h"

uint32_t cnt=0;
uint32_t send = 0;
uint32_t recv = 0;
const auto flag1 = 1U << 0;
const auto flag2 = 1U << 1;

osEventFlagsId_t UserEventHandle;
const osEventFlagsAttr_t UserEventAttributes = {.name = "UserEvent"};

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
        osEventFlagsSet(UserEventHandle, flag1);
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
        osEventFlagsWait(UserEventHandle,flag1|flag2,osFlagsWaitAny,osWaitForever);
        recv++;
        osEventFlagsClear(UserEventHandle,flag1|flag2);
    }
}

void user_task_init(void) {
    UserTaskHandle = osThreadNew(user_task, NULL, &User_Task_attributes);

    UserTask1Handle = osThreadNew(user_task1, NULL, &User_Task1_attributes);

    UserEventHandle = osEventFlagsNew(&UserEventAttributes);
}