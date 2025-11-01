//
// Created by Lenovo on 2025/11/1.
//

#include "user_task.h"
#include "cmsis_os.h"

uint32_t cnt=0;

osThreadId_t UserTaskHandle;
const osThreadAttr_t User_Task_attributes = {
    .name = "User_Task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

void user_task(void *pvParameters) {
    while (true) {
        const auto tick = osKernelGetTickCount();
        cnt++;
        osDelayUntil(tick+1);
    }
}

void user_task_init(void) {
    UserTaskHandle = osThreadNew(user_task, NULL, &User_Task_attributes);
}