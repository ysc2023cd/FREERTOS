//
// Created by Lenovo on 2025/11/1.
//

#ifndef FREERTOS_USER_TASK_H
#define FREERTOS_USER_TASK_H

#ifdef __cplusplus
extern "C"{
#endif
    void user_task(void *pvParameters) ;
    void user_task_init(void) ;
#ifdef __cplusplus
    }
#endif
#endif //FREERTOS_USER_TASK_H