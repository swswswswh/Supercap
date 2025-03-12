/**
 * @brief 		FreeRTOS任务公共头文件
 * @detail
 * @author 	    Haoqi Liu
 * @date        24-11-24
 * @version 	V1.0.0
 * @note        任务函数必须在此文件定义,否则在app_freertos.c中找不到该函数符号
 * @warning
 * @par 		历史版本
                V1.0.0创建于24-11-24
 * */

#ifndef TASK_PUBLIC_H
#define TASK_PUBLIC_H

#include "cmsis_os2.h"

#ifdef __cplusplus
extern "C" {
#endif

/**=======================================C头文件内容======================================**/
extern osThreadId_t CAN_TransTaskHandle;;
//任务句柄和任务函数声明
//任务函数必须在此定义,否则在app_freertos.c中找不到该函数符号
extern void StartDebugTask(void *argument);
extern void StartLoopCtrlTask(void *argument);
extern void StartCAN_TransTask(void *argument);
/**======================================================================================**/
#include "tim.h"
extern void MY_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);

#ifdef __cplusplus
};
#endif

#endif //TASK_PUBLIC_H
