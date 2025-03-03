#include "task_public.h"
#include "sys_public.h"

#include "BuckBoost.h"

#include "usart.h"

void StartDebugTask(void *argument) {
    RetargetInit(&huart5);

    // extern BuckBoost *pBuckBooster;
    //
    // delay(10);
    // sys_log_info("InputBridge Frequency:%uHz\n", pBuckBooster->SrcBridge.GetFrequency());
    // sys_log_info("InputBridge Period:%u\n", pBuckBooster->SrcBridge.GetPeriod());
    // sys_log_info("OutputBridge Frequency:%uHz\n", pBuckBooster->BusBridge.GetFrequency());
    // sys_log_info("OutputBridge Period:%u\n", pBuckBooster->BusBridge.GetPeriod());

    delay(10);
    for (;;) {
        // sys_log("%.3f,%.3f,%.3f,%.3f,%.3f\n",
        //         pBuckBooster->Vsrc, pBuckBooster->Vbus,
        //         pBuckBooster->Isrc, pBuckBooster->Ibus,
        //         pBuckBooster->gain
        // );
        // if (pBuckBooster->Vsrc > 24) HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);
        // else HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);
        delay(10);
    }
}
