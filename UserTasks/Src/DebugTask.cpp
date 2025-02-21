#include "task_public.h"
#include "sys_public.h"

#include "ADCSensor.h"
#include "BuckBoost.h"

#include "usart.h"

void StartDebugTask(void *argument) {
    RetargetInit(&huart5);

    extern BuckBoost *pBuckBooster;

    delay(10);
    sys_log_info("InputBridge Frequency:%uHz\n", pBuckBooster->InputBridge.GetFrequency());
    sys_log_info("InputBridge Period:%u\n", pBuckBooster->InputBridge.GetPeriod());
    sys_log_info("OutputBridge Frequency:%uHz\n", pBuckBooster->OutputBridge.GetFrequency());
    sys_log_info("OutputBridge Period:%u\n", pBuckBooster->OutputBridge.GetPeriod());

    delay(10);
    for (;;) {
        sys_log("%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
                pBuckBooster->Vin, pBuckBooster->Vout,
                pBuckBooster->Iin, pBuckBooster->Iout,
                pBuckBooster->gain1, pBuckBooster->gain2
        );
    }
}
