#include "task_public.h"
#include "sys_public.h"

#include "BuckBoost.h"
#include "ADCSensor.h"

#include "hrtim.h"
#include "tim.h"

/**======当前版本ADC2连了多个通道,为了兼容接口暂时使用=======**/
BuckBoost *pBuckBooster;
uint16_t adc2_datas[3];
/**===================================================**/

void StartLoopCtrlTask(void *argument) {
    // ADCSensor ICap_Sensor(&hadc1, UINT16_MAX / 2, 3.3f / UINT16_MAX / 0.002f / 20, 0.8f);
    // ADCSensor IBus_Sensor(&hadc4, UINT16_MAX / 2, 3.3f / UINT16_MAX / 0.002f / 20, 0.8f);
    // ADCSensor VCap_Sensor(&hadc2, 0, 3.3f / UINT16_MAX * 27 / 3, 0.8f);
    // ADCSensor VBus_Sensor(&hadc2, 0, 3.3f / UINT16_MAX * 27 / 3, 0.8f);
    // ADCSensor IBat_Sensor(&hadc3, UINT16_MAX / 2, 3.3f / UINT16_MAX / 0.002f / 20, 0.8f);
    // ADCSensor VBat_Sensor(&hadc2, 0, 3.3f / UINT16_MAX * 27 / 3, 0.8f);

    const Complementary_PWM bus_bridge(&hhrtim1, Complementary_PWM::TIMER_A);
    const Complementary_PWM cap_bridge(&hhrtim1, Complementary_PWM::TIMER_E);
    BuckBoost BuckBooster(
        cap_bridge, bus_bridge,
        ADCSensor(&hadc1, UINT16_MAX / 2, -3.3f / UINT16_MAX / 0.002f / 20, 0.8f), //ICap
        ADCSensor(&hadc4, UINT16_MAX / 2, -3.3f / UINT16_MAX / 0.002f / 20, 0.8f), //IBus
        ADCSensor(&hadc2, 0, 3.3f / UINT16_MAX * 27 / 3, 0.8f),                   //VCap
        ADCSensor(&hadc2, 0, 3.3f / UINT16_MAX * 27 / 3, 0.8f),                   //VBus
        26.5, 2, 26, 15, 1000, 5
    );
    BuckBooster.target_output_current = 1;
    BuckBooster.Start();

    /**======当前版本ADC2连了多个通道,为了兼容接口暂时使用=======**/
    pBuckBooster = &BuckBooster;
    HAL_ADC_Stop_DMA(&hadc2);
    HAL_ADC_Start_DMA(&hadc2, reinterpret_cast<uint32_t *>(adc2_datas), 3);
    /**===================================================**/

    HAL_TIM_Base_Start_IT(&htim6);
    while (1) {
        delay(10);
    }
}

/**======当前版本ADC2连了多个通道,为了兼容接口暂时使用=======**/
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) {
    if (&hadc2 == hadc) {
        pBuckBooster->Vbus_Sensor.origin_value = adc2_datas[1];
        pBuckBooster->Vsrc_Sensor.origin_value  = adc2_datas[0];
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (&htim6 == htim) { //2KHz
        pBuckBooster->Calc();
    }
}
