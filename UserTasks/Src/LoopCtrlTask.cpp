#include "task_public.h"
#include "sys_public.h"

#include "BuckBoost.h"
#include "ADCSensor.h"

#include "hrtim.h"
#include "tim.h"

/**======当前版本ADC2连了多个通道,为了兼容接口暂时使用=======**/
BuckBoost *pBuckBooster;
ADCSensor *pVBat_Sensor;
ADCSensor *pIBat_Sensor;
float VBat{};
float IBat{};
uint16_t adc2_datas[3];
/**===================================================**/

void StartLoopCtrlTask(void *argument) {
    // ADCSensor ICap_Sensor(&hadc1, -INT16_MAX / 2, 3.3f / UINT16_MAX / 0.002f / 20, 0.8f);
    // ADCSensor IBus_Sensor(&hadc4, -UINT16_MAX / 2, 3.3f / UINT16_MAX / 0.002f / 20, 0.8f);
    // ADCSensor VCap_Sensor(&hadc2, 0, 3.3f / UINT16_MAX * 27 / 3, 0.8f);
    // ADCSensor VBus_Sensor(&hadc2, 0, 3.3f / UINT16_MAX * 27 / 3, 0.8f);
    ADCSensor IBat_Sensor(&hadc3, UINT16_MAX / 2, -3.3f / UINT16_MAX / 0.002f / 20, 0.8f);
    ADCSensor VBat_Sensor(&hadc2, 0, 3.3f / UINT16_MAX * 27 / 3, 0.8f);
    IBat_Sensor.start();

    const Complementary_PWM bus_bridge(&hhrtim1, Complementary_PWM::TIMER_A);
    const Complementary_PWM cap_bridge(&hhrtim1, Complementary_PWM::TIMER_E);
    BuckBoost BuckBooster(
        cap_bridge, bus_bridge,
        ADCSensor(&hadc1, UINT16_MAX / 2, -3.3f / UINT16_MAX / 0.002f / 20, 0.8f), //ICap
        ADCSensor(&hadc4, UINT16_MAX / 2, -3.3f / UINT16_MAX / 0.002f / 20, 0.8f), //IBus
        ADCSensor(&hadc2, 0, 3.3f / UINT16_MAX * 27 / 3, 0.8f),                    //VCap
        ADCSensor(&hadc2, 0, 3.3f / UINT16_MAX * 27 / 3, 0.8f),                    //VBus
        25, 3, 26, 15, 1000, 5
    );
    BuckBooster.init(); // 先启动ADC,让滤波器初始值阶段过去
    /**======当前版本ADC2连了多个通道,为了兼容接口暂时使用=======**/
    pBuckBooster = &BuckBooster;
    pIBat_Sensor = &IBat_Sensor;
    pVBat_Sensor = &VBat_Sensor;
    HAL_ADC_Stop_DMA(&hadc2);
    HAL_ADC_Start_DMA(&hadc2, reinterpret_cast<uint32_t *>(adc2_datas), 3);
    /**===================================================**/

    HAL_TIM_Base_Start_IT(&htim6); // 2KHz调用calc进行控制

    BuckBooster.start(); // 启动H桥
    while (1) {
        static float VBus_backup = 0;
        static float IBus_backup = 0;
        static float Vsrc_backup = 0;
        static float Isrc_backup = 0;
        static float gain_backup = 0;
        delay(10); // 小等一会儿,通过过瞬间启动掉压阶段再启动保护保护
        if (BuckBooster.Isrc > 20 || BuckBooster.Isrc < -20 ||
            BuckBooster.Ibus > 9 || BuckBooster.Ibus < -9 ||
            BuckBooster.Vsrc > 30 || BuckBooster.Vsrc < 0 ||
            BuckBooster.Vbus > 25 || BuckBooster.Vbus < 15) {
            BuckBooster.stop();
            Vsrc_backup = BuckBooster.Vsrc;
            Isrc_backup = BuckBooster.Isrc;
            VBus_backup = BuckBooster.Vbus;
            IBus_backup = BuckBooster.Ibus;
            gain_backup = BuckBooster.gain;
            while (true) {
                HAL_Delay(100);
                HAL_GPIO_TogglePin(LED3_GPIO_Port,LED3_Pin);
            }
        }
    }
}

// void boost_fault() {
//     pBuckBooster->stop();
//     while (true) {
//         HAL_Delay(100);
//         HAL_GPIO_TogglePin(LED3_GPIO_Port,LED3_Pin);
//     }
// }

/**======当前版本ADC2连了多个通道,为了兼容接口暂时使用=======**/
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) {
    // if (&hadc1 == hadc) {
    //     // Icap过流保护
    //     const float Icap = pBuckBooster->Isrc_Sensor.gain *
    //         (pBuckBooster->Isrc_Sensor.origin_value - pBuckBooster->Isrc_Sensor.offset);
    //     if (Icap > 20 || Icap < -20) {
    //         boost_fault();
    //     }
    // }
    // if (&hadc4 == hadc) {
    //     // Ibus过流保护
    //     const float Ibus = pBuckBooster->Ibus_Sensor.gain *
    //         (pBuckBooster->Ibus_Sensor.origin_value - pBuckBooster->Ibus_Sensor.offset);
    //     if (Ibus > 7 || Ibus < -7) {
    //         boost_fault();
    //     }
    // }
    if (&hadc2 == hadc) {
        pBuckBooster->Vsrc_Sensor.origin_value = adc2_datas[0];
        pBuckBooster->Vbus_Sensor.origin_value = adc2_datas[1];
        pVBat_Sensor->origin_value = adc2_datas[2];
    }
}

void MY_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (&htim6 == htim) {
        //2KHz
        IBat = pIBat_Sensor->value();
        VBat = pVBat_Sensor->value();
        pBuckBooster->target_Ibus = 1;
        pBuckBooster->calc();
    }
}
