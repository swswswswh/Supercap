#include <algorithm>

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
    const Complementary_PWM bus_bridge(&hhrtim1, Complementary_PWM::TIMER_A);
    const Complementary_PWM cap_bridge(&hhrtim1, Complementary_PWM::TIMER_E);
    BuckBoost BuckBooster(
        cap_bridge, bus_bridge,
        ADCSensor(&hadc1, UINT16_MAX / 2, -3.3f / UINT16_MAX / 0.002f / 20, 0.8f), //Isrc
        ADCSensor(&hadc4, UINT16_MAX / 2, -3.3f / UINT16_MAX / 0.002f / 20, 0.8f), //Ibus
        ADCSensor(&hadc3, UINT16_MAX / 2, -3.3f / UINT16_MAX / 0.002f / 20, 0.8f), //Ibat
        ADCSensor(&hadc2, 0, 3.3f / UINT16_MAX * 27 / 3, 0.8f),                    //Vsrc
        ADCSensor(&hadc2, 0, 3.3f / UINT16_MAX * 27 / 3, 0.8f),                    //Vbus
        ADCSensor(&hadc2, 0, 3.3f / UINT16_MAX * 27 / 3, 0.8f),                    //Vbat
        25, 3, 27, 18, 1000, 16
    );
    BuckBooster.init(); // 先启动ADC,让滤波器初始值阶段过去
    /**======当前版本ADC2连了多个通道,为了兼容接口暂时使用=======**/
    pBuckBooster = &BuckBooster;
    HAL_ADC_Stop_DMA(&hadc2);
    HAL_ADC_Start_DMA(&hadc2, reinterpret_cast<uint32_t *>(adc2_datas), 3);
    /**===================================================**/

    HAL_TIM_Base_Start_IT(&htim6); // 2KHz调用calc进行控制

    delay(100);
    BuckBooster.start(); // 启动H桥
    while (true) {
        static float VBus_backup = 0;
        static float IBus_backup = 0;
        static float Vsrc_backup = 0;
        static float Isrc_backup = 0;
        static float gain_backup = 0;
        delay(10);                                             // 小等一会儿,通过过瞬间启动掉压阶段再启动保护保护
        if (BuckBooster.Isrc > 40 || BuckBooster.Isrc < -40 || //超过41A就超过量程了
            BuckBooster.Ibus > 19 || BuckBooster.Ibus < -19 ||
            BuckBooster.Vsrc > 30 || BuckBooster.Vsrc < 0 ||
            BuckBooster.Vbus > 28 || BuckBooster.Vbus < 15) {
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
        pBuckBooster->Vbat_Sensor.origin_value = adc2_datas[2];
    }
}

PID CurrentPID(PID::position_type, 0, 0.001, 0);

void MY_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (&htim6 == htim) {
        //2KHz

        // float Target_Ibat = 30 / pBuckBooster->Vbat;
        float Target_Ibat = 2;

        /*PID控制*/
        // CurrentPID.SetLimit(NAN, NAN, 8, -8);
        // CurrentPID.SetTarget(Target_Ibat);
        // if (!(pBuckBooster->OVP_Src_flag || pBuckBooster->UVP_Src_flag ||
        //     pBuckBooster->OVP_Bus_flag || pBuckBooster->UVP_Bus_flag ||
        //     pBuckBooster->OCP_Src_flag || pBuckBooster->OCP_Bus_flag)) {
        //     pBuckBooster->target_Ibus = CurrentPID.calc(IBat);
        // }

        /*推导*/ /*其实就是PID只用了I*/
        // pBuckBooster->target_Ibus += (Target_Ibat - IBat) * 0.001;
        // pBuckBooster->target_Ibus = std::clamp(pBuckBooster->target_Ibus, -8.0f, 8.0f);

        /*定值*/
        pBuckBooster->target_Ibus = Target_Ibat;
        pBuckBooster->calc();
    }
}
