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
    osThreadSuspend(CAN_TransTaskHandle);
    const Complementary_PWM bus_bridge(&hhrtim1, Complementary_PWM::TIMER_A);
    const Complementary_PWM cap_bridge(&hhrtim1, Complementary_PWM::TIMER_E);
    BuckBoost BuckBooster(
        cap_bridge, bus_bridge,
        ADCSensor(&hadc1, UINT16_MAX / 2, -3.3f / UINT16_MAX / 0.002f / 20, 0.8f), //Isrc
        ADCSensor(&hadc4, UINT16_MAX / 2, -3.3f / UINT16_MAX / 0.002f / 20, 0.8f), //Ibus
        ADCSensor(&hadc3, UINT16_MAX / 2, 3.3f / UINT16_MAX / 0.002f / 20, 0.8f, &ADCSensor::calibrate_ibat),  //Ibat
        ADCSensor(&hadc2, 0, 3.3f / UINT16_MAX * 27 / 3, 0.8f),                    //Vsrc
        ADCSensor(&hadc2, 0, 3.3f / UINT16_MAX * 27 / 3, 0.8f),                    //Vbus
        ADCSensor(&hadc2, 0, 3.3f / UINT16_MAX * 27 / 3, 0.8f),                    //Vbat
        26, 3, 27, 0, 1000, 16
    );
    BuckBooster.init(); // 先启动ADC,让滤波器初始值阶段过去
    /**======当前版本ADC2连了多个通道,为了兼容接口暂时使用=======**/
    pBuckBooster = &BuckBooster;
    HAL_ADC_Stop_DMA(&hadc2);
    HAL_ADC_Start_DMA(&hadc2, reinterpret_cast<uint32_t *>(adc2_datas), 3);
    /**===================================================**/

    HAL_TIM_Base_Start_IT(&htim6); // 2KHz调用calc进行控制

    delay(100);
    osThreadResume(CAN_TransTaskHandle);
    // BuckBooster.target_Ibus = 3.7;
    // BuckBooster.start(); // 启动H桥
    delay(10);           // 小等一会儿,通过过瞬间启动掉压阶段再启动保护保护
    while (true) {
        static uint16_t protect_count = 0;
        static uint16_t reset_count = 0;

        HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, pBuckBooster->alive ? GPIO_PIN_SET : GPIO_PIN_RESET);
        HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, pBuckBooster->leave_capacity > 95 ? GPIO_PIN_SET : GPIO_PIN_RESET);

        delay(1); //每1ms检查一次
        static uint8_t flag = 0;
        switch (flag) {
            case 0: // 保护监测
                if (BuckBooster.is_working &&
                    (BuckBooster.Isrc > 40 || BuckBooster.Isrc < -40 || //超过41A就超过量程了
                     BuckBooster.Ibus > 19 || BuckBooster.Ibus < -19 ||
                     BuckBooster.Vsrc > 30 || BuckBooster.Vsrc < 0 ||
                     BuckBooster.Vbus > 28 || BuckBooster.Vbus < 15)) {
                    protect_count++;
                } else {
                    protect_count = 0;
                }
                if (protect_count >= 5) flag = 1; // 如果连续5ms都超过底线值,则进入底线保护
                break;
            case 1: // 保护并记录
                BuckBooster.shutdown();
                static float Vsrc_backup = BuckBooster.Vsrc;
                static float Isrc_backup = BuckBooster.Isrc;
                static float VBus_backup = BuckBooster.Vbus;
                static float IBus_backup = BuckBooster.Ibus;
                static float gain_backup = BuckBooster.gain;
                flag = 2;
                break;
            case 2: // 重启计时
                reset_count++;
                if (reset_count % 100 == 0) HAL_GPIO_TogglePin(LED3_GPIO_Port,LED3_Pin);
                if (reset_count > 2000) HAL_NVIC_SystemReset(); // 2s后重启
                break;
            default:
                flag = 0;
                break;
        }
    }
}

/**======当前版本ADC2连了多个通道,为了兼容接口暂时使用=======**/
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) {
    if (&hadc2 == hadc) {
        pBuckBooster->Vsrc_Sensor.origin_value = adc2_datas[0];
        pBuckBooster->Vbat_Sensor.origin_value = adc2_datas[1];
        pBuckBooster->Vbus_Sensor.origin_value = adc2_datas[2];
    }
}

PID CurrentPID(PID::position_type, 0, 0.001, 0);

void MY_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (&htim6 == htim) {
        //2KHz
        pBuckBooster->calc();
    }
}
