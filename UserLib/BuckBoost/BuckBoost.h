/**
 * @brief 		BuckBoost 4管升降压库
 * @detail
 * @author 	    Haoqi Liu
 * @date        24-12-7
 * @version 	V1.0.0
 * @note 		依赖于Complementary_PWM.h互补PWM库
 * @warning	    
 * @par 		历史版本
                V1.0.0创建于24-12-7
 * */

#ifndef BUCKBOOST_H
#define BUCKBOOST_H

#include "Complementary_PWM.h"
#include "ADCSensor.h"
#include "PID.h"

/**
 * @brief   双向四管BuckBoost
 * @note    目前仅实现输出恒压输出功能
 */
class BuckBoost {
    friend void StartDebugTask(void *argument);
    friend void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc);

public:
    BuckBoost(const Complementary_PWM& InputBridge, const Complementary_PWM& OutputBridge,
              ADCSensor&& IinSensor, ADCSensor&& IoutSensor, ADCSensor&& VinSensor, ADCSensor&& VoutSensor,
              float OVP_IN, float UVP_IN, float OVP_OUT, float UVP_OUT, float OCP_IN, float OCP_OUT)
        : OVP_IN(OVP_IN), UVP_IN(UVP_IN), OVP_OUT(OVP_OUT), UVP_OUT(UVP_OUT),
          OCP_IN(OCP_IN), OCP_OUT(OCP_OUT), InputBridge(InputBridge), OutputBridge(OutputBridge),
          IinSensor(IinSensor), IoutSensor(IoutSensor), VinSensor(VinSensor), VoutSensor(VoutSensor) {};

    void Start();
    void Stop() const;
    void Calc();

    float OVP_IN{}, UVP_IN{}, OVP_OUT{}, UVP_OUT{}; // 过压保护
    float OCP_IN{}, OCP_OUT{};                      // 过流保护
    float target_output_voltage{};                  // 控制目标
    float target_output_current{};                  // 控制目标
    float Iin{}, Iout{}, Vin{}, Vout{};             // 电流电压等数据
private:
    void SetGain(float gain) const;

    float gain{0};
    float gain1{0};
    float gain2{0};

    float pwm_max_duty{0.98f};      // 最大占空比.由于使用自举电容驱动,故占空比不能为0
    Complementary_PWM InputBridge;  // 输入桥
    Complementary_PWM OutputBridge; // 输出桥
    ADCSensor IinSensor, IoutSensor, VinSensor, VoutSensor;
    PID VoltagePID{PID::position_type, 0.0, 0.0011f, 0.009};  // 电压PID
    PID CurrentPID{PID::position_type, 0.0f, 0.008f, 0.023f}; // 电流PID
};

#endif //BUCKBOOST_H
