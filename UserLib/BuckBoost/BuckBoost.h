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
 * @note    定义电流由Bus往Src方向为正,由Src往Bus方向为负
 * @note    定义电流由Bat往Bus方向为正,由Bus往Bat方向为负
 * @note    目前仅实现输出恒流输出功能
 */
class BuckBoost {
    friend void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc);

public:
    BuckBoost(const Complementary_PWM& SrcBridge, const Complementary_PWM& BusBridge,
              ADCSensor&& Isrc_Sensor, ADCSensor&& Ibus_Sensor, ADCSensor&& Ibat_Sensor,
              ADCSensor&& Vsrc_Sensor, ADCSensor&& Vbus_Sensor, ADCSensor&& Vbat_Sensor,
              float OVP_Src, float UVP_Src, float OVP_Bus, float UVP_Bus, float OCP_Src, float OCP_Bus)
        : OVP_Src(OVP_Src), UVP_Src(UVP_Src), OVP_Bus(OVP_Bus), UVP_Bus(UVP_Bus),
          OCP_Src(OCP_Src), OCP_Bus(OCP_Bus), SrcBridge(SrcBridge), BusBridge(BusBridge),
          Isrc_Sensor(Isrc_Sensor), Ibus_Sensor(Ibus_Sensor), Ibat_Sensor(Ibat_Sensor),
          Vsrc_Sensor(Vsrc_Sensor), Vbus_Sensor(Vbus_Sensor), Vbat_Sensor(Vbat_Sensor) {};

    void init();     // 初始化,主要是启动ADC
    void start();    // 启动
    void stop();     // 停止
    void shutdown(); // 急停
    void calc();     // 控制函数,需定时调用

    /*可配置*/
    float OVP_Src{}, UVP_Src{}, OVP_Bus{}, UVP_Bus{}; // 过压保护
    float OCP_Src{}, OCP_Bus{};                       // 过流保护
    float target_Ibus{0};                             // 控制目标,warning:仅验证过正数

    /*仅读取*/
    float gain{1};                                 // 增益
    float pid_gain{1};                             // PID计算增益
    bool alive{true};                              // 是否建在
    bool is_working{false};                        // 是否工作(H桥)
    float leave_capacity{0};                       // 剩余电量
    float Isrc{}, Ibus{}, Ibat{};                  // 电流数据（已校准）
    float Ibat_raw{};                              // Ibat 原始采样值（未经校准，供校准任务使用）
    float Vsrc{}, Vbus{}, Vbat{};                  // 电压数据
    bool UVP_Src_flag{false}, UVP_Bus_flag{false}; // 保护标志
    bool OVP_Src_flag{false}, OVP_Bus_flag{false}; // 保护标志
    bool OCP_Src_flag{false}, OCP_Bus_flag{false}; // 保护标志
    float UVP_Src_gain{1}, UVP_Bus_gain{1};        // 保护增益
    float OVP_Src_gain{1}, OVP_Bus_gain{1};        // 保护增益
    float OCP_Src_gain{1}, OCP_Bus_gain{1};        // 保护增益

private:
    void SetGain(float gain) const;

    LowPassFilter_1_Order gain_filter{1};                       // gain滤波
    float pwm_max_duty{0.98f};                                  // 最大占空比.由于使用自举电容驱动,故占空比不能为0
    Complementary_PWM SrcBridge;                                // 输入桥
    Complementary_PWM BusBridge;                                // 输出桥
    ADCSensor Isrc_Sensor, Ibus_Sensor, Ibat_Sensor;            // 电流传感器
    ADCSensor Vsrc_Sensor, Vbus_Sensor, Vbat_Sensor;            // 电压传感器
    PID CurrentPID{PID::position_type, 0.0f, -0.008f, -0.023f}; // 电流PID
};

#endif //BUCKBOOST_H
