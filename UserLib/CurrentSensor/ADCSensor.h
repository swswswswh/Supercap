//
// Created by 26757 on 24-9-30.
//

#ifndef SUPERCAP_CADCSENSOR_H
#define SUPERCAP_CADCSENSOR_H

#include "adc.h"
#include "Filters.h"

/**
 * @brief 电流传感器类.以ADC中值为0电流
 * */
class ADCSensor {
    friend void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc);

public:
    using CalibrationFn = float (*)(float);

    ADCSensor() = delete;

    ADCSensor(ADC_HandleTypeDef *hadc, const int32_t offset, const float Gain, const float k,
              CalibrationFn calibration = nullptr)
        : hadc(hadc), offset(offset), gain(Gain), filter_instance(k), origin_value(offset), calibration_fn(calibration) {
        HAL_ADCEx_Calibration_Start(hadc, ADC_SINGLE_ENDED); // 单端输入校准
    }

    void start();

    void stop() const;

    /**
     * @brief 获取当前电流值,会经过滤波器
     * @return 电流值,单位A
     * */
    [[nodiscard]] float value();

    /**
     * @brief 获取原始（未经校准的）采样值
     * @return 原始电流值,单位A,不经过 calibration_fn
     * */
    [[nodiscard]] float value_raw();

    /**
     * @brief IBAT采样值 -> 实际值 的拟合函数
     * @param sample 采样得到的IBAT,单位A
     * @return 校准后的实际IBAT,单位A
     */
    static float calibrate_ibat(float sample);

private:
    ADC_HandleTypeDef *hadc;
    int32_t offset;
    float gain;
    uint16_t origin_value;
    float   last_raw{0};                     // 最近一次 value() 滤波后的原始值（供 value_raw() 读取）
    LowPassFilter_1_Order filter_instance;
    CalibrationFn calibration_fn;
};

#endif //SUPERCAP_CADCSENSOR_H
