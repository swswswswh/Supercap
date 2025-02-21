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
    ADCSensor() = delete;

    ADCSensor(ADC_HandleTypeDef *hadc, const int32_t offset, const float Gain, const float k)
        : hadc(hadc), offset(offset), gain(Gain), filter_instance(k) {
        HAL_ADCEx_Calibration_Start(hadc, ADC_SINGLE_ENDED); // 单端输入校准
    }

    void start();

    void stop() const;

    /**
     * @brief 获取当前电流值,会经过滤波器
     * @return 电流值,单位A
     * */
    [[nodiscard]] float value();

private:
    ADC_HandleTypeDef *hadc;
    int32_t offset;
    float gain;
    uint16_t origin_value = 0;
    LowPassFilter<uint16_t> filter_instance{1};
};

#endif //SUPERCAP_CADCSENSOR_H
