//
// Created by 26757 on 24-9-30.
//

#include "ADCSensor.h"
#include "../Calibration/Calibration.h"  // 使用串口可动态管理的校准表

void ADCSensor::start() {
    HAL_ADC_Start_DMA(hadc, reinterpret_cast<uint32_t *>(&origin_value), 1);
}

void ADCSensor::stop() const {
    HAL_ADC_Stop_DMA(hadc);
}

float ADCSensor::value() {
    const float sampled_value = gain * static_cast<float>(static_cast<int32_t>(filter_instance(origin_value)) - offset);
    last_raw = sampled_value;  // 保存滤波后的原始值供 value_raw() 使用
    return calibration_fn ? calibration_fn(sampled_value) : sampled_value;
}

// 返回与 value() 同周期的原始采样值（不会二次调用滤波器）
float ADCSensor::value_raw() {
    return last_raw;
}

float ADCSensor::calibrate_ibat(float sample) {
    return Calibration_Apply(sample);
}