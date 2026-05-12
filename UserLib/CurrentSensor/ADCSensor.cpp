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
    return calibration_fn ? calibration_fn(sampled_value) : sampled_value;
}

float ADCSensor::value_raw() {
    return gain * static_cast<float>(static_cast<int32_t>(filter_instance(origin_value)) - offset);
}

float ADCSensor::calibrate_ibat(float sample) {
    return Calibration_Apply(sample);
}