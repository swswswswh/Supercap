//
// Created by 26757 on 24-9-30.
//

#include "ADCSensor.h"

void ADCSensor::start() {
    HAL_ADC_Start_DMA(hadc, reinterpret_cast<uint32_t *>(&origin_value), 1);
}

void ADCSensor::stop() const {
    HAL_ADC_Stop_DMA(hadc);
}

float ADCSensor::value() {
    return gain * static_cast<float>(static_cast<int32_t>(filter_instance.filter(origin_value)) - offset);
}