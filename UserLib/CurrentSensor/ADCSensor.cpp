//
// Created by 26757 on 24-9-30.
//

#include "ADCSensor.h"

#include <cstddef>

namespace {
    struct CalPoint {
        float sample; // 采样得到的IBAT
        float actual; // 对应的实际IBAT
    };

    // TODO: 把这里替换成自己的标定表数据即可。
    // 要求 sample 按从小到大排列，actual 为对应的实际值。
    constexpr CalPoint kIbatCalTable[] = {
        {-0.120f, 0.346f},
        {0.075f, 0.545f},
        {0.332f, 0.845f},
        {0.547f, 1.045f},
        {0.704f, 1.244f},
        {0.925f, 1.445f},
        {1.329f, 1.844f},
        {1.602f, 2.143f},
        {2.031f, 2.544f},
        {2.312f, 2.844f},
        {2.612f, 3.144f},
        {2.932f, 3.445f},
        {3.240f, 3.744f},
        {3.516f, 4.045f},
        {3.842f, 4.345f},
        {4.150f, 4.644f},
        {4.349f, 4.844f},
    };

    constexpr std::size_t kIbatCalTableSize = sizeof(kIbatCalTable) / sizeof(kIbatCalTable[0]);

    float apply_calibration_table(float sample) {
        if (sample <= kIbatCalTable[0].sample) {
            return sample;
        }
        if (sample >= kIbatCalTable[kIbatCalTableSize - 1].sample) {
            return sample;
        }

        for (std::size_t i = 0; i < kIbatCalTableSize - 1; ++i) {
            const CalPoint &left = kIbatCalTable[i];
            const CalPoint &right = kIbatCalTable[i + 1];

            if (sample < left.sample || sample > right.sample) continue;

            const float span = right.sample - left.sample;
            if (span == 0.0f) return left.actual;

            const float ratio = (sample - left.sample) / span;
            return left.actual + ratio * (right.actual - left.actual);
        }

        return sample;
    }
} // namespace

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

float ADCSensor::calibrate_ibat(float sample) {
    return apply_calibration_table(sample);
}