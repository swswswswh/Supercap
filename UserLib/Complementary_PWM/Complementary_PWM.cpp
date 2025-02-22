#include "Complementary_PWM.h"

#include "sys_public.h"

uint32_t Complementary_PWM::GetFrequency() const {
    return frequency;
}

uint32_t Complementary_PWM::GetPeriod() const {
    return __HAL_HRTIM_GETPERIOD(hhrtim, timer_index);
}

float Complementary_PWM::GetDuty() const {
    const uint32_t compare = __HAL_HRTIM_GETCOMPARE(hhrtim, timer_index, HRTIM_COMPAREUNIT_1);
    return static_cast<float>(compare) / static_cast<float>(GetPeriod());
}

void Complementary_PWM::SetDuty(float duty) const {
    assert_param(duty>=0);
    auto half_compare_value = static_cast<decltype(period)>(static_cast<float>(period) / 2 * duty);
    half_compare_value = half_compare_value > max_compare_value ? max_compare_value : half_compare_value;
    __HAL_HRTIM_SETCOMPARE(hhrtim, timer_index, HRTIM_COMPAREUNIT_1, period / 2 - half_compare_value);
    __HAL_HRTIM_SETCOMPARE(hhrtim, timer_index, HRTIM_COMPAREUNIT_3, period / 2 + half_compare_value);
    // sys_log_info("Complementary_PWM::SetDuty:%.2f\n", duty);
}

void Complementary_PWM::Start() const {
    HAL_HRTIM_WaveformOutputStart(hhrtim, timer_output);
    // sys_log_info("Complementary_PWM::Start:PWM Started\n");
}

void Complementary_PWM::Stop() const {
    HAL_HRTIM_WaveformOutputStop(hhrtim, timer_output);
    // sys_log_info("Complementary_PWM::Start:PWM Stopped\n");
}

uint32_t Complementary_PWM::timer_id() const {
    switch (timer_index) {
        case TIMER_A:
            return HRTIM_TIMERID_TIMER_A;
        case TIMER_B:
            return HRTIM_TIMERID_TIMER_B;
        case TIMER_C:
            return HRTIM_TIMERID_TIMER_C;
        case TIMER_D:
            return HRTIM_TIMERID_TIMER_D;
        case TIMER_E:
            return HRTIM_TIMERID_TIMER_E;
        case TIMER_F:
            return HRTIM_TIMERID_TIMER_F;
        default:
            return 0;
    }
}

void Complementary_PWM::update_timer_output() {
    switch (timer_index) { // 设置HRTIM Timer Output
        case TIMER_A:
            timer_output = HRTIM_OUTPUT_TA1 | HRTIM_OUTPUT_TA2;
            break;
        case TIMER_B:
            timer_output = HRTIM_OUTPUT_TB1 | HRTIM_OUTPUT_TB2;
            break;
        case TIMER_C:
            timer_output = HRTIM_OUTPUT_TC1 | HRTIM_OUTPUT_TC2;
            break;
        case TIMER_D:
            timer_output = HRTIM_OUTPUT_TD1 | HRTIM_OUTPUT_TD2;
            break;
        case TIMER_E:
            timer_output = HRTIM_OUTPUT_TE1 | HRTIM_OUTPUT_TE2;
            break;
        case TIMER_F:
            timer_output = HRTIM_OUTPUT_TF1 | HRTIM_OUTPUT_TF2;
            break;
    }
}

void Complementary_PWM::update_frequency() {
    const uint64_t AHB2_Frequency = HAL_RCC_GetPCLK2Freq();
    uint64_t HRTIM_Frequency;
    switch (__HAL_HRTIM_GetClockPrescaler(hhrtim, timer_index)) {
        case HRTIM_PRESCALERRATIO_MUL32:
            HRTIM_Frequency = AHB2_Frequency * 32;
            break;
        case HRTIM_PRESCALERRATIO_MUL16:
            HRTIM_Frequency = AHB2_Frequency * 16;
            break;
        case HRTIM_PRESCALERRATIO_MUL8:
            HRTIM_Frequency = AHB2_Frequency * 8;
            break;
        case HRTIM_PRESCALERRATIO_MUL4:
            HRTIM_Frequency = AHB2_Frequency * 4;
            break;
        case HRTIM_PRESCALERRATIO_MUL2:
            HRTIM_Frequency = AHB2_Frequency * 2;
            break;
        case HRTIM_PRESCALERRATIO_DIV1:
            HRTIM_Frequency = AHB2_Frequency;
            break;
        case HRTIM_PRESCALERRATIO_DIV2:
            HRTIM_Frequency = AHB2_Frequency / 2;
            break;
        case HRTIM_PRESCALERRATIO_DIV4:
            HRTIM_Frequency = AHB2_Frequency / 4;
            break;
        default:
            HRTIM_Frequency = 0;
    }
    frequency = HRTIM_Frequency / GetPeriod();
}
