#ifndef SUPERCAP_COMPLEMENTARY_PWM_H
#define SUPERCAP_COMPLEMENTARY_PWM_H

#include <ostream>

#include "main.h"

/**
 * @brief   基于STM32 HRTIM外设的互补PWM类
 * @note    为实现中心对其,必须设置compare1为上升沿信号,compare3为下降沿信号,即:
 *          pOutputCfg.SetSource = HRTIM_OUTPUTRESET_TIMCMP1;
 *          pOutputCfg.ResetSource = HRTIM_OUTPUTRESET_TIMCMP3;
 *          使用TimerMaster进行多定时器同步,故会启动主定时器计数,请在CubeMX中合理配置主定时器来触发同步
 * */
class Complementary_PWM {
public:
    enum TimerIndex {
        TIMER_A = HRTIM_TIMERINDEX_TIMER_A,
        TIMER_B = HRTIM_TIMERINDEX_TIMER_B,
        TIMER_C = HRTIM_TIMERINDEX_TIMER_C,
        TIMER_D = HRTIM_TIMERINDEX_TIMER_D,
        TIMER_E = HRTIM_TIMERINDEX_TIMER_E,
        TIMER_F = HRTIM_TIMERINDEX_TIMER_F,
    };

    Complementary_PWM() = delete;

    explicit Complementary_PWM(HRTIM_HandleTypeDef *hhrtim, const TimerIndex timer_index) :
        hhrtim(hhrtim), timer_index(timer_index) {
        period = GetPeriod();                                                    // 获取PWM周期
        max_compare_value = period / 2 - 40;                                     // 最大比较值
        update_timer_output();                                                   // 根据timer_index获取HRTIM Timer Output
        update_frequency();                                                      // 获取PWM频率
        HAL_HRTIM_WaveformCountStart(hhrtim, timer_id() | HRTIM_TIMERID_MASTER); // 启动计数器
        SetDuty(0);                                                              // 初始化占空比
    }

    ~Complementary_PWM() {
        this->Stop();
        HAL_HRTIM_WaveformCountStop(hhrtim, timer_id()); // 关闭计数器
    };

    /**
     * @brief 启动PWM
     * */
    void Start() const;

    /**
     * @brief 停止PWM
     * */
    void Stop() const;

    /**
     * @return PWM频率,单位Hz
     * */
    [[nodiscard]] uint32_t GetFrequency() const;

    /**
     * @return PWM周期,或是说PWM分辨率
     * */
    [[nodiscard]] uint32_t GetPeriod() const;

    /**
     * @return 获取PWM占空比,范围[0,1]
     * */
    [[nodiscard]] float GetDuty() const;

    /**
     * @param duty 占空比,范围[0,1]
     * */
    void SetDuty(float duty) const;

private:
    /**
     * @brief 设置类内部变量timer_output
     * */
    void update_timer_output();

    /**
     * @brief 设置类内部变量frequency
     * */
    void update_frequency();

    /**
     * @brief 根据timer_index生成timer_id,傻逼HAL库,其他地方都用timer_index,启动计数器非要用timer_id
     * */
    [[nodiscard]] uint32_t timer_id() const;

    HRTIM_HandleTypeDef *hhrtim{};
    TimerIndex timer_index{};
    uint32_t period{};
    uint32_t timer_output{};      //HRTIM Timer Output
    uint32_t frequency{};         //PWM频率
    uint32_t max_compare_value{}; //最大比较值,当比较值触发快于主时钟频率时,会出现问题(见手册),故做此限制
};

#endif //SUPERCAP_COMPLEMENTARY_PWM_H
