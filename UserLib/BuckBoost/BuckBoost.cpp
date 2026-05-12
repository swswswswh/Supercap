#include "BuckBoost.h"
#include <algorithm>

void BuckBoost::init() {
    // 仅启动ADC,本来应该放进构造函数,但是貌似会出问题,只能这样了
    Isrc_Sensor.start();
    Ibus_Sensor.start();
    Ibat_Sensor.start();
    Vsrc_Sensor.start();
    Vbus_Sensor.start();
    Vbat_Sensor.start();
}

void BuckBoost::start() {
    if (alive) {
        is_working = true;
        SrcBridge.Start();
        BusBridge.Start();
    }
}

void BuckBoost::stop() {
    is_working = false;
    SrcBridge.Stop();
    BusBridge.Stop();
}

void BuckBoost::shutdown() {
    alive = false;
    is_working = false;
    SrcBridge.Stop();
    BusBridge.Stop();
}

void BuckBoost::calc() {
    /*1.更新ADC值*/
    Isrc = Isrc_Sensor.value();
    Ibus = Ibus_Sensor.value();
    Ibat = Ibat_Sensor.value();
    Ibat_raw = Ibat_Sensor.value_raw();  // 原始采样值（供校准任务构建校准表用）
    Vsrc = Vsrc_Sensor.value();
    Vbus = Vbus_Sensor.value();
    Vbat = Vbat_Sensor.value();
    leave_capacity =
        std::clamp((Vsrc * Vsrc - UVP_Src * UVP_Src) / (OVP_Src * OVP_Src - UVP_Src * UVP_Src) * 100, 0.0f, 100.0f);

    /*2.PID计算*/
    CurrentPID.SetTarget(target_Ibus);
    //设置积分限幅,让PID输出(gain)至少不会超过极限值
    CurrentPID.SetLimit(-0.5f / CurrentPID.ki, (OVP_Bus / UVP_Src - 1) / CurrentPID.ki,NAN,NAN);
    gain = pid_gain = CurrentPID.calc(Ibat) + 1; //1为基准值,特别注意,这里使用的是Ibat,因为需要控制Ibat为定值

    /*3.各种保护*/
    if (OVP_Src_flag) {
        if (Vsrc < OVP_Src - 0.25 || Vsrc > OVP_Src + 0.25) OVP_Src_flag = false; // 0.25V的死区
        if (pid_gain > Vbus / (OVP_Src - 0.25)) OVP_Src_flag = false;
    } else {
        OVP_Src_flag = Vsrc > OVP_Src && OVP_Src != 0 && pid_gain < Vbus / OVP_Src; // 小心除以0时的NaN
        if (OVP_Src_flag) OVP_Src_gain = Vbus / OVP_Src;
    }
    UVP_Src_flag = Vsrc < UVP_Src && UVP_Src != 0 && pid_gain > Vbus / UVP_Src; // 小心除以0时的NaN
    OVP_Bus_flag = Vbus > OVP_Bus && Vsrc != 0 && pid_gain > OVP_Bus / Vsrc;    // 小心除以0时的NaN
    UVP_Bus_flag = Vbus < UVP_Bus && Vsrc != 0 && pid_gain < UVP_Bus / Vsrc;    // 小心除以0时的NaN
    if (UVP_Src_flag) UVP_Src_gain = Vbus / UVP_Src;
    if (OVP_Bus_flag) OVP_Bus_gain = OVP_Bus / Vsrc;
    if (UVP_Bus_flag) UVP_Bus_gain = UVP_Bus / Vsrc;

    // TODO: 过流保护
    // if ((OCP_Src_flag = Isrc > OCP_Src));
    // if ((OCP_Bus_flag = Ibus > OCP_Bus));

    if (OVP_Src_flag) gain = std::max(gain, OVP_Src_gain);
    if (UVP_Src_flag) gain = std::min(gain, UVP_Src_gain);
    if (OVP_Bus_flag) gain = std::min(gain, OVP_Bus_gain);
    if (UVP_Bus_flag) gain = std::max(gain, UVP_Bus_gain);
    // 根据XXP限幅后的gain值跟新积分限幅
    if (OVP_Src_flag || UVP_Src_flag || OVP_Bus_flag || UVP_Bus_flag || OCP_Src_flag || OCP_Bus_flag) {
        // TODO:这里应该写成让PID不再继续积分了,而不是直接限制在某一个值,否则会造成异常跳动
        CurrentPID.set_sum_error((gain - 1) / CurrentPID.ki);
    }
    gain = gain_filter(gain);

    // gain = std::clamp(gain, 0.2f, 15.0f); // 极限限幅
    /*3.设置增益*/
    SetGain(gain);
}

/*设置增益,理论上=Vbus/Vsrc*/
void BuckBoost::SetGain(const float gain) const {
    if (gain < 0) return;
    if (gain >= 1.0f) {
        BusBridge.SetDuty(pwm_max_duty / gain);
        SrcBridge.SetDuty(pwm_max_duty);
    } else {
        BusBridge.SetDuty(pwm_max_duty);
        SrcBridge.SetDuty(pwm_max_duty * gain);
    }
}
