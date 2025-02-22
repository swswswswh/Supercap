#include "BuckBoost.h"

void BuckBoost::Start() {
    Isrc_Sensor.start();
    Ibus_Sensor.start();
    Vsrc_Sensor.start();
    Vbus_Sensor.start();
    SrcBridge.Start();
    BusBridge.Start();
}

void BuckBoost::Stop() const {
    Isrc_Sensor.stop();
    Ibus_Sensor.stop();
    Vsrc_Sensor.stop();
    Vbus_Sensor.stop();
    SrcBridge.Stop();
    BusBridge.Stop();
}

void BuckBoost::Calc() {
    /*1.更新ADC值*/
    Isrc = Isrc_Sensor.value();
    Ibus = Ibus_Sensor.value();
    Vsrc = Vsrc_Sensor.value();
    Vbus = Vbus_Sensor.value();
    /*2.PID计算*/
    CurrentPID.SetTarget(target_Ibus);
    //设置积分限幅,让PID输出(gain)至少不会超过极限值
    CurrentPID.SetLimit(-0.9f / CurrentPID.ki, (OVP_Src / Vsrc - 1) / CurrentPID.ki,NAN,NAN);

    gain = CurrentPID.clac(Ibus) + 1; //1为基准值
    if (Vsrc > OVP_Src && gain < Vbus / OVP_Src) {
        // 输入过压保护
        gain = Vbus / OVP_Src;
        CurrentPID.set_sum_error((gain - 1) / CurrentPID.ki);
    }
    if (Vsrc < UVP_Src && gain > Vbus / UVP_Src) {
        // 输入欠压保护
        gain = Vbus / UVP_Src;
        CurrentPID.set_sum_error((gain - 1) / CurrentPID.ki);
    }
    if (Vbus > OVP_Bus && gain > OVP_Bus / Vsrc) {
        // 输出过压保护
        gain = OVP_Bus / Vsrc;
        CurrentPID.set_sum_error((gain - 1) / CurrentPID.ki);
    }
    if (Vbus < UVP_Bus && gain < UVP_Bus / Vsrc) {
        // 输出欠压保护,然而基本用不到吧
        gain = UVP_Bus / Vsrc;
        CurrentPID.set_sum_error((gain - 1) / CurrentPID.ki);
    }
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
