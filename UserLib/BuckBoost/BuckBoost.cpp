#include "BuckBoost.h"

void BuckBoost::Start() {
    IinSensor.start();
    IoutSensor.start();
    VinSensor.start();
    VoutSensor.start();
    InputBridge.Start();
    OutputBridge.Start();
}

void BuckBoost::Stop() const {
    IinSensor.stop();
    IoutSensor.stop();
    VinSensor.stop();
    VoutSensor.stop();
    InputBridge.Stop();
    OutputBridge.Stop();
}

void BuckBoost::Calc() {
    /*1.更新ADC值*/
    Iin  = IinSensor.value();
    Iout = IoutSensor.value();
    Vin  = VinSensor.value();
    Vout = VoutSensor.value();
    /*2.PID计算*/
    // VoltagePID.SetTarget(target_output_voltage);
    // gain1 = VoltagePID.clac(Vout) + target_output_voltage / Vin;
    // /*3.做出相应(调整增益)*/
    // if (Vin > OVP && gain1 < Vout / OVP) // 输入过压保护
    // {
    //     gain1 = Vout / OVP;
    //     VoltagePID.set_sum_error(gain1 / VoltagePID.ki);
    // }
    // if (Vin < UVP && gain1 > Vout / UVP) // 输入欠压保护
    // {
    //     gain1 = Vout / UVP;
    //     VoltagePID.set_sum_error(gain1 / VoltagePID.ki);
    // }
    // if (Vout > OVP && gain1 > OVP / Vin) // 输出过压保护
    // {
    //     gain1 = OVP / Vin;
    //     VoltagePID.set_sum_error(gain1 / VoltagePID.ki);
    // }
    // //底线,无论什么工况都不应该超过这个范围
    // if (gain1 > 10) gain1 = 10;
    // if (gain1 < 0.1) gain1 = 0.1;

    CurrentPID.SetTarget(target_output_current);
    CurrentPID.SetLimit((OVP_IN / Vin - 1) / CurrentPID.ki, -0.9f / CurrentPID.ki,NAN,NAN);

    gain2 = CurrentPID.clac(Iout) + 1;
    if (Vin > OVP_IN && gain2 < Vout / OVP_IN) { // 输入过压保护
        gain2 = Vout / OVP_IN;
        CurrentPID.set_sum_error((gain2 - 1) / CurrentPID.ki);
    }
    if (Vin < UVP_IN && gain2 > Vout / UVP_IN) { // 输入欠压保护
        gain2 = Vout / UVP_IN;
        CurrentPID.set_sum_error((gain2 - 1) / CurrentPID.ki);
    }
    if (Vout > OVP_OUT && gain2 > OVP_OUT / Vin) { // 输出过压保护
        gain2 = OVP_OUT / Vin;
        CurrentPID.set_sum_error((gain2 - 1) / CurrentPID.ki);
    }
    if (Vout < UVP_OUT && gain2 < UVP_OUT / Vin) { // 输出欠压保护,然而基本用不到吧
        gain2 = UVP_OUT / Vin;
        CurrentPID.set_sum_error((gain2 - 1) / CurrentPID.ki);
    }

    // gain = gain1 < gain2 ? gain1 : gain2;
    gain = gain2;
    SetGain(gain);
}

void BuckBoost::SetGain(const float gain) const {
    if (gain < 0) return;
    if (gain >= 1.0f) {
        OutputBridge.SetDuty(pwm_max_duty / gain);
        InputBridge.SetDuty(pwm_max_duty);
    } else {
        OutputBridge.SetDuty(pwm_max_duty);
        InputBridge.SetDuty(pwm_max_duty * gain);
    }
}
