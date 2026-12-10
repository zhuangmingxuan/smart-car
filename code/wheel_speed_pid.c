#include "wheel_speed_pid.h" // 引入轮速PID模块接口。

#define WHEEL_PID_KP 7.5f // 采用右轮台架的比例系数。
#define WHEEL_PID_KI 120.0f // 采用右轮台架的积分系数，乘以实际采样秒数。
#define WHEEL_PID_KD 0.4f // 采用右轮台架的离散微分系数。
#define WHEEL_PWM_PER_RPM 12.5f // 每100RPM提供1250个PWM刻度，即12.5%。

void wheel_pid_step(
        wheel_pid_state_t *wheel,
        float target,
        float target_step,
        float raw_rpm,
        float dt,
        uint32 duty_limit)
{ // 开始本轮控制计算。
    float error = 0.0f; // 保存设定转速与实测转速的差。
    float delta = 0.0f; // 保存本轮需要增加或减少的PWM。
    wheel->rpm = raw_rpm; // 沿用台架做法，用本拍的原始实测转速。
    error = target - wheel->rpm; // 计算本拍目标转速误差。
    delta = WHEEL_PID_KP * (error - wheel->error_1) + (WHEEL_PID_KI * dt) * error; // 计算增量式P项与按实际周期修正的I项。
    delta += WHEEL_PID_KD * (error - 2.0f * wheel->error_1 + wheel->error_2); // 按台架公式计算离散D项。
    delta += WHEEL_PWM_PER_RPM * target_step; // 补上目标转速变化对应的基础PWM差值。
    wheel->error_2 = wheel->error_1;
    wheel->error_1 = error;
    wheel->duty += delta;
    if(wheel->duty > (float)duty_limit)
    {
        wheel->duty = (float)duty_limit;
    }
    if(wheel->duty < 0.0f)
    {
        wheel->duty = 0.0f;
    }
}
