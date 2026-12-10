#ifndef WHEEL_SPEED_PID_H // 防止重复包含轮速控制接口。
#define WHEEL_SPEED_PID_H // 声明本头文件已包含。
#include "zf_common_typedef.h" // 使用逐飞库的固定宽度整数类型。

typedef struct // 两个车轮各有一份控制状态。
{ // 开始定义单轮状态。
    float duty; // 保存当前占空比命令，满量程为10000。
    float error_1; // 保存上一拍的转速误差。
    float error_2; // 保存上上拍的转速误差。
    float rpm; // 保存轮速PID使用的本拍实测转速。
    uint64 no_pulse_ticks; // 记录连续无脉冲且处于有效驱动的时间。
} wheel_pid_state_t; // 单轮PID运行状态。


void wheel_pid_step(wheel_pid_state_t *wheel, float target, float target_step, float raw_rpm, float dt, uint32 duty_limit); // 更新一只轮子的转速估计与PWM命令。
#endif // 结束轮速控制接口声明。
