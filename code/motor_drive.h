
#ifndef MOTOR_DRIVE_H // 防止重复包含电机驱动接口。
#define MOTOR_DRIVE_H // 声明本头文件已包含。
#include "zf_common_typedef.h" // 使用逐飞库的占空比参数类型。
void motor_drive_init_forward(void); // 配置V10.1两路PWM和已验证的前进方向。
void motor_drive_enable(void); // 拉高STBY以使能驱动板。
void motor_drive_set_duty(uint32 left, uint32 right); // 写入左右电机的PWM占空比命令，满量程为10000。
void motor_drive_stop(void); // 禁用驱动板并将两路PWM清零。
#endif // 结束电机驱动接口声明。
