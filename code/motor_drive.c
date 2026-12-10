
#include "motor_drive.h" // 引入本模块的对外接口。
#include "zf_common_headfile.h" // 引入逐飞PWM和GPIO驱动。

void motor_drive_init_forward(void)
{
    gpio_init(P21_5, GPO, 0, GPO_PUSH_PULL);
    gpio_init(P11_12, GPO, 0, GPO_PUSH_PULL);
    gpio_init(P11_11, GPO, 0, GPO_PUSH_PULL);
    gpio_init(P21_3, GPO, 0, GPO_PUSH_PULL);
    gpio_init(P21_4, GPO, 0, GPO_PUSH_PULL);
    pwm_init(ATOM2_CH5_P11_10, 17000, 0); // 左轮
    pwm_init(ATOM2_CH4_P11_9, 17000, 0); // 右轮
    gpio_set_level(P11_12, 1);
    gpio_set_level(P11_11, 0);
    gpio_set_level(P21_3, 1);
    gpio_set_level(P21_4, 0);
}

void motor_drive_enable(void)
{
    gpio_set_level(P21_5, 1);
}

void motor_drive_set_duty(uint32 left, uint32 right)
{
    pwm_set_duty(ATOM2_CH5_P11_10, left);
    pwm_set_duty(ATOM2_CH4_P11_9, right);
}

void motor_drive_stop(void)
{
    gpio_set_level(P21_5, 0);
    motor_drive_set_duty(0, 0);
}
