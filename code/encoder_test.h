#ifndef ENCODER_TEST_H // 防止重复包含编码器测试接口。
#define ENCODER_TEST_H // 标记编码器测试接口已包含。

#include "zf_common_typedef.h" // 使用逐飞库的定宽整数类型。

void encoder_test_init(void); // 初始化 S5 按键与编码器测试状态。
uint8 encoder_test_poll(uint8 can_start, uint8 tx_allowed); // 消抖 S5 并在允许时发送数据，返回测试状态是否切换。
uint8 encoder_test_is_active(void); // 查询编码器测试是否正在采集。
uint8 encoder_test_serial_busy(void); // 查询测试是否正在采集或仍有数据待提交给 FIFO。

#endif // 结束头文件防重包含。
