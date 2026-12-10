#include "encoder_test.h" // 引入编码器测试接口。
#include "zf_common_headfile.h" // 使用 GPIO 与逐飞串口配置。
#include "zf_common_debug.h" // 使用调试串口编号。
#include "IfxGpt12.h" // 读取左右轮硬件脉冲计数器。
#include "IfxStm.h" // 使用 STM0 进行按键消抖和定时采样。

#define ENCODER_TEST_BUTTON P11_2 // 根据主板丝印，S5 接在 P11.2。
#define ENCODER_TEST_DEBOUNCE_MS 30U // 要求 S5 电平稳定三十毫秒才确认按键。
#define ENCODER_TEST_SAMPLE_MS 100U // 每一百毫秒发送一次左右轮计数。
#define ENCODER_TEST_FIFO_SIZE 16U // 逐飞调试串口 ASCLIN 发送 FIFO 容量为十六字节。
#define ENCODER_TEST_LINE_SIZE 96U // 保存一行编码器 CSV 和起止标记。

static uint8 test_active; // 标记 S5 测试当前是否正在采样。
static uint8 test_button_raw; // 保存最近一次读到的 S5 原始按压状态。
static uint8 test_button_stable; // 保存经过消抖确认的 S5 状态。
static uint8 test_button_armed; // 只有稳定松开后才允许下一次按压触发。
static uint8 test_begin_pending; // 标记测试开始行是否等待发送。
static uint8 test_end_pending; // 标记测试结束行是否等待发送。
static uint64 test_button_since; // 记录 S5 最近一次电平变化的时刻。
static uint64 test_debounce_ticks; // 保存三十毫秒对应的 STM0 节拍数。
static uint64 test_sample_since; // 记录上次采样时刻。
static uint64 test_start_ticks; // 记录本次测试的起始时刻。
static uint16 test_left_previous; // 保存上次采样时的左轮硬件计数。
static uint16 test_right_previous; // 保存上次采样时的右轮硬件计数。
static uint32 test_left_total; // 累加本次测试期间左轮新增脉冲。
static uint32 test_right_total; // 累加本次测试期间右轮新增脉冲。
static char test_line[ENCODER_TEST_LINE_SIZE]; // 保存当前待分批发送的 ASCII 数据行。
static uint16 test_line_length; // 保存当前数据行的总字节数。
static uint16 test_line_offset; // 保存当前数据行已写入发送 FIFO 的字节数。

void encoder_test_init(void) // 初始化编码器测试按键和时间参数。
{ // 开始初始化测试模块。
    const uint64 now = IfxStm_get(&MODULE_STM0); // 读取 STM0 当前计数作为消抖起点。
    gpio_init(ENCODER_TEST_BUTTON, GPI, GPIO_HIGH, GPI_PULL_UP); // 将主板 S5（P11.2）配置为上拉输入。
    test_button_raw = (GPIO_LOW == gpio_get_level(ENCODER_TEST_BUTTON)); // 读取上电时 S5 是否正被按住。
    test_button_stable = test_button_raw; // 用上电电平初始化稳定状态，避免启动误触发。
    test_button_armed = (uint8)!test_button_raw; // 上电时已松开才允许按下触发。
    test_button_since = now; // 初始化按键电平变化时刻。
    test_debounce_ticks = (uint64)IfxStm_getFrequency(&MODULE_STM0) * ENCODER_TEST_DEBOUNCE_MS / 1000U; // 将消抖时长换算为 STM0 节拍。
    test_active = 0U; // 上电后不自动启动编码器测试。
    test_begin_pending = 0U; // 上电后没有待发开始标记。
    test_end_pending = 0U; // 上电后没有待发结束标记。
    test_line_length = 0U; // 清空待发送行长度。
    test_line_offset = 0U; // 清空待发送行位置。
} // 完成测试模块初始化。

static void encoder_test_prepare_line(uint64 now) // 准备下一行待发送文本。
{ // 依次准备开始标记、采样行或结束标记。
    if (test_begin_pending) // 开始测试后先发送 CSV 表头。
    { // 生成起始标记和列名。
        snprintf(test_line, sizeof(test_line), "ENCODER_TEST_BEGIN\r\nms,L_count,R_count,L_delta,R_delta\r\n"); // 说明单位与左右轮字段。
        test_begin_pending = 0U; // 清除已经安排发送的开始标记。
    } // 完成表头准备。
    else if (test_active && now - test_sample_since >= (uint64)IfxStm_getFrequency(&MODULE_STM0) * ENCODER_TEST_SAMPLE_MS / 1000U) // 到达一百毫秒采样周期时采集两路计数。
    { // 读取当前左右轮 16 位硬件计数。
        const uint16 left_now = IfxGpt12_T4_getTimerValue(&MODULE_GPT120); // 读取左轮 T4 计数器。
        const uint16 right_now = IfxGpt12_T6_getTimerValue(&MODULE_GPT120); // 读取右轮 T6 计数器。
        const uint16 left_delta = (uint16)(left_now - test_left_previous); // 用无符号差值兼容硬件计数器回绕。
        const uint16 right_delta = (uint16)(right_now - test_right_previous); // 用无符号差值兼容硬件计数器回绕。
        const uint32 elapsed_ms = (uint32)((now - test_start_ticks) * 1000U / IfxStm_getFrequency(&MODULE_STM0)); // 计算测试开始后的毫秒数。
        test_left_total += left_delta; // 累加本次左轮新增脉冲。
        test_right_total += right_delta; // 累加本次右轮新增脉冲。
        test_left_previous = left_now; // 保存左轮计数供下一周期求增量。
        test_right_previous = right_now; // 保存右轮计数供下一周期求增量。
        test_sample_since = now; // 记录本次采样时刻。
        snprintf(test_line, sizeof(test_line), "%lu,%lu,%lu,%u,%u\r\n", (unsigned long)elapsed_ms, (unsigned long)test_left_total, (unsigned long)test_right_total, (unsigned int)left_delta, (unsigned int)right_delta); // 输出累计计数和本周期增量。
    } // 完成单次计数采样。
    else if (test_end_pending) // 停止采样后发送结束标记。
    { // 生成测试结束行。
        snprintf(test_line, sizeof(test_line), "ENCODER_TEST_END\r\n"); // 让逐飞助手保存文件时能识别数据边界。
        test_end_pending = 0U; // 清除已经安排发送的结束标记。
    } // 完成结束标记准备。
    else // 当前没有新行可以发送。
    { // 清空长度表示没有待发送内容。
        test_line_length = 0U; // 标记发送缓冲区为空。
        test_line_offset = 0U; // 下次从新行起始位置写入。
        return; // 返回主循环继续执行其他工作。
    } // 结束无数据处理。
    test_line_length = (uint16)strlen(test_line); // 保存新行的实际字节长度。
    test_line_offset = 0U; // 从新行首字节开始发送。
} // 完成下一行准备。

static void encoder_test_uart_poll(uint64 now) // 每轮最多向调试串口 FIFO 填入十六字节。
{ // 开始非阻塞串口发送。
    Ifx_ASCLIN *uart = IfxAsclin_getAddress((IfxAsclin_Index)DEBUG_UART_INDEX); // 选择逐飞助手连接的调试串口。
    const uint8 filled = IfxAsclin_getTxFifoFillLevel(uart); // 查询硬件发送 FIFO 当前占用量。
    uint8 available; // 保存本轮 FIFO 可写入的剩余字节数。
    if (filled >= ENCODER_TEST_FIFO_SIZE) return; // FIFO 已满时立即让出主循环。
    if (test_line_offset >= test_line_length) encoder_test_prepare_line(now); // 当前行发完后准备表头、样本或结束标记。
    if (test_line_length == 0U) return; // 没有待发数据时不占用串口。
    available = (uint8)(ENCODER_TEST_FIFO_SIZE - filled); // 计算 FIFO 可立即接收的字节数。
    while (available && test_line_offset < test_line_length) // 仅填充 FIFO 当前空余位置。
    { // 逐字节提交给 ASCLIN 硬件发送。
        IfxAsclin_writeTxData(uart, (uint8)test_line[test_line_offset++]); // 写入一个待发送字符，不等待其实际发完。
        --available; // 扣除一个 FIFO 空位。
    } // 结束本轮有限量发送。
} // 完成本轮串口发送。

uint8 encoder_test_poll(uint8 can_start, uint8 tx_allowed) // 消抖 S5，等当前图像包入队后再发测试数据。
{ // 开始按键状态和数据发送轮询。
    const uint64 now = IfxStm_get(&MODULE_STM0); // 读取当前 STM0 节拍。
    const uint8 pressed = (GPIO_LOW == gpio_get_level(ENCODER_TEST_BUTTON)); // 读取低电平有效的 S5。
    uint8 toggled = 0U; // 标记本轮是否切换了测试状态。
    if (pressed != test_button_raw) // 检测 S5 原始电平变化。
    { // 重新开始按键消抖计时。
        test_button_raw = pressed; // 保存最新的原始按压状态。
        test_button_since = now; // 记录电平变化时刻。
    } // 完成原始状态更新。
    if (pressed != test_button_stable && now - test_button_since >= test_debounce_ticks) // 电平稳定三十毫秒后确认一次状态变化。
    { // 处理消抖后的按下或松开。
        test_button_stable = pressed; // 保存确认后的按键状态。
        if (!pressed) test_button_armed = 1U; // 稳定松开后允许下一次按压。
        else if (test_button_armed) // 只在已确认松开的前提下响应新按压。
        { // 消费这次按压，防止长按重复切换。
            test_button_armed = 0U; // 要等再次松开后才能触发。
            if (test_active) // 测试运行期间再次按 S5 停止发送。
            { // 结束当前测试。
                test_active = 0U; // 停止生成新的计数样本。
                test_end_pending = 1U; // 等待当前行发送完后补发结束标记。
                toggled = 1U; // 通知主循环切换按键交接状态。
            } // 完成停止处理。
            else if (can_start) // 停车且日志未占用串口时允许开始测试。
            { // 初始化本次测试的计数基准。
                test_left_previous = IfxGpt12_T4_getTimerValue(&MODULE_GPT120); // 记录左轮开始计数，忽略测试前脉冲。
                test_right_previous = IfxGpt12_T6_getTimerValue(&MODULE_GPT120); // 记录右轮开始计数，忽略测试前脉冲。
                test_left_total = 0U; // 本次测试的左轮累计脉冲从零开始。
                test_right_total = 0U; // 本次测试的右轮累计脉冲从零开始。
                test_start_ticks = now; // 记录测试时间零点。
                test_sample_since = now; // 从启动后等待一个采样周期。
                test_line_length = 0U; // 丢弃上一轮已经发送完的文本状态。
                test_line_offset = 0U; // 将下一行位置重置到起点。
                test_begin_pending = 1U; // 首先发送起始标记和列名。
                test_end_pending = 0U; // 清除上一轮可能残留的结束标记。
                test_active = 1U; // 开始连续采集并发送。
                toggled = 1U; // 通知主循环暂停其他串口业务。
            } // 完成测试启动处理。
        } // 完成一次消抖按压。
    } // 结束按键消抖检查。
    if (tx_allowed) encoder_test_uart_poll(now); // 图像包仍在写入 FIFO 时保留待发的测试数据。
    return toggled; // 返回测试是否刚开始或停止。
} // 完成按键与串口轮询。

uint8 encoder_test_is_active(void) // 查询测试是否仍在采集编码器。
{ // 返回当前采集状态。
    return test_active; // 活跃时主循环应暂停循迹按键处理。
} // 完成采集状态查询。

uint8 encoder_test_serial_busy(void) // 查询编码器测试是否正在采集或仍有待入队的文本。
{ // 只检查编码器模块自己的状态和行缓冲。
    return (uint8)(test_active || test_begin_pending || test_end_pending || test_line_offset < test_line_length); // 结束标记完整入队后即可交接串口。
} // 完成串口占用状态查询。
