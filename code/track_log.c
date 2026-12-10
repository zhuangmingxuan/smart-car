#include "track_log.h" // 引入日志记录与导出接口。
#include "zf_driver_uart.h" // 声明 UART_0 和 uart_write_string，供日志导出使用。
#include "zf_common_debug.h" // 复用逐飞调试串口的收发接口。

#define LOG_CAPACITY 1000U // 10 毫秒一拍时保留最近约 10 秒（实测 Car.map 中 dsram1 剩余 33.7 KB，增加 500 条占 28 KB 留足余量）。
#define LOG_TEXT_CAPACITY 384U // 一行日志文本和结束符的缓冲长度。
#define LOG_UART_FIFO_SIZE 16U // ASCLIN 调试串口硬件发送 FIFO 的字节数。

static const char log_columns[] = "ms,frame_age_ms,E_px,F_x10,steer_x10,bend_px,now,ahead,L_target_x10,R_target_x10,L_rpm_x10,R_rpm_x10,L_pwm,R_pwm,L_pulses,R_pulses,ring_turn_pulses,ring_raw,ring_phase,path_raw,target_source,cross_raw,ring_E,target_valid,ring_age_ms,event,normal,inner_normal,normal_E\r\n"; // 保持原17列顺序，后面追加路径仲裁和停车事件诊断。

#pragma section all "cpu1_dsram" // 将环形表放在空间较充足的 CPU1 数据 RAM。
static track_log_sample_t log_samples[LOG_CAPACITY]; // CPU0 写入并在停车时按时间顺序读取。
#pragma section all restore // 恢复后续变量和函数的默认段。

static uint16 log_next; // 指向下一条要写入的槽位。
static uint16 log_count; // 记录当前仍保留的样本数。
static const char *log_stop_reason; // 记录本趟真正停车时的状态文字。
static uint32 log_stop_ms; // 记录本趟停车距发车的时间。
static uint8 log_command_match; // 允许 LOG 命令拆成多次串口收包。
static uint32 log_total; // 记录从本趟发车起累积的样本数。
static uint32 live_next_sample; // 记录下一个要发送的样本序号。
static uint32 live_dropped; // 统计实时发送追不上、又已被覆盖的样本。
static uint8 live_begin_pending; // 发车后先发送起始标记与列名。
static uint8 live_end_pending; // 停车后补发停机信息。
static char live_line[LOG_TEXT_CAPACITY]; // 保存正在分批送入硬件 FIFO 的一行。
static char live_previous_end[LOG_TEXT_CAPACITY]; // 若快速重新发车，保留上一趟待发的停车行。
static uint16 live_line_length; // 保存这一行的总字节数。
static uint16 live_line_offset; // 保存其中已送入硬件 FIFO 的字节数。

static void track_log_format_live_end(char *line, uint32 dropped) // 汇总一趟实时日志。
{ // 该记录也用于下一趟发车时结束尚未发完的旧日志。
    snprintf(line, LOG_TEXT_CAPACITY, "CAR_LOG_END,stop_ms=%lu,samples=%lu,dropped=%lu,%s\r\n", // 输出停机时间与原因。
             (unsigned long)log_stop_ms, (unsigned long)(log_total - dropped), (unsigned long)dropped, log_stop_reason); // 汇总已安排发送和丢失的行数。
} // 完成实时日志末行。

void track_log_begin(void) // 发车时开始记录新一趟。
{ // 重置索引即可清空上一趟的逻辑记录。
    if (live_end_pending && !live_begin_pending) // 上一趟已经开始输出时，留下对应的结束标记。
        track_log_format_live_end(live_previous_end, live_dropped + (log_total - live_next_sample)); // 把尚未安排发送的旧样本计为丢行。
    log_next = 0U; // 从环形表首槽开始。
    log_count = 0U; // 新一趟尚无轮速样本。
    log_stop_reason = 0; // 有实际停车事件后再允许导出。
    log_command_match = 0U; // 丢弃上一次收包留下的命令前缀。
    log_total = 0U; // 从第一拍开始编号。
    live_next_sample = 0U; // 新一趟从样本零开始实时发送。
    live_dropped = 0U; // 重新统计本趟丢失的实时样本。
    live_begin_pending = 1U; // 通知主循环发送新一趟的起始标记。
    live_end_pending = 0U; // 新一趟启动时还没有停车事件。
} // 完成日志初始化。

void track_log_add(const track_log_sample_t *sample) // 把运行数据写入环形表。
{ // 这一段只访问内存。
    log_samples[log_next] = *sample; // 保存同一次轮速控制更新的数据。
    if (++log_next == LOG_CAPACITY) log_next = 0U; // 写到末尾后从头覆盖最旧数据。
    if (log_count < LOG_CAPACITY) ++log_count; // 缓冲满后继续保留固定数量。
    ++log_total; // 供实时发送判断有多少样本已经就绪。
} // 完成单拍记录。

void track_log_end(uint32 time_ms, const char *reason) // 保存本趟的停车事件。
{ // 记录串口导出所需的末尾信息。
    log_stop_ms = time_ms; // 保存实际停车毫秒数。
    log_stop_reason = reason; // 保存控制模块的静态停机文字。
    live_end_pending = 1U; // 已记录的样本发完后发送本趟停车原因。
} // 结束本趟记录。

static void track_log_format_sample(char *line, const track_log_sample_t *sample) // 生成实时与补导出共用的 CSV 行。
{ // 各字段经过显式类型转换，匹配格式参数。
    snprintf(line, LOG_TEXT_CAPACITY, "%lu,%u,%d,%d,%d,%d,%u,%u,%u,%u,%lu,%lu,%u,%u,%u,%u,%ld,%u,%u,%u,%u,%u,%d,%u,%u,%u,%u,%u,%d\r\n", // 按 CSV 格式输出整数。
             (unsigned long)sample->time_ms, (unsigned int)sample->frame_age_ms, // 写时间和图像时效。
             (int)sample->error_px, (int)sample->filtered_x10, (int)sample->steer_x10, (int)sample->bend_px, // 写视觉和差速量。
             (unsigned int)sample->road_now, (unsigned int)sample->road_ahead, // 写近处和前方路段。
             (unsigned int)sample->left_target_x10, (unsigned int)sample->right_target_x10, // 写左右轮目标。
             (unsigned long)sample->left_rpm_x10, (unsigned long)sample->right_rpm_x10, // 写左右轮滤波实测转速。
             (unsigned int)sample->left_duty, (unsigned int)sample->right_duty, // 写左右轮实际输出。
             (unsigned int)sample->left_pulses, (unsigned int)sample->right_pulses, // 写本拍的编码器增量。
             (long)sample->ring_turn_pulses,
             (unsigned int)sample->ring_raw, (unsigned int)sample->ring_phase,
             (unsigned int)sample->path_raw, (unsigned int)sample->target_source,
             (unsigned int)sample->cross_raw, (int)sample->ring_error,
             (unsigned int)sample->target_valid, (unsigned int)sample->ring_age_ms, (unsigned int)sample->event,
             (unsigned int)sample->normal_ok, (unsigned int)sample->inner_normal_ok, (int)sample->normal_error_px); // 写入环岛路径有效性、更新时距和停车事件。
} // 完成单行格式化。

uint8 track_log_poll_live(void) // 利用调试串口已初始化的 ASCLIN FIFO 做分批发送。
{ // 当前函数与抓拍及补导出都在 CPU0 主循环执行。
    Ifx_ASCLIN *uart = IfxAsclin_getAddress((IfxAsclin_Index)DEBUG_UART_INDEX); // 选择调试串口对应的硬件。
    const uint8 filled = IfxAsclin_getTxFifoFillLevel(uart); // 查看硬件还剩多少发送字节。
    uint8 available; // 记录本次可以立即写入的字节数。
    if (filled >= LOG_UART_FIFO_SIZE) return 1U; // FIFO 满了就让主循环先做别的事。
    if (live_line_offset == live_line_length) // 上一行已放进 FIFO，准备后续一行。
    { // 每次轮询最多组织一行文本。
        if (live_previous_end[0]) // 快速重启时先闭合上一趟日志。
        { // 当前未传完的一行已经全部进入 FIFO。
            strcpy(live_line, live_previous_end); // 在新表头之前输出上一次的停车行。
            live_previous_end[0] = '\0'; // 停车行已转入串口缓冲。
        } // 完成上一趟日志的收尾。
        else if (live_begin_pending) // 发车时先输出 CSV 表头。
        { // 用同一个缓冲保存开头和列名。
            snprintf(live_line, sizeof(live_line), "CAR_LOG_BEGIN\r\n%s", log_columns); // 标记新一趟运行。
            live_begin_pending = 0U; // 本趟表头只发送一次。
        } // 结束表头准备。
        else if (live_next_sample < log_total) // 有一条控制周期样本可发。
        { // 追到仍保留的最早样本。
            const uint32 oldest = log_total - log_count; // 滚动缓冲最早的样本序号。
            if (live_next_sample < oldest) // 极端延迟下，较早记录可能已经被覆盖。
            { // 记录缺行数量，后续在停车行报告。
                live_dropped += oldest - live_next_sample; // 累加被覆盖且尚未发出的样本。
                live_next_sample = oldest; // 从当前最早仍能读取的样本继续。
            } // 完成追赶。
            track_log_format_sample(live_line, &log_samples[live_next_sample % LOG_CAPACITY]); // 格式化一条已经采集的样本。
            ++live_next_sample; // 下一次格式化下一条。
        } // 结束单条数据准备。
        else if (live_end_pending) // 正常停车或保护停车后补齐末行。
        { // 同时给出采样量和实时丢行数。
            track_log_format_live_end(live_line, live_dropped); // 汇总本趟完整输出。
            live_end_pending = 0U; // 末行只发送一次。
        } // 结束末行准备。
        else return filled != 0U; // 等硬件 FIFO 排空后才允许同步发送抓拍和补导出。
        live_line_offset = 0U; // 从新一行的首字符开始写入。
        live_line_length = (uint16)strlen(live_line); // 保存本行实际字节数。
    } // 结束行内容准备。
    available = (uint8)(LOG_UART_FIFO_SIZE - filled); // 只使用当前已确认的空余位置。
    while (available && live_line_offset < live_line_length) // 该循环至多写入十六字节。
    { // 直接写数据寄存器，发送由硬件完成。
        IfxAsclin_writeTxData(uart, (uint8)live_line[live_line_offset++]); // 无需等待串口把该字节发完。
        --available; // 消费一个空余位置。
    } // 停在 FIFO 空间用完或本行写完的位置。
    return 1U; // 本轮已经使用调试串口。
} // 返回主循环继续取帧和控车。

static void track_log_export(void) // 在电机停止后输出完整 CSV 文本。
{ // 样本的时间戳保留原值，覆盖前段后也能看出采样间隔。
    char line[LOG_TEXT_CAPACITY]; // 容纳一整行 ASCII CSV。
    uint16 index = log_count == LOG_CAPACITY ? log_next : 0U; // 写满时下一写入槽也就是最旧槽。
    uint16 i; // 记录本趟导出的样本数。
    if (!log_stop_reason) // 还没有一趟已经结束的运行。
    { // 给串口助手返回明确状态。
        uart_write_string(DEBUG_UART_INDEX, "NO COMPLETED RUN\r\n"); // 等小车实际发车并停车后再请求。
        return; // 返回停车主循环。
    } // 结束空日志处理。
    uart_write_string(DEBUG_UART_INDEX, "CAR_LOG_BEGIN\r\n"); // 标记一次导出的起始。
    uart_write_string(DEBUG_UART_INDEX, log_columns); // 按固定顺序说明字段。
    for (i = 0U; i < log_count; ++i) // 从最早保留的样本输出到最近一拍。
    { // 重用固定长度的文本缓冲。
        track_log_format_sample(line, &log_samples[index]); // 复用实时发送的 CSV 字段顺序。
        uart_write_string(DEBUG_UART_INDEX, line); // 发送已经格式化的一行。
        if (++index == LOG_CAPACITY) index = 0U; // 回到表首继续按时间读取。
    } // 完成所有样本的发送。
    snprintf(line, sizeof(line), "CAR_LOG_END,stop_ms=%lu,samples=%u,%s\r\n", // 给出停车时刻、行数和原因。
             (unsigned long)log_stop_ms, (unsigned int)log_count, log_stop_reason); // 将停车原因附在最后一行。
    uart_write_string(DEBUG_UART_INDEX, line); // 发出结束标记供保存时核对。
} // 返回停车主循环，保留数据以便重复导出。

uint8 track_log_poll_export(void) // 接收逐飞串口助手发来的文本命令。
{ // 调用方已确认电机停止且 S4 松开。
    static const char command[] = "LOG"; // 支持直接发送三个字符。
    uint8 data[16]; // 每轮只读取一小段已有的串口输入。
    const uint32 size = debug_read_ring_buffer(data, sizeof(data)); // 读取中断已接收的字节。
    uint32 i; // 遍历本次收到的字节。
    for (i = 0U; i < size; ++i) // 保存匹配进度以接收跨轮到达的命令。
    { // 识别连续的三个大写字母。
        if (data[i] == (uint8)command[log_command_match]) ++log_command_match; // 命令匹配前进一位。
        else log_command_match = data[i] == (uint8)command[0] ? 1U : 0U; // 从可能的新命令首字母重试。
        if (log_command_match == sizeof(command) - 1U) // 收齐 LOG 后立即返回日志。
        { // 开始本次停车导出。
            log_command_match = 0U; // 下次请求从头匹配。
            track_log_export(); // 同步发送已经锁定的停车数据。
            return 1U; // 通知主循环处理发送期间的按键。
        } // 结束一次请求处理。
    } // 继续等待剩余字节。
    return 0U; // 本轮尚未触发导出。
} // 结束串口日志轮询。
