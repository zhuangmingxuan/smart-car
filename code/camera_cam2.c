#include "camera_cam2.h" // 引入本模块对外接口。
#include "zf_common_headfile.h" // 引入CAM2驱动、DMA及GPIO接口。
#include "IfxStm.h" // 使用 STM0 计时，确认按键电平已稳定。

#define SNAPSHOT_DEBOUNCE_MS 30U // S3 按下和松开均需稳定 30 毫秒。
#define CAMERA_STREAM_TX_FIFO_SIZE 16U // 每轮最多使用 ASCLIN 的 16 字节发送 FIFO。

static seekfree_assistant_camera_struct snapshot_packet; // 保存逐飞图传帧头及原图缓冲区地址。
static seekfree_assistant_camera_struct stream_packet; // 保存原始灰度图的逐飞协议帧头。
#pragma section all "cpu1_dsram" // 把传输副本放在 CPU1 数据 RAM。
static uint8 stream_image[MT9V03X_2_IMAGE_SIZE]; // 独立保存待发的 188×120 原图，取新帧时不会覆盖它。
#pragma section all restore // 恢复后续变量的默认段。
static uint64 snapshot_debounce_ticks; // 缓存 30 毫秒对应的 STM0 节拍数。
static uint64 snapshot_button_since; // 记录 S3 电平最近变化的时间。
static uint8 snapshot_button_pressed = 1U; // 上电后先等待 S3 稳定松开。
static uint8 snapshot_armed; // S3 稳定松开后允许下一次拍照。
static uint8 snapshot_requested; // 保存已消抖且等待新帧的拍照请求。
static uint8 stream_sending; // 标记一帧实时图像是否仍在分批送入串口。
static uint16 stream_header_offset; // 记录逐飞帧头已送入串口 FIFO 的字节数。
static uint16 stream_image_offset; // 记录本帧灰度像素已送入串口 FIFO 的字节数。

#pragma section all "cpu0_dsram" // 沿用原CAM2同步计数的CPU0内存位置。
volatile uint32 camera2_vsync_irq_count = 0; // 保存CAM2场同步中断次数。
#pragma section all restore // 恢复后续函数的默认段。

uint8 camera_cam2_init(void)
{
    return mt9v03x_double_init(mt9v03x_2); // 调用逐飞双摄驱动初始化摄像头2。
}

uint8 camera_cam2_try_copy(uint8 *snapshot) // 只在 DMA 未跨入下一帧的窗口复制图像。
{ // 开始复制一帧。
    uint32 before = camera2_vsync_irq_count; // 记录复制前的同步边沿计数。
    uint32 dma_before; // 保存复制前的 DMA 剩余计数。
    uint32 i; // 遍历整幅灰度图。
    const volatile uint8 *pixels = mt9v03x_image_2[0]; // 每次重新读取 DMA 更新的图像缓冲。
    if (!mt9v03x_finish_flag_2 || gpio_get_level(P10_3)) return 0; // 只在 CAM2 的 VSYNC 低电平且有完整帧时开始复制。
    mt9v03x_finish_flag_2 = 0; // 消费本次帧完成通知。
    dma_before = IfxDma_getChannelTransferCount(&MODULE_DMA, MT9V03X_2_DMA_CH); // 记录当前传输位置。
    for (i = 0; i < MT9V03X_2_IMAGE_SIZE; i++) snapshot[i] = pixels[i]; // 复制 188×120 原始图像。
    return before == camera2_vsync_irq_count && dma_before == IfxDma_getChannelTransferCount(&MODULE_DMA, MT9V03X_2_DMA_CH); // 丢弃复制期间观察到 DMA 活动或 VSYNC 跳变的帧。
} // 完成帧复制。

void camera_cam2_snapshot_init(uint8 *snapshot) // 调试串口初始化后配置逐飞助手的抓拍通道。
{ // 开始初始化图传。
    seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_DEBUG_UART); // 复用已初始化的调试串口。
    seekfree_assistant_camera_config(&snapshot_packet, SEEKFREE_ASSISTANT_CAMERA_TYPE_MT9V03X, // 使用逐飞灰度图协议。
        MT9V03X_2_W, MT9V03X_2_H, snapshot); // 绑定 188×120 的独立快照缓冲区。
    snapshot_debounce_ticks = (uint64)IfxStm_getFrequency(&MODULE_STM0) * SNAPSHOT_DEBOUNCE_MS / 1000U; // 把消抖时长换算为节拍。
} // 完成图传初始化。

void camera_cam2_stream_init(void) // 配置逐飞助手连续接收原始灰度图。
{ // 开始配置实时图传。
    seekfree_assistant_camera_config(&stream_packet, SEEKFREE_ASSISTANT_CAMERA_TYPE_MT9V03X, MT9V03X_2_W, MT9V03X_2_H, stream_image); // 帧头使用 CAM2 原始宽高。
    stream_sending = 0U; // 上电时没有待发送的实时帧。
    stream_header_offset = 0U; // 清空帧头发送位置。
    stream_image_offset = 0U; // 清空图像发送位置。
} // 完成实时图传初始化。

void camera_cam2_poll_stream(uint8 stream_enabled, uint8 frame_ready, const uint8 *image) // 分批发送原图并及时返回主循环。
{ // 开始推进实时图像发送。
    uint8 filled; // 保存当前硬件发送 FIFO 的占用字节数。
    uint8 available; // 保存当前硬件发送 FIFO 可用的字节数。
    const uint8 *header; // 指向逐飞助手协议帧头。
    Ifx_ASCLIN *uart; // 指向逐飞调试 UART 对应的 ASCLIN 外设。
    if (!stream_sending) // 只在上一帧已排入 FIFO 后准备下一帧。
    { // 有新帧且串口可用时才开始新的图像包。
        if (!stream_enabled || !frame_ready) return; // 文本发送期间或没有完整新图时等待下一轮。
        memcpy(stream_image, image, sizeof(stream_image)); // 按原始顺序复制全部灰度像素。
        stream_header_offset = 0U; // 从逐飞协议帧头首字节开始发送。
        stream_image_offset = 0U; // 从预览图像首像素开始发送。
        stream_sending = 1U; // 标记当前预览帧进入发送状态。
    } // 完成新预览帧的准备。
    uart = IfxAsclin_getAddress((IfxAsclin_Index)DEBUG_UART_INDEX); // 选择逐飞助手连接的调试串口。
    filled = (uint8)IfxAsclin_getTxFifoFillLevel(uart); // 查询发送 FIFO 当前占用量。
    if (filled >= CAMERA_STREAM_TX_FIFO_SIZE) return; // FIFO 已满时让主循环继续处理控制任务。
    available = (uint8)(CAMERA_STREAM_TX_FIFO_SIZE - filled); // 计算本轮可安全写入的字节数。
    header = (const uint8 *)&stream_packet.config; // 取得逐飞协议头的连续字节地址。
    while (available && stream_header_offset < sizeof(stream_packet.config)) // 先把 12 字节图像帧头送入 FIFO。
    { // 开始填充协议帧头。
        IfxAsclin_writeTxData(uart, header[stream_header_offset++]); // 写一个帧头字节，由硬件继续发送。
        --available; // 递减本轮可用 FIFO 空间。
    } // 完成当前可写的帧头部分。
    while (available && stream_header_offset == sizeof(stream_packet.config) && stream_image_offset < sizeof(stream_image)) // 帧头完成后继续发送像素。
    { // 开始填充灰度图像数据。
        IfxAsclin_writeTxData(uart, stream_image[stream_image_offset++]); // 写一个像素字节，由硬件继续发送。
        --available; // 递减本轮可用 FIFO 空间。
    } // 完成当前可写的图像部分。
    if (stream_header_offset == sizeof(stream_packet.config) && stream_image_offset == sizeof(stream_image)) stream_sending = 0U; // 所有帧数据入 FIFO 后才允许复用预览缓冲。
} // 完成本轮非阻塞图像发送。

uint8 camera_cam2_stream_tx_busy(void) // 查询是否还需要向 FIFO 写入当前图像包。
{ // 用图像包自身的发送进度判断串口归属。
    return stream_sending; // 完整图像包入队后，其他消息可按 FIFO 顺序接在其后。
} // 返回图传忙状态。

uint8 camera_cam2_poll_snapshot(uint8 capture_allowed, uint8 frame_ready) // 轮询 S3，返回本轮是否已完成发送。
{ // 开始处理一次抓拍轮询。
    uint64 now; // 记录本轮按键读取时刻。
    uint8 pressed; // 保存 S3 当前按压状态。
    if (!capture_allowed) // 运行或操作 S4 时撤销抓拍请求。
    { // 重置抓拍的按键状态。
        snapshot_button_pressed = 1U; // 下次停车后重新确认 S3 松开。
        snapshot_armed = 0U; // 解除抓拍许可。
        snapshot_requested = 0U; // 清除还在等待新帧的请求。
        return 0U; // 本轮未发送。
    } // 结束运行期间的处理。

    now = IfxStm_get(&MODULE_STM0); // 读取 STM0 当前节拍。
    pressed = (GPIO_LOW == gpio_get_level(P20_6)); // 读取主板低电平有效的 S3。
    if (pressed != snapshot_button_pressed) // 电平变化后重新开始消抖。
    { // 保存最新的按键电平。
        snapshot_button_pressed = pressed; // 记录供下轮比较的按压状态。
        snapshot_button_since = now; // 记录本次电平变化时刻。
    } // 结束电平变化处理。
    if (now - snapshot_button_since >= snapshot_debounce_ticks) // 电平稳定后确认一次动作。
    { // 处理稳定的松开或按下。
        if (!pressed) snapshot_armed = 1U; // 松开后才能触发下一次抓拍。
        else if (snapshot_armed) // 本轮已经确认过松开，允许响应新按压。
        { // 登记一次抓拍请求。
            snapshot_armed = 0U; // 长按期间只登记一次。
            snapshot_requested = 1U; // 等待主循环取得完整新帧。
        } // 结束按压确认。
    } // 结束消抖处理。

    if (!snapshot_requested || !frame_ready) return 0U; // 只从本轮成功复制的缓冲区发送。
    snapshot_requested = 0U; // 消费本次请求，允许下次重新按键。
    seekfree_assistant_camera_send(&snapshot_packet); // 同步发送逐飞帧头和整幅灰度像素。
    return 1U; // 告知主循环发送已经结束。
} // 结束单帧抓拍轮询。
