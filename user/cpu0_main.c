/*********************************************************************************************************************
* TC264 Opensourec Library 即（TC264 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 本文件是 TC264 开源库的一部分
*
* TC264 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
*
* 文件名称          cpu0_main
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          ADS v1.9.4
* 适用平台          TC264D
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者                备注
* 2022-09-15       pudding            first version
********************************************************************************************************************/

#include "zf_common_headfile.h"
#include "IfxStm.h"
#include "../code/camera_cam2.h"
#include "../code/track_vision.h"
#include "../code/track_drive.h"
#include "../code/track_log.h" // 发送实时运行日志并响应停车补导出。
#include "../code/encoder_test.h" // 按 S5 独立测试左右编码器并发送串口计数。
#include "../code/vision_display.h"

#if MT9V03X_2_W != TRACK_WIDTH || MT9V03X_2_H != TRACK_HEIGHT // 检查摄像头与算法所用尺寸相同。
#error CAM2_frame_size_must_match_track_vision // 图像尺寸不符时禁止构建。
#endif // 结束尺寸检查。

#pragma section all "cpu0_dsram" // 将视觉结果放在 CPU0 数据 RAM。
static track_result_t vision_result; // 保存当前帧的循迹几何和状态。
#pragma section all restore // 恢复默认段设置。
#pragma section all "cpu1_dsram" // 使用原视觉工程的 CPU1 数据 RAM 保存完整快照。
static uint8 vision_image[TRACK_WIDTH * TRACK_HEIGHT]; // 保存一次供视觉和显示共用的图像副本。
#pragma section all restore // 恢复默认段设置。

int core0_main(void)
{
    uint8 display_divider = 0;
    const char *displayed_status = 0;
    clock_init();
    track_drive_init();
    debug_init();
    encoder_test_init(); // 初始化主板 S5（P11.2）编码器测试开关。
    camera_cam2_snapshot_init(vision_image); // 配置逐飞助手读取现有的原始灰度快照。
    camera_cam2_stream_init(); // 初始化持续发送 CAM2 原始灰度图的图传。
    vision_display_init();
    if (camera_cam2_init())
    {
        vision_display_set_status("CAM2 INIT ERROR");
        while (TRUE) system_delay_ms(100);
    }
    vision_display_set_status("WAITING FOR FRAME");
    cpu_wait_event_ready();

    while (TRUE)
    {
        uint64 frame_ticks;
        uint8 frame_ready; // 标记本轮是否成功复制了完整帧。
        uint8 running; // 保存控车轮询后的实际运行状态。
        uint8 stopped_and_released; // 检查停车抓拍及日志导出的按键条件。
        uint8 image_busy; // 保存图像包是否还有字节等待写入 FIFO。
        uint8 serial_busy; // 保存编码器或日志是否需要优先使用串口。
        const char *current_status;
        if (!encoder_test_serial_busy()) track_line_poll(); // 编码器测试数据和结束标记占用串口期间暂停 S4 启停轮询。
        frame_ticks = IfxStm_get(&MODULE_STM0);
        frame_ready = camera_cam2_try_copy(vision_image); // 让视觉与图传共用本轮的复制结果。
        if (frame_ready) // 完整的新帧才进入循迹识别。
        {
            track_vision_process_guided(vision_image, &vision_result, track_drive_cross_hint(frame_ticks)); // 白带内沿上一帧确认的通行方向寻找出口。
            track_drive_accept_frame(&vision_result, frame_ticks);
            if (!encoder_test_serial_busy()) track_line_poll(); // 测试数据未完全发完前不响应 S4，避免串口数据混杂。
            if (display_divider < 4U) ++display_divider;
        }
        running = track_drive_is_running(); // 在图像处理及控车轮询后读取运行状态。
        image_busy = camera_cam2_stream_tx_busy(); // 等整个图像包入队后再切换串口数据。
        serial_busy = encoder_test_serial_busy(); // 编码器测试或待发测试数据优先占用串口。
        if (!running && !image_busy && !serial_busy) serial_busy = track_log_poll_live(); // 停车后在两张图之间先发送运行日志。
        if (encoder_test_poll((uint8)(!running && !serial_busy), (uint8)!image_busy)) track_drive_require_start_release(); // 停车时记录 S5 操作，当前图像包发完后再发测试数据。
        if (encoder_test_serial_busy()) serial_busy = 1U; // S5 刚启动时先发完在途图像，并暂停排入下一张。
        stopped_and_released = !running && gpio_get_level(P20_7) != GPIO_LOW; // S4 松开且停车才允许 S3 抓拍和日志导出。
        if (stopped_and_released && !image_busy && !serial_busy && track_log_poll_export()) // 在图像包边界处理串口日志导出。
        { // 确保调试串口一趟只发一种数据。
            camera_cam2_poll_snapshot(0U, 0U); // 发送期间的 S3 按压须先松开再抓拍。
            track_drive_require_start_release(); // 发送期间的 S4 按压须先松开再启动。
            serial_busy = 1U; // 本轮已经发送日志，下轮重新选择实时图像。
        } // 完成日志导出与按键的交接。
        else if (camera_cam2_poll_snapshot(stopped_and_released, (uint8)(frame_ready && !image_busy && !serial_busy))) // 停车时登记 S3，请求等到串口空闲且取得新帧再执行。
        { // 串口已完成本次抓拍发送。
            track_drive_require_start_release(); // 发送期间的 S4 按压须先松开再启动。
            serial_busy = 1U; // 抓拍已经发送本轮图像，下轮再开始新的实时图像。
        } // 结束抓拍与发车的交接。
        camera_cam2_poll_stream((uint8)!serial_busy, frame_ready, vision_image); // 无论行驶还是停车，只要串口可用就分批发送原图。
        current_status = track_drive_status();
        if (current_status != displayed_status)
        {
            vision_display_set_drive_status(current_status);
            displayed_status = current_status;
        }
        if (!track_drive_is_running() && frame_ready && display_divider >= 4U) // 停车时用成功复制的帧刷新预览。
        {
            vision_display_draw(vision_image, &vision_result, track_drive_filtered_error()); // 显示同一帧的 E 和 F。
            display_divider = 0;
        }
    }
}
