
#ifndef CAMERA_CAM2_H // 防止重复包含摄像头接口。
#define CAMERA_CAM2_H // 声明本头文件已包含。
#include "zf_common_typedef.h" // 使用逐飞库的固定宽度类型。
extern volatile uint32 camera2_vsync_irq_count; // 由中断更新，供复制图像时检查同步边沿。
uint8 camera_cam2_init(void); // 初始化CAM2并返回逐飞驱动的状态码，零表示成功。
uint8 camera_cam2_try_copy(uint8 *snapshot); // 将完整灰度帧复制到调用者提供的一帧大小的缓冲区。
void camera_cam2_snapshot_init(uint8 *snapshot); // 在调试串口启动后绑定用于抓拍的图像缓冲区。
void camera_cam2_stream_init(void); // 初始化原始灰度图的逐飞协议帧。
void camera_cam2_poll_stream(uint8 stream_enabled, uint8 frame_ready, const uint8 *image); // 串口可用时开始一帧，分批发送完整原图。
uint8 camera_cam2_stream_tx_busy(void); // 查询当前图像包是否还有字节未提交给 FIFO。
uint8 camera_cam2_poll_snapshot(uint8 capture_allowed, uint8 frame_ready); // 停车时轮询 S3 和完整新帧。
#endif // 结束摄像头接口声明。
