
#ifndef VISION_DISPLAY_H // 防止重复包含视觉显示接口。
#define VISION_DISPLAY_H // 声明本头文件已包含。
#include "zf_common_typedef.h" // 使用逐飞库的灰度像素类型。
#include "track_vision.h" // 使用循迹输出数据结构。
void vision_display_init(void); // 初始化IPS并显示观察固件标题。
void vision_display_set_status(const char *status); // 在状态行显示初始化或等待提示。
void vision_display_draw(const uint8 *image, const track_result_t *result, int filtered_error); // 同屏显示灰度图、边线和原始及滤波偏差。
void vision_display_set_drive_status(const char *status); // 在 IPS 上显示电机启停状态。
#endif // 结束视觉显示接口声明。
