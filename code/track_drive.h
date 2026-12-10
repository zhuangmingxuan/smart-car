#ifndef TRACK_DRIVE_H // 防止循迹控制接口重复包含。
#define TRACK_DRIVE_H // 标记已包含本头文件。

#include "zf_common_typedef.h" // 引入逐飞库的定宽整数类型。
#include "track_vision.h" // 使用视觉模块提供的单帧结果。

void track_drive_init(void); // 初始化按键、编码器和电机输出，保持驱动禁用。
void track_drive_accept_frame(track_result_t *result, uint64 frame_ticks); // 选择普通或特殊路段中线并更新偏差和取帧时刻。
int track_drive_cross_hint(uint64 frame_ticks); // 返回已确认十字的上一帧中线横坐标。
//void track_drive_poll(void); // 检查启停条件，按轮速周期更新电机。
int track_drive_filtered_error(void); // 返回差速控制使用的滤波偏差，单位为像素。
uint8 track_drive_is_running(void); // 返回电机是否处于本轮循迹运行状态。
void track_drive_require_start_release(void); // 停车抓拍结束后要求 S4 松开再按。
const char *track_drive_status(void); // 返回供 IPS 显示的启停状态。
void track_line_poll(void);

#endif // 结束头文件防重包含。
