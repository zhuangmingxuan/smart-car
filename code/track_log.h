#ifndef TRACK_LOG_H // 防止重复包含运行日志接口。
#define TRACK_LOG_H // 标记已声明运行日志接口。

#include "zf_common_typedef.h" // 使用工程现有的定宽整数类型。

typedef struct // 保存一次轮速控制更新使用的数据。
{ // 以下转速和小数偏差统一保留一位小数。
    uint32 time_ms; // 发车后经过的毫秒数。
    uint16 frame_age_ms; // 本拍使用的图像距取帧时刻的毫秒数。
    int16 error_px; // 最新完整帧的原始误差 E，单位为像素。
    int16 filtered_x10; // 滤波误差 F 乘以 10。
    int16 steer_x10; // 分配前的单轮差速指令乘以 10。
    int16 bend_px; // 最新完整帧的中线弯曲量。
    uint8 road_now; // 最新完整帧的近处路段枚举值。
    uint8 road_ahead; // 最新完整帧的前方路段枚举值。
    uint16 left_target_x10; // 左轮下发目标转速乘以 10。
    uint16 right_target_x10; // 右轮下发目标转速乘以 10。
    uint32 left_rpm_x10; // 左轮滤波实测转速乘以 10。
    uint32 right_rpm_x10; // 右轮滤波实测转速乘以 10。
    uint16 left_duty; // 左轮实际下发 PWM，10000 表示 100%。
    uint16 right_duty; // 右轮实际下发 PWM，10000 表示 100%。
    uint16 left_pulses; // 左轮这一拍的原始编码器增量。
    uint16 right_pulses; // 右轮这一拍的原始编码器增量。
    int32 ring_turn_pulses; // 左环用右轮减左轮，右环用左轮减右轮。
    int16 ring_error; // 本帧原图坐标下的环岛路径误差，正值向右，负值向左。
    uint16 ring_age_ms; // 距环岛续行时限上次更新的时间。
    uint8 ring_raw, ring_phase; // 原始观测和确认阶段，右环编号为 5–10，左环为 11–16。
    uint8 path_raw, target_source; // 路径证据来源和最终采用来源，见 track_path_source_t。
    uint8 cross_raw, target_valid;
    uint8 normal_ok, inner_normal_ok; // 本帧普通中线 normal / inner_normal 判定结果。
    int16 normal_error_px; // 环岛接管前普通循迹的原始偏差。
    uint8 event; // 0=轮速控制采样；1=停车前快照，无新脉冲/PWM采样。
} track_log_sample_t; // 完成单条日志结构。

void track_log_begin(void); // 发车时开始记录新一趟。
void track_log_add(const track_log_sample_t *sample); // 仅在 RAM 中写入本拍数据。
void track_log_end(uint32 time_ms, const char *reason); // 停车时记录时刻和原因。
uint8 track_log_poll_live(void); // 发送已就绪的实时日志字节，返回串口是否仍有日志待发送。
uint8 track_log_poll_export(void); // 仅停车时调用，响应串口 LOG 命令。

#endif // 结束运行日志接口声明。
