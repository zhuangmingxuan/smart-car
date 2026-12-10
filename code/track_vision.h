#ifndef TRACK_VISION_H // 防止头文件被重复包含。
#define TRACK_VISION_H // 定义本头文件的包含标记。

#define TRACK_WIDTH 188 // CAM2 原始图像的宽度。
#define TRACK_HEIGHT 120 // CAM2 原始图像的高度。
#define TRACK_MAX_ROWS 44 // 从第 112 行至第 26 行每隔两行扫描一次。
#define TRACK_NO_EDGE (-1) // 该侧边界在当前行没有可靠的像素证据。

typedef struct // 保存单行的可见边界和估计中线。
{ // 开始单行结果定义。
    int y; // 行坐标从图像上方向下增加。
    int left; // 可见左边界，缺失时为 TRACK_NO_EDGE。
    int right; // 可见右边界，缺失时为 TRACK_NO_EDGE。
    int center; // 当前行的赛道中心估计。
    int edges; // 两侧实测为 2，单侧实测为 1，方向外推为 0。
} track_row_t; // 定义一行循迹结果。

typedef enum // 定义一段可见赛道在单帧中的形状候选。
{ // 开始定义路段候选。
    TRACK_ROAD_UNKNOWN, // 可用边界点不足，等待更多画面。
    TRACK_ROAD_STRAIGHT, // 采样范围的中线接近直线。
    TRACK_ROAD_LEFT, // 中线朝左弯曲。
    TRACK_ROAD_RIGHT, // 中线朝右弯曲。
    TRACK_ROAD_WIDE, // 有连续宽亮区，可能是十字或环岛入口。
    TRACK_ROAD_CROSS, // 有连续横向开口和可用的十字通行目标。
    TRACK_ROAD_CROSS_HOLD, // 十字内短暂沿用之前确认的方向。
    TRACK_ROAD_S_BEND, // 近远两段边线出现连续反向弯曲。
    TRACK_ROAD_RING_ENTRY, // 已看见左环入口或正在进环。
    TRACK_ROAD_RING_INNER, // 已确认进环并跟踪当前圆弧。
    TRACK_ROAD_RING_EXIT, // 连续确认左环出口通道。
    TRACK_ROAD_RING_HOLD, // 环内短时沿用最近一次可靠的方向。
    TRACK_ROAD_RING_AHEAD, // 远处看到左环入口，保留普通循迹转向。
    TRACK_ROAD_RIGHT_RING_AHEAD, // 前方右环候选，保留普通循迹转向。
    TRACK_ROAD_RIGHT_RING_ENTRY, // 右环入口通道已接管转向。
    TRACK_ROAD_RIGHT_RING_INNER, // 沿右环圆弧循迹。
    TRACK_ROAD_RIGHT_RING_EXIT, // 正在转向右侧出口。
    TRACK_ROAD_RIGHT_RING_HOLD // 短时沿用最近可信的右环目标。
} track_road_t; // 完成路段候选定义。

typedef enum // 标记本帧提供的十字几何证据。
{ // 开始十字观测类型定义。
    TRACK_CROSS_NONE, // 未找到可信的十字几何。
    TRACK_CROSS_ENTRY, // 横向开口前后的通道都有可见边界。
    TRACK_CROSS_PASSAGE, // 白带已靠近车头，前方仍能看到出口。
    TRACK_CROSS_BLOCKED // 白带已靠近车头，但找不到可靠出口。
} track_cross_t; // 完成十字观测类型定义。

typedef enum // 左右环共用判据，仅按方向区分。
{ // 方向也用于索引每帧的两个观测。
    TRACK_RING_NO_SIDE = -1, // 尚未确认环岛方向。
    TRACK_RING_LEFT = 0, // 图像左侧开口。
    TRACK_RING_RIGHT = 1, // 图像右侧开口。
    TRACK_RING_SIDE_COUNT = 2 // 左右各保存一组观测。
} track_ring_side_t; // 完成环岛方向定义。

typedef enum // 保存原图坐标中的环岛观测。
{ // 按通行顺序列出两侧共用的候选类型。
    TRACK_RING_NONE = 0, // 当前没有可用的环岛几何证据。
    TRACK_RING_AHEAD, // 前方看到完整的岛心暗缝。
    TRACK_RING_APPROACH, // 岛心沿入环一侧延伸，仍沿进场通道走。
    TRACK_RING_ENTRY, // 看见朝环岛一侧打开的入口通道。
    TRACK_RING_INNER, // 看见环内弯曲边界。
    TRACK_RING_EXIT, // 看见环内通向出口的宽白带。
    TRACK_RING_CLEAR // 可恢复普通循迹的通道候选。
} track_ring_cue_t; // 由控制层结合阶段使用单帧观测。

typedef struct // 保存一侧的单帧观测和转向目标。
{ // 转向偏差使用普通循迹相同的符号。
    track_ring_cue_t cue; // 视觉看到的环岛几何类型。
    int error; // 正数向右、负数向左。
    int near_open; // 近处朝环岛侧敞开的扫描行数。
    int near_pairs; // 近处两侧边界均闭合可见的扫描行数。
} track_ring_observation_t; // 完成一侧环岛观测定义。

typedef enum // 路径证据来源，旧编号保留以便分析既有日志。
{
    TRACK_PATH_NONE,
    TRACK_PATH_ENTRY,
    TRACK_PATH_SPLIT,
    TRACK_PATH_LEFT_EDGE,
    TRACK_PATH_RIGHT_EDGE,
    TRACK_PATH_NORMAL,
    TRACK_PATH_HOLD,
    TRACK_PATH_CROSS, // 十字补线沿入口和出口连接。
    TRACK_PATH_RING_ARC, // 环内用实测环道估计中线。
    TRACK_PATH_RING_EXIT, // 沿已经确认的环岛出口引导。
    TRACK_PATH_RING_APPROACH // 接近时沿车头附近的原赛道行驶。
} track_path_source_t;

typedef struct // 保存单帧的视觉结果。
{ // 开始单帧结果定义。
    track_row_t rows[TRACK_MAX_ROWS]; // 从近到远保存扫描行。
    int row_count; // 已跟踪的扫描行数量。
    int threshold; // 分离亮赛道与暗背景的灰度阈值。
    int error; // 目标中心减去图像中心，正数表示目标偏右。
    int target_valid; // 为 1 时误差可用，为 0 时调用方应忽略误差。
    int wide_rows; // 连续宽区的最大行数，用来提示十字候选。
    int steering_bend; // 原方向控制使用的中线弯曲量。
    track_road_t road_now; // 车头附近的路段候选。
    track_road_t road_ahead; // 同一帧较远处的路段候选。
    track_cross_t cross; // 保存当前帧的十字观测。
    int cross_near_clear; // 常规循迹已在车头附近重新获得连续边界。
    int cross_near_y; // 十字白带靠近车头的一端。
    int cross_far_y; // 十字白带远离车头的一端。
    int cross_near_x; // 补线在白带近端的横坐标。
    int cross_far_x; // 补线在白带远端的横坐标。
    int cross_error; // 十字补线在前瞻行的像素偏差。
    track_ring_observation_t ring[TRACK_RING_SIDE_COUNT]; // 保存本帧两侧环岛观测，供控制层仲裁。
} track_result_t; // 定义单帧输出结构。

void track_vision_process(const unsigned char *image, track_result_t *result); // 输入连续存放的灰度像素，输出边界、中线和误差。
void track_vision_process_guided(const unsigned char *image, track_result_t *result, int cross_hint_x); // 十字内用上一帧确认的中线寻找出口。
#endif // 结束头文件防重包含。
