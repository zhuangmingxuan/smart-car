#include "vision_display.h" // 引入视觉显示模块接口。
#include "zf_common_headfile.h" // 引入逐飞IPS驱动。

void vision_display_init(void) // 初始化
{
    ips200_init(IPS200_TYPE_SPI);
    ips200_show_string(0, 0, "CAM2 TRACK CAR");
}

void vision_display_set_status(const char *status)
{
    ips200_show_string(0, 16, status);
}

static const char *road_name(track_road_t road) // 用等长名称刷新 IPS 上的路段候选。
{ // 选择八个字符的显示内容。
    switch (road) // 查询同一帧的近区或远区候选。
    { // 开始处理路段类型。
        case TRACK_ROAD_STRAIGHT: return "STRAIGHT"; // 显示局部直道。
        case TRACK_ROAD_LEFT: return "L BEND  "; // 显示左弯候选。
        case TRACK_ROAD_RIGHT: return "R BEND  "; // 显示右弯候选。
        case TRACK_ROAD_WIDE: return "WIDE    "; // 显示特殊元素常见的宽区。
        case TRACK_ROAD_CROSS: return "CROSS   "; // 显示获得可用中线的十字路段。
        case TRACK_ROAD_CROSS_HOLD: return "X HOLD  "; // 显示正在等待十字出口重新出现。
        case TRACK_ROAD_S_BEND: return "S BEND  "; // 显示当前帧使用 S 弯的短前瞻。
        case TRACK_ROAD_RING_ENTRY: return "L ENTRY "; // 显示左环入口。
        case TRACK_ROAD_RING_INNER: return "L INNER "; // 显示左环的沿环阶段。
        case TRACK_ROAD_RING_EXIT: return "L EXIT  "; // 显示左环的出口确认阶段。
        case TRACK_ROAD_RING_HOLD: return "L HOLD  "; // 显示左环暂时沿用最近方向。
        case TRACK_ROAD_RING_AHEAD: return "L AHEAD "; // 远处看到入口，只降速、不转向。
        case TRACK_ROAD_RIGHT_RING_AHEAD: return "R AHEAD "; // 看到右侧岛心，沿原路线接近。
        case TRACK_ROAD_RIGHT_RING_ENTRY: return "R ENTRY "; // 右侧入口开始接管转向。
        case TRACK_ROAD_RIGHT_RING_INNER: return "R INNER "; // 当前沿右环圆弧行驶。
        case TRACK_ROAD_RIGHT_RING_EXIT: return "R EXIT  "; // 当前向右侧出口转向。
        case TRACK_ROAD_RIGHT_RING_HOLD: return "R HOLD  "; // 短时维持最近的右环路径。
        case TRACK_ROAD_UNKNOWN: return "UNKNOWN "; // 显示证据不足的区域。
    } // 完成枚举值处理。
    return "UNKNOWN "; // 为无效的枚举值提供默认显示。
} // 完成名称映射。

static const char *ring_name(track_ring_cue_t cue) // 左右环共用五字符的视觉候选名称。
{ // 每次覆盖固定宽度，避免保留上帧文字。
    switch (cue) // 查询该方向在原图上的环岛证据。
    { // 控制阶段由 NOW 和 AHEAD 两栏另行显示。
        case TRACK_RING_AHEAD: return "AHEAD"; // 识别到远处岛心。
        case TRACK_RING_APPROACH: return "NEAR "; // 看到接近入口的几何特征。
        case TRACK_RING_ENTRY: return "ENTRY"; // 入口开口延伸到近处。
        case TRACK_RING_INNER: return "INNER"; // 看到环内圆弧。
        case TRACK_RING_EXIT: return "EXIT "; // 看到出口白带候选。
        case TRACK_RING_CLEAR: return "--   "; // 普通边线恢复时清除环岛候选显示。
        case TRACK_RING_NONE: return "--   "; // 本帧没有该方向的环岛证据。
    } // 完成环岛候选名称选择。
    return "--   "; // 未定义值按无候选显示。
} // 结束左右环共用的名称映射。

void vision_display_draw(const uint8 *image,
        const track_result_t *result, int filtered_error) // 接收来自同一帧的原始与滤波偏差。
{
    int i;
    const int draw_cross = result->road_now == TRACK_ROAD_CROSS || result->road_ahead == TRACK_ROAD_CROSS; // 本帧是否采用十字补线。

    ips200_show_string(0, 16, "E:     F:     T:     W:     "); // 同行显示原始偏差、滤波偏差、阈值和宽区计数。
    if (result->target_valid) // 只有本帧存在可用目标时才显示偏差。
    { // 绘制两种偏差供直道停车对照。
        ips200_show_int(16, 16, result->error, 3); // E 是逐行识别得到的原始偏差。
        ips200_show_int(72, 16, filtered_error, 3); // F 是差速控制使用的滤波偏差。
    } // 结束有效偏差显示。
    else // 本帧没有可靠边界时清楚标出丢线。
    { // 显示丢线状态及无可用误差。
        ips200_show_string(16, 16, "LOST"); // E 处显示原始识别丢线。
        ips200_show_string(72, 16, "--"); // F 此时没有有效数值。
    } // 结束丢线显示。

    if (result->threshold >= 0) ips200_show_uint(128, 16, result->threshold, 3); // T 显示当前的亮暗分割阈值。
    ips200_show_uint(184, 16, result->wide_rows, 2); // W 显示当前帧连续宽区的扫描行数。
    ips200_show_string(0, 192, "NOW:   "); // 显示当前可见的近处路段。
    ips200_show_string(56, 192, road_name(result->road_now)); // 写入近处路段候选。
    ips200_show_string(0, 208, "AHEAD: "); // 显示前方的路段预判。
    ips200_show_string(56, 208, road_name(result->road_ahead)); // 写入远处路段候选。
    ips200_show_string(0, 224, "RING RAW: L:"); // 显示两个方向的原始视觉候选。
    ips200_show_string(96, 224, ring_name(result->ring[TRACK_RING_LEFT].cue)); // 左栏显示左环候选。
    ips200_show_string(144, 224, "R:"); // 在右栏前加方向标记。
    ips200_show_string(160, 224, ring_name(result->ring[TRACK_RING_RIGHT].cue)); // 右栏显示右环候选。

    ips200_show_gray_image(0, 40, image, TRACK_WIDTH, TRACK_HEIGHT, TRACK_WIDTH, TRACK_HEIGHT, 0);
    for (i = 0; i < result->row_count; i++)
    { // 开始绘制单行。
        const track_row_t *row = &result->rows[i]; // 取出一行的检测结果。
        uint16 y = (uint16)(40 + row->y); // 将图像行坐标换算到屏幕坐标。
        if (row->left >= 0) ips200_draw_point((uint16)row->left, y, RGB565_RED); // 画出实际可见的左边界。
        if (row->right >= 0) ips200_draw_point((uint16)row->right, y, RGB565_CYAN); // 画出实际可见的右边界。
        if (!draw_cross || row->y < result->cross_far_y || row->y > result->cross_near_y) // 白带内只画已选用的补线。
            ips200_draw_point((uint16)row->center, y, row->edges == 2 ? RGB565_GREEN : RGB565_YELLOW); // 区分双边中点和估算中点。
    }
    if (draw_cross) // 仅绘制控制选用的十字补线。
    { // 开始在横向白带上画通行中心。
        for (i = result->cross_far_y; i <= result->cross_near_y; i += 2) // 沿白带范围间隔两行绘制。
        { // 计算本行的补线横坐标。
            const int x = result->cross_far_x + (result->cross_near_x - result->cross_far_x) * (i - result->cross_far_y) /
                    (result->cross_near_y - result->cross_far_y); // 在线段两端之间插值得到本行中点。
            ips200_draw_point((uint16)x, (uint16)(40 + i), RGB565_YELLOW); // 用黄点画出供控制使用的十字中线。
        } // 完成本行绘制。
    } // 完成十字补线显示。
}

void vision_display_set_drive_status(const char *status) // 在预览图下方显示循迹运行状态。
{ // 开始刷新状态栏。
    ips200_show_string(0, 176, "                            "); // 清除前一条长度可能不同的提示。
    ips200_show_string(0, 176, status); // 使用控制模块给出的状态文字。
} // 完成状态栏刷新。
