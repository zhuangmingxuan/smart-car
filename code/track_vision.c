#include "track_vision.h" // 引入 CAM2 的尺寸和循迹输出定义。

#define FIRST_Y 112 // 从车头附近的图像下方开始扫描。
#define LAST_Y 26 // 跳过容易出现地平线和无关物体的图像上沿。
#define ROW_STEP 2 // 每隔两行扫描，减少单帧计算量。
#define MIN_RUN 7 // 忽略反光、划痕等产生的窄亮区。
#define MAX_GAP 10 // 最多外推二十个像素行，之后等待下一帧。
#define MAX_WIDE_GAP 18 // 已看到入口时允许跨过更宽的横向连通区。
#define ROAD_SPLIT_Y 88 // 以该图像行为界分别统计近处和前方的宽区。
#define ROAD_WIDE_MIN_ROWS 5 // 连续五条扫描行视为宽区候选，斜入十字时横带行数会偏少。
#define ROAD_BEND_MIN_PIXELS 7 // 三点弯曲量达到七像素才判为弯道，避免直道轻微晃动误判急弯突然降速。
#define CROSS_SIDE_MARGIN 6 // 允许横向白带两端各有少量暗像素。
#define CROSS_ANCHOR_ROWS 3 // 入口和出口各要求连续三条有边界的扫描行。
#define CROSS_ANCHOR_SEARCH 20 // 从白带边沿向外查找最多二十个图像行。
#define CROSS_EXIT_SEARCH 40 // 白带边缘可能斜着收窄，允许再向前寻找出口。
#define CROSS_EXIT_MIN_WIDTH 24 // 忽略远端过窄的反光和侧支路。
#define CROSS_EXIT_MAX_WIDTH 144 // 不能把仍然很宽的横向白带当成出口。
#define CROSS_EXIT_WIDTH_FLOOR 105 // 远处也保留合理宽度余量，兼容单边出画和不同安装角度。
#define CROSS_EXIT_WIDTH_MARGIN 20 // 给视角变化留余量，但出口须收窄到这一行的预计赛道宽度附近。
#define CROSS_EXIT_SEARCH_RADIUS 60 // 在停车预览或缺少历史时允许看到偏离画面中心的出口。
#define CROSS_ALIGNMENT 42 // 限制入口和出口的估计中线横向偏离，斜着出弯进十字时会明显偏大。
#define CROSS_LOOK_Y 82 // 用原循迹前瞻位置读取补线误差。
#define S_BEND_NEAR_WIDTH 136 // 与实测透视路宽 24+FIRST_Y 一致，避免单边 S 弯把中线多偏移 12 像素。
#define S_BEND_LOOK_NEAR_Y 80 // S 弯只取较近一段修正当前转向。
#define S_BEND_LOOK_FAR_Y 70 // 更远的反向弯只用于确认 S 形。
#define S_BEND_NEAR_TRAVEL 14 // 第一段至少十四像素的同向横移，避免路口折角误判 S 弯。
#define S_BEND_RETURN_TRAVEL 10 // 远端至少回转十像素才判为 S 形。
#define ZEBRA_MIN_BARS 3 // 单行内至少出现三条暗色斑马杠才判定为起终点斑马线。
#define ZEBRA_MIN_ROWS 2 // 一帧中至少两条扫描行命中斑马线即按直道全速冲过。

static int clamp(int value, int low, int high) // 限制区间
{
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

static int distance(int a, int b)
{
    return a >= b ? a - b : b - a;
}

static int threshold_for_frame(const unsigned char *image)
{
    unsigned short histogram[256] = {0};
    int total = 0; // 总抽样像素数。
    long sum = 0; // 所有抽样像素的亮度总和。
    int dark = 0; // 当前阈值划入暗类的像素数。
    long dark_sum = 0; // 暗类像素的亮度总和。
    float best_score = 0.0f; // 保存当前最大的类间方差。
    int threshold = -1; // 无法分出两类时返回无效标记。
    int y, x, level; // 遍历扫描行、列及灰度。
    for (y = LAST_Y; y <= FIRST_Y; y += ROW_STEP) // 统计循迹实际使用的图像区域。
    {
        for (x = 0; x < TRACK_WIDTH; x += 2)
        {
            level = image[y * TRACK_WIDTH + x];
            histogram[level]++;
            sum += level;
            total++;
        }
    }
    for (level = 0; level < 255; level++)
    {
        int bright;
        float contrast; // 亮暗两类的平均亮度差。
        float score; // 当前切分的类间方差，省略共同的归一化因子。
        dark += histogram[level]; // 将当前灰度并入暗类。
        dark_sum += (long)level * histogram[level]; // 更新暗类灰度和。
        bright = total - dark; // 其余像素属于亮类。
        if (dark < total / 32 || bright < total / 32) continue;
        // 避免少量黑点和反光劫持阈值。
        if (histogram[level] == 0) continue;
        contrast = (float)(sum - dark_sum) / bright - (float)dark_sum / dark;
        // 比较暗底与白色赛道的平均亮度。
        if (contrast < 24.0f) continue;
        // 低反差跳过
        score = contrast * contrast * dark * bright;
        // 奖励两类亮度差和足够的像素数。
        if (score > best_score)
        {
            best_score = score;
            threshold = level;
        }
    }

    if (threshold >= 0)
    {
        level = threshold + 1;
        while (level < 255 && histogram[level] == 0) level++;
        threshold = (threshold + level) / 2;
    }
    return threshold;
}

static int find_row(const unsigned char *pixels,
        int threshold, int expected, int width,
        int calibrated, int min_span, int max_span, track_row_t *row) // 在指定宽度范围里选出与已跟踪赛道最相符的亮区。
{ // 开始一行的亮区搜索。
    int x = 0; // 从该行最左像素开始查找。
    int best_cost = 10000; // 初始没有可用的亮区候选。
    int wide = 0; // 记录是否有经过预测中心的宽亮区。
    const int right_edge = TRACK_WIDTH - 2; // 与 ring_span_edge 一致，避开实拍右端暗列。
    while (x < TRACK_WIDTH) // 扫描这一行所有亮区。
    { // 开始一个候选。
        int left, right, span, center, edges, hop, cost;
        // 保存候选边界、估计中心和匹配代价。
        while (x < TRACK_WIDTH && pixels[x] <= threshold) x++;
        // 找到白色区域的起点。
        left = x;
        // 保存候选赛道左端。
        while (x < TRACK_WIDTH) // 向右延长白色区域，跨过最多两个暗像素。
        { // 开始处理亮区中的像素。
            if (pixels[x] > threshold) x++; // 亮像素属于当前赛道候选。
            else if (x + 1 < TRACK_WIDTH && pixels[x + 1] > threshold) x += 2; // 忽略一个像素的暗点。
            else if (x + 2 < TRACK_WIDTH && pixels[x + 2] > threshold) x += 3; // 忽略两个像素的暗点。
            else break; // 更宽的暗区视为边界。
        } // 结束亮区延长。
        right = x - 1; // 保存候选赛道右端。
        span = right - left + 1; // 计算亮区的可见宽度。

        if (span < min_span || span > max_span) continue; // 先排除宽度不合格的亮区，再比较剩余候选。

        if ((left == 0 && right >= right_edge) ||
                (calibrated && span > width + clamp(width / 2, 24, 56)))
            // 宽度突然扩张时保留进场方向。
        {
            if (left <= expected && right >= expected) wide = 1;

            continue;
        }
        edges = 2; // 默认左右两条边均在画面内。
        center = (left + right) / 2;

        if (left == 0 || right >= right_edge) // 一侧贴着画面边缘时仅测得另一侧。
        {
            edges = 1;
            if (!calibrated && span < 12) continue; // 急弯贴边白条可能很窄，过高的下限会把它整行丢弃。
            center = left == 0 ? right - (width - 1) / 2 :
                    left + (width - 1) / 2;
            center = clamp(center, left, right);
            //限制
        }
        hop = calibrated ? clamp(width / 2, 15, 45) : 72; // 未标定时放宽首行搜索范围，避免大偏差漏检。
        if (right < expected - hop || left > expected + hop) continue;
        if (calibrated && distance(center, expected) > hop) continue;
        // 抑制贴着赛道的旁路和离散反光。
        cost = 3 * distance(center, expected) +
                distance(span, width) / 2 + (2 - edges) * 10;

        if (cost >= best_cost) continue;
        // 仅保留代价最小的亮区。
        best_cost = cost; // 记录最佳匹配代价。
        row->center = center; // 保存这一行估算的赛道中心。
        row->left = left == 0 ? TRACK_NO_EDGE : left; // 贴屏边缘时标记左边界不可见。
        row->right = right >= right_edge ? TRACK_NO_EDGE : right; // 贴屏边缘时标记右边界不可见。
        row->edges = edges; // 交给上层区分实测双边与单边估计。
    }
    if (wide) return 2;
    return best_cost < 10000 ? 1 : 0;
}

static int find_zebra_row(const unsigned char *pixels,
        int threshold, int expected, int width, int calibrated, track_row_t *row) // 识别起终点斑马线并还原外侧真实赛道边界，避免被中间黑条拆碎。
{
    const int right_edge = TRACK_WIDTH - 2; // 与 find_row 一致，避开实拍右端暗列。
    const int max_bar_gap = clamp(width / 5, 6, 18); // 单根黑条宽度上限，跨过黑条连接整条白道。
    const int hop = calibrated ? clamp(width / 2, 20, 50) : 72; // 斑马线中线允许的预测偏离。
    int x = 0; // 从左向右扫描。
    int best_cost = 10000; // 最优外框匹配代价。
    while (x <= right_edge)
    {
        int left, right, bars = 0, run, span, center, edges, cost;
        while (x <= right_edge && pixels[x] <= threshold) x++;
        if (x > right_edge) break;
        left = x;
        while (x <= right_edge && pixels[x] > threshold) x++;
        right = x - 1;
        if (right - left + 1 < 2) continue; // 忽略单像素噪点。
        while (x <= right_edge)
        {
            int gap_start = x;
            int dark_len, next_start;
            while (x <= right_edge && pixels[x] <= threshold) x++;
            dark_len = x - gap_start;
            if (dark_len < 2 || dark_len > max_bar_gap || x > right_edge)
            {
                x = gap_start + 1;
                break;
            }
            next_start = x;
            while (x <= right_edge && pixels[x] > threshold) x++;
            run = x - next_start;
            if (run < 1) break; // 黑条之后必须是有效白道间隔。
            right = x - 1;
            ++bars;
        }
        if (bars < ZEBRA_MIN_BARS) continue; // 黑条数量不足则交回普通循迹处理。
        span = right - left + 1;
        if (span < 28 || span > TRACK_WIDTH - 4) continue;
        if (calibrated && distance(span, width) > clamp(width / 2, 24, 56)) continue;
        edges = (left == 0 || right >= right_edge) ? 1 : 2;
        if (edges == 2) center = (left + right) / 2;
        else
        {
            center = left == 0 ? right - (width - 1) / 2 : left + (width - 1) / 2;
            center = clamp(center, left, right);
        }
        if (distance(center, expected) > hop) continue;
        cost = 3 * distance(center, expected) + distance(span, width) / 2 + (2 - edges) * 10;
        if (cost >= best_cost) continue;
        best_cost = cost;
        row->center = center;
        row->left = left == 0 ? TRACK_NO_EDGE : left;
        row->right = right >= right_edge ? TRACK_NO_EDGE : right;
        row->edges = edges;
    }
    return best_cost < 10000 ? 1 : 0;
}
static int s_bend_profile(const track_result_t *result, int side, int *error, int *bend) // 在双边中线或同一侧实测边线上寻找连续反弯。
{ // 开始从车头向远处累积轮廓。
    int near_sum = 0, near_count = 0; // 保存近处横坐标的和与样本数。
    int look_sum = 0, look_count = 0, look_single = 0; // 保存短前瞻中心与单边样本数。
    int far_sum = 0, far_count = 0; // 保存远处横坐标的和与样本数。
    int low = TRACK_WIDTH, high = -1; // 保存转折区域内经三行平均的左右极值。
    int prev_y = -1, prev_x = 0, prev2_x = 0, adjacent = 0; // 约束边线连续性并平滑局部极值。
    int near_min = 3; // 近处通常需要三条实测扫描行。
    int i, first, last, turn; // 保存扫描下标和进弯方向。
    for (i = 0; i < result->row_count; ++i) // 复用正常扫线找到的边界坐标。
    { // 检查本行是否仍沿同一条轨迹。
        const track_row_t *row = &result->rows[i]; // 读取当前行的可见边和中线。
        const int x = side < 0 ? row->left : side > 0 ? row->right : // 单边模式始终沿指定的边。
                row->edges == 2 ? row->center : TRACK_NO_EDGE; // 双边模式要求两侧均实测。
        const int y = row->y; // 使用原始图像行坐标。
        const int gap = prev_y - y; // 计算距离上一条实测边线的行数。
        if (x < 0) continue; // 跳过外推点和当前侧不可见的扫描行。
        if (prev_y < 0 && y < 96) return 0; // 轮廓必须从车头附近接入，避免沿远处旁路起步。
        if (prev_y >= 0 && (gap > 4 || distance(x, prev_x) > 4 * gap)) break; // 排除较大断口和突然换边。
        if (side != 0 && near_count == 1 && gap == ROW_STEP && y >= 96) near_min = 2; // 近处刚出画时允许两条相邻单边，仍要求中远段证据完整。
        adjacent = gap == ROW_STEP ? adjacent + 1 : 0; // 统计相邻的实测扫描行。
        if (y >= 96) { near_sum += x; ++near_count; } // 平均近处稳定轨迹。
        if (y <= S_BEND_LOOK_NEAR_Y && y >= S_BEND_LOOK_FAR_Y) // 当前目标只来自 S 弯的近侧。
        { // 优先使用这一行的双边中心。
            const int width = S_BEND_NEAR_WIDTH - (FIRST_Y - y); // 单边时按透视为远处减小估计宽度。
            const int center = row->edges == 2 ? row->center : clamp(x - side * width / 2, 0, TRACK_WIDTH - 1); // 从可见边向赛道内恢复中心。
            look_sum += center; // 累加短前瞻的中线。
            ++look_count; // 更新中线样本数。
            look_single += row->edges == 1; // 单边模式要求当前目标附近确实缺边。
        } // 完成短前瞻累积。
        if (y >= 36 && y <= 74 && adjacent >= 2) // 只在连续三个实测扫描点中寻找转折。
        { // 用三行平均抑制局部裂缝。
            const int smooth_x = (x + prev_x + prev2_x) / 3; // 平均当前行和前两行。
            if (smooth_x < low) low = smooth_x; // 更新最左转折候选。
            if (smooth_x > high) high = smooth_x; // 更新最右转折候选。
        } // 完成局部极值记录。
        if (y <= 34) { far_sum += x; ++far_count; } // 平均远处已开始反向的实测轨迹。
        prev_y = y; // 留下这一行坐标供连续性检查。
        prev2_x = prev_x; // 保留前两行的实测横坐标。
        prev_x = x; // 保存最近一行横坐标。
    } // 完成从近到远的同一轮廓检查。
    if (near_count < near_min || look_count < 4 || far_count < 3 || (side != 0 && look_single < 3)) return 0; // 所有区间都要有足够的实测证据。
    first = near_sum / near_count; // 计算车头附近轮廓位置。
    last = far_sum / far_count; // 计算远处轮廓位置。
    if (first - low >= S_BEND_NEAR_TRAVEL && last - low >= S_BEND_RETURN_TRAVEL) turn = low - first; // 近处向左且远处回右。
    else if (high - first >= S_BEND_NEAR_TRAVEL && high - last >= S_BEND_RETURN_TRAVEL) turn = high - first; // 近处向右且远处回左。
    else return 0; // 单向弯或近似直线继续走普通循迹。
    *error = clamp((look_sum + look_count / 2) / look_count + clamp(turn / 8, -6, 6), 0, TRACK_WIDTH - 1) - TRACK_WIDTH / 2; // 温和微调短前瞻中心，避免路口处猛拉进横岔路。
    *bend = clamp(turn / 2, -30, 30); // 给转向控制与当前弯向一致的几何量。
    return 1; // 此帧有连贯的 S 弯目标。
} // 完成同一边线的反弯检查。

static void detect_s_bend(track_result_t *result) // 在普通循迹输出之上选择有证据的 S 弯轨迹。
{ // 优先用双边中线，缺边时才使用单边轮廓。
    if (!s_bend_profile(result, 0, &result->error, &result->steering_bend) && // 双边可信时直接确认反弯。
            !s_bend_profile(result, -1, &result->error, &result->steering_bend) && // 双边不足时尝试沿左边恢复短前瞻目标。
            !s_bend_profile(result, 1, &result->error, &result->steering_bend)) return; // 再尝试右边，失败时保留普通输出。
    result->target_valid = 1; // 近处和前瞻均有新实测边线时允许正常循迹。
    result->road_now = TRACK_ROAD_S_BEND; // 报告当前正在跟踪 S 弯。
} // 完成 S 弯识别和目标选择。

static int measure_bend(const track_result_t *result, int first_y, int last_y, int spacing, int *bend) // 从等距的双边中线点估计一个区域的弯曲量。
{ // 开始测量一段中线。
    const int step = spacing / ROW_STEP; // 把像素行间隔换算为扫描点间隔。
    int sum = 0; // 累加连续同距离取样的弯曲量。
    int count = 0; // 统计有效的三点组。
    int i; // 依次读取从近到远的扫描结果。

    for (i = 0; i + 2 * step < result->row_count; i++) // 限制在本帧输出的行内。
    { // 开始验证三个等距位置。
        const track_row_t *near_row = &result->rows[i]; // 读取当前三点组的起始点。
        const track_row_t *middle_row = &result->rows[i + step]; // 读取三点组的中间点。
        const track_row_t *far_row = &result->rows[i + 2 * step]; // 读取三点组的远点。
        if (near_row->y > first_y) continue; // 跳到当前区域的起始范围。
        if (near_row->y < last_y) break; // 越过该区域后结束采样。
        if (middle_row->y != near_row->y - spacing || far_row->y != middle_row->y - spacing) continue; // 按实际行号核对间距。
        if (near_row->edges < 2 || middle_row->edges < 2 || far_row->edges < 2) continue; // 取左右边界均可信的中线。
        sum += far_row->center - (2 * middle_row->center - near_row->center); // 比较远点和直线外推的位置。
        count++; // 保留本组有效证据。
    } // 完成该区域取样。
    *bend = count >= 3 ? sum / count : 0; // 平均至少三组结果，避免用个别像素判弯。
    return count >= 3; // 用独立的返回值标记弯曲量是否有效。
} // 完成局部几何估计。

static track_road_t classify_road(const track_result_t *result, int first_y, int last_y, int spacing, int wide_rows) // 给可见区域提供路段候选。
{ // 宽区优先显示，以便观察十字和环岛入口。
    int bend; // 保存该区域测得的弯曲量。
    if (wide_rows >= ROAD_WIDE_MIN_ROWS) return TRACK_ROAD_WIDE; // 报告需要进一步确认的宽区。
    if (!measure_bend(result, first_y, last_y, spacing, &bend)) return TRACK_ROAD_UNKNOWN; // 点不足时保留未知状态。
    if (bend <= -ROAD_BEND_MIN_PIXELS) return TRACK_ROAD_LEFT; // 远点持续向左偏出直线。
    if (bend >= ROAD_BEND_MIN_PIXELS) return TRACK_ROAD_RIGHT; // 远点持续向右偏出直线。
    return TRACK_ROAD_STRAIGHT; // 曲率证据很小，暂按局部直线显示。
} // 完成区域候选判断。

static int ring_span_edge(const unsigned char *pixels, int direction, int threshold, int start, int step) // 从可信亮点寻找相连的白路边界。
{ // 遇到短裂缝仍沿同一条白路继续。
    const int last_x = TRACK_WIDTH - 2; // 实拍右端最后一列常为暗线，使用倒数第二列作为边缘。
    int x, edge = start, dark = 0; // 记录实际亮像素位置及连续暗点数。
    for (x = start; x >= 0 && x <= last_x; x += step) // 从种子向指定方向扫描。
    { // 每次核对一个灰度像素。
        if (pixels[x * direction] > threshold) { edge = x; dark = 0; } // 按环岛方向读取原图亮度，更新边界并结束暗缝。
        else if (++dark > 2) break; // 三个以上连续暗点表示离开当前通道。
    } // 完成同一白色通道的边界搜索。
    return edge; // 返回最远的实际亮点。
} // 完成环岛行边界搜索。

static void detect_ring(const unsigned char *image, track_result_t *result, track_ring_side_t side) // 用同一套几何条件检查指定方向的环岛。
{ // 单帧结果仅作观测，由控制层依照顺序和转向进度采用。
    const int middle_x = TRACK_WIDTH / 2; // 从当前车头方向的画面中列寻找连通白路。
    const int last_x = TRACK_WIDTH - 2; // 使用避开右端暗列的图像边缘。
    const int direction = side == TRACK_RING_LEFT ? -1 : 1; // 让逻辑列始终朝环岛开口方向递增。
    const int start_x = side == TRACK_RING_LEFT ? last_x : 0; // 左环从有效图像末列反向读，右环从首列正向读。
    const int threshold = result->threshold; // 使用已有的灰度分割阈值。
    track_ring_observation_t *observation = &result->ring[side]; // 只更新指定方向的候选，不修改普通循迹结果。
    int y, island_rows = 0, island_ready = 0; // 用连续的暗缝行确认远处岛心。
    int far_neck = 0, far_dark = 0, wide_rows = 0, wide_streak = 0; // 统计远端窄道、暗背景和横向白带。
    int mid_open = 0, late_open = 0, near_open = 0; // 分段统计白路是否沿环岛方向持续开到边缘。
    int near_pairs = 0, near_left_open = 0, mid_left_sum = 0; // 统计近端恢复的通道和中段弧线的边界。
    int clear_left = TRACK_NO_EDGE, clear_streak = 0, clear_link = 0; // 检查出口外侧边线能否从前瞻区连回车头。
    for (y = 14; y <= FIRST_Y; y += ROW_STEP) // 从远处岛心扫到车头附近，保持原图方向和坐标。
    { // 仅分析与车头前方亮路连接的横向白区。
        const unsigned char *pixels = image + y * TRACK_WIDTH + start_x; // 从原图本行的逻辑首列直接读像素。
        int probe, seed_x = TRACK_NO_EDGE; // 本行白路种子列，允许偏离画面中列。
        for (probe = 0; probe <= 20 && seed_x == TRACK_NO_EDGE; probe += 2) // 由画面中列向两侧找亮像素。
        { // 车头偏斜时主路会离开中列，只认中列会把整行误判成暗行。
            const int probe_left = middle_x - probe; // 中列左侧候选。
            const int probe_right = middle_x + probe; // 中列右侧候选。
            if (probe_left >= 0 && pixels[probe_left * direction] > threshold) seed_x = probe_left; // 优先使用更靠近中列的亮像素。
            else if (probe_right <= last_x && pixels[probe_right * direction] > threshold) seed_x = probe_right; // 右侧同样可用。
        } // 完成种子列搜索。
        {
            const int center_level = seed_x == TRACK_NO_EDGE ? -1 : pixels[seed_x * direction]; // 读取种子列的灰度。
            if (seed_x == TRACK_NO_EDGE) seed_x = middle_x; // 本行确实全暗时沿用中列，保持原有行为。
            int left, right, open_right; // 保存白路在逻辑坐标中的边界。
            int split = 0; // 默认本行没有被岛心分隔的支路。
            if (y >= 24 && y <= 36 && center_level <= threshold) ++far_dark; // 出口横带前方不再有正对车头的纵向白路。
            if (center_level <= threshold) { island_rows = 0; wide_streak = 0; clear_left = TRACK_NO_EDGE; clear_streak = 0; continue; } // 暗行中断岛心、宽区和出口连线。
            left = ring_span_edge(pixels, direction, threshold, seed_x, -1); // 测量主通道背向开口的一侧边界。
            right = ring_span_edge(pixels, direction, threshold, seed_x, 1); // 测量主通道朝向开口的一侧边界。
        open_right = right >= last_x - 1; // 开口一侧保留一像素余量给边界采样噪声。
        if (y <= 36 && left >= 35 && right >= middle_x + 12 && right <= 152 && pixels[(last_x - 1) * direction] > threshold) // 岛心远端要同时看见主通道与环岛侧支路。
        { // 定位支路靠近主通道的边界，确认暗缝位于两者之间。
            const int branch_left = ring_span_edge(pixels, direction, threshold, last_x - 1, -1); // 从开口一侧向岛心量支路宽度。
            split = branch_left - right >= 12 && branch_left <= last_x - 6; // 去掉零散暗点和过窄的边缘反光。
        } // 完成单行岛心暗缝检查。
        island_rows = split ? island_rows + 1 : 0; // 暗缝只累计相邻采样行。
        if (island_rows >= 3) island_ready = 1; // 连续三条暗缝才作为环岛接近提示。
        if (y >= 20 && y <= 46 && left >= 42 && right >= 112 && right <= 161) ++far_neck; // 确认远处仍有通道从岛旁接入。
        if (y >= 40 && y <= 104 && left <= 18 && right >= last_x - 5) // 识别连续横跨两侧的出口白带，允许车头居中或靠近出口时左侧略留余量。
        { // 横向白带必须连续，排除反光和零散的行。
            if (++wide_streak > wide_rows) wide_rows = wide_streak; // 保留完整横带的最长段。
        } // 完成连续出口白带统计。
        else wide_streak = 0; // 横向连通一旦断开，从下一段重新计数。
        if (y >= 54 && y <= 72 && left >= 30 && open_right) // 中段可见的环岛侧白路用于选取转向目标。
        { // 记录弧线实测外侧边界，后面向白路内部取中线。
            ++mid_open; // 统计可用中段采样行。
            mid_left_sum += left; // 累计同一条白路在开口对侧的边界。
        } // 完成中段开口证据提取。
        if (y >= 80 && y <= 92 && open_right) ++late_open; // 判断开口是否一直延伸到入口附近。
        if (y >= 78 && y <= 110) // 从前瞻区向近处跟踪开口对侧的同一条边界。
        { // 允许普通弯道上的边线平滑移动。
            if (left < 7) clear_streak = 0; // 贴屏或全白区没有可用的外侧边线。
            else if (clear_left < 7 || distance(left, clear_left) > 7) clear_streak = 1; // 边线突变时从当前行重新计算。
            else ++clear_streak; // 接上了前一条实测边线。
            clear_left = left; // 保存这一行位置以核对连续性。
            if (y >= 96 && clear_streak >= 8 && y - (clear_streak - 1) * ROW_STEP <= 86) clear_link = 1; // 连续段须跨过前瞻区和近处。
        } // 完成出口外侧边线连通性检查。
        if (y >= 100) // 近处签名区分直行进场、沿弧和出环后恢复。
        { // 核对底部是否仍只见一侧，或两边都已可见。
            if (open_right && left >= 12) ++near_open; // 开口临近车头才允许向环岛一侧转向。
            if (left >= 7 && right <= last_x - 6 && right - left >= 65) ++near_pairs; // 近处宽度合理且两边均可见时可作为恢复依据。
            if (left <= 6 && right <= last_x - 6 && right >= 132) ++near_left_open; // 近处背向开口的一侧出画，岛心侧边界仍可见。
        } // 完成近处入口、环内、出口通道统计。
        } // 结束本行处理块。
    } // 完成原图行扫描。
    observation->near_open = near_open; // 供控制层确认车头何时到达第一缺口。
    observation->near_pairs = near_pairs; // 供控制层确认越过第一缺口后岛心段重新闭合。
    if (wide_rows >= 8 && far_dark >= 3) // 出口须有连续横向白带和前方暗背景，居中到达出口时也能及时触发。
    { // 环岛状态机会在已有转向进度的情况下采用此目标。
        observation->cue = TRACK_RING_EXIT; // 只报告出口候选，保留原十字结果。
        observation->error = direction * 26; // 出口采用柔和偏置逐步转向，避免满额差速拐过头。
    } // 完成横向出口观测。
    else if (island_ready && near_pairs >= 3 && (mid_open >= 4 || near_open >= 4)) // 小半径环岛在高速下岛心与缺口同帧出现的行数偏少，适当放宽。
    { // 发现环岛时先继续沿当前主路接近。
        observation->cue = TRACK_RING_AHEAD; // 预告环岛，控制仍使用普通误差。
    } // 完成远处入口观测。
    else if (near_left_open >= 5 && mid_open >= 6 && late_open >= 4) // 环内通道从车头另一侧弯向开口。
    { // 用实际圆弧外侧边界与开口端估算白路中点。
        const int left = (mid_left_sum + mid_open / 2) / mid_open; // 平均中段弧线的外侧边界。
        observation->cue = TRACK_RING_INNER; // 本帧提供环内圆弧目标。
        observation->error = direction * ((left + last_x + 1) / 2 - middle_x); // 把圆弧目标换算为实际转向方向。
    } // 完成环内圆弧观测。
    else if (far_neck >= 4 && mid_open >= 8 && late_open >= 6 && near_open >= 6) // 开口连续延伸到车头后才报告入环点。
    { // 以中段白路边界为基准把目标放进环岛侧通道。
        const int left = (mid_left_sum + mid_open / 2) / mid_open; // 计算入口中段的实测外侧边界。
        observation->cue = TRACK_RING_ENTRY; // 控制层仍需此前已看到同侧岛心。
        observation->error = direction * (left + (last_x - left) * 2 / 3 - middle_x); // 按可见白路宽度选择入口瞄准点。
    } // 完成当前方向的环岛入口目标观测。
    else if (far_neck >= 4 && ((mid_open <= 2 && near_open >= 6) || // 岛心挡住中段，开口仅在近端可见。
            (mid_open >= 6 && late_open <= 2 && near_pairs >= 4))) // 或开口仍在前面，路边在中近段就收回。
    { // 两种画面都仍沿当前通道向前接近。
        observation->cue = TRACK_RING_APPROACH; // 只为此前看到岛心的状态延续接近证据。
    } // 完成接近阶段观测。
    else if (clear_link && near_pairs >= 4 && result->target_valid && result->cross == TRACK_CROSS_NONE) // 近处双边和通往前瞻的外侧边线均已恢复。
    { // 允许出口后继续跟踪一段带弯的正常通道。
        observation->cue = TRACK_RING_CLEAR; // 只有出环阶段使用恢复判据。
        observation->error = result->error; // 恢复原图坐标中的普通循迹目标。
    } // 完成出环后通道观测。
} // 完成环岛单帧视觉观测。

static int cross_band_row(const unsigned char *pixels, int threshold) // 检查一行是否有横跨画面的连续白带。
{ // 开始检查横向连通性。
    int x; // 遍历两侧容差之间的像素。
    int dark = 0; // 允许和普通扫描一样的两像素暗点。
    if (pixels[CROSS_SIDE_MARGIN] <= threshold || pixels[TRACK_WIDTH - 1 - CROSS_SIDE_MARGIN] <= threshold) return 0; // 两端都必须有亮区。
    for (x = CROSS_SIDE_MARGIN + 1; x < TRACK_WIDTH - 1 - CROSS_SIDE_MARGIN; ++x) // 检查两个亮端之间是否连通。
    { // 累计暗像素的连续长度。
        dark = pixels[x] <= threshold ? dark + 1 : 0; // 遇到亮像素时结束暗点。
        if (dark > 2) return 0; // 较宽暗裂缝意味着这不是一条连通白带。
    } // 完成当前行检测。
    return 1; // 这一行同时向两侧打开。
} // 完成白带检查。

static int cross_anchor(const unsigned char *image, int threshold, int from, int step, int expected, track_row_t *anchor) // 从白带边沿往外找连续通道。
{ // 开始查找入口或出口的中线参考点。
    int y, count = 0, sum_x = 0, sum_y = 0; // 保存扫描位置及连续行的中线坐标总和。
    int last_x = 0, sides = 0; // 保存上一行的中点和可见边组合。
    const int exit_side = step < 0; // 向远处扫描时启用出口宽度限制。
    const int search_rows = exit_side ? CROSS_EXIT_SEARCH : CROSS_ANCHOR_SEARCH; // 出口允许跨过仍在收窄的白带。
    const int search_radius = exit_side ? CROSS_EXIT_SEARCH_RADIUS : 49; // 出口在画面内可能因视角而横向偏移。
    for (y = from; y >= LAST_Y && y <= FIRST_Y && distance(y, from) <= search_rows; y += step) // 在白带附近寻找连续通道。
    { // 开始匹配一条正常通道扫描行。
        track_row_t row; // 保存本行边界与中心。
        const int width = clamp(144 - (FIRST_Y - y) * 3 / 2, 36, TRACK_WIDTH); // 单边贴屏时按近宽远窄给出中心初估。
        const int max_span = exit_side ? clamp(width + CROSS_EXIT_WIDTH_MARGIN, CROSS_EXIT_WIDTH_FLOOR, CROSS_EXIT_MAX_WIDTH) : TRACK_WIDTH; // 按前瞻位置排除尚未收窄的亮区。
        int visible; // 记录本行能看到哪一侧边界。
        if (find_row(image + y * TRACK_WIDTH, threshold, expected, width, 0,
                exit_side ? CROSS_EXIT_MIN_WIDTH : MIN_RUN, max_span, &row) != 1 || // 只让较窄且可连续跟踪的出口参与竞争。
                distance(row.center, expected) > search_radius || // 排除远离当前通行方向的亮区。
                (row.left >= 0 && row.right >= 0 && row.right - row.left < 22)) // 跳过过窄的侧支路。
        { // 当前行不足以作为连续参考。
            count = 0; // 从下一条有效行重新累计。
            continue; // 继续检查下一行。
        } // 完成候选行过滤。
        visible = (row.left >= 0 ? 1 : 0) | (row.right >= 0 ? 2 : 0); // 编码左边、右边和双边。
        if (count == 0 || visible != sides || distance(row.center, last_x) > 5) // 要求中线连续且保持同一组可见边。
        { // 发现新的短段时从本行重新开始。
            count = 0; // 清空上一段的连续计数。
            sum_x = sum_y = 0; // 清空上一段的坐标和。
        } // 完成短段重置。
        sides = visible; // 留给下一条扫描行对比。
        last_x = row.center; // 保存本行中点。
        sum_x += row.center; // 累加横坐标。
        sum_y += y; // 累加行坐标。
        if (++count == CROSS_ANCHOR_ROWS) // 满足连续性后取平均。
        { // 返回入口或出口的参考点。
            *anchor = row; // 保留可见边组合供两端核对。
            anchor->center = (sum_x + count / 2) / count; // 平均横坐标以减小像素跳动。
            anchor->y = sum_y / count; // 保存连续段的平均位置。
            return 1; // 找到可用参考点。
        } // 完成当前参考点。
    } // 完成附近通道搜索。
    return 0; // 当前方向找不到可靠参考。
} // 完成通道参考搜索。

static void detect_cross(const unsigned char *image, track_result_t *result, int cross_hint_x) // 用原图和上一帧通行方向寻找十字出口。
{ // 开始提取本帧十字几何。
    int y; // 从下到上扫描白带。
    int rows = 0, near_y = 0, far_y = 0; // 保存首段足够长的白带范围。
    int passage, near_x; // 分别保存是否已在白带内和入口横坐标。
    track_row_t near, far; // 保存白带前后可见通道的参考点。
    for (y = FIRST_Y; y >= LAST_Y; y -= ROW_STEP) // 检查首段连续横向白带。
    { // 开始检查一条扫描行。
        if (cross_band_row(image + y * TRACK_WIDTH, result->threshold)) // 白带需要在这一行同时到达两边。
        { // 将本行计入当前连续段。
            if (rows++ == 0) near_y = y; // 保存这一段白带最靠近车头的行。
            far_y = y; // 更新这一段白带的最远行。
        } // 完成本行记录。
        else if (rows >= ROAD_WIDE_MIN_ROWS) break; // 找到完整白带后从远端查出口。
        else rows = 0; // 偶发的横向亮行不足以触发。
    } // 完成白带扫描。
    if (rows < ROAD_WIDE_MIN_ROWS) return; // 直接使用原图横向白带的连续长度。
    passage = near_y >= FIRST_Y - 2 * ROW_STEP; // 白带已触及车头时只允许作为续行证据。
    if (passage) result->cross = TRACK_CROSS_BLOCKED; // 白带已到车头时必须找到可靠出口，才可继续。
    if (far_y == LAST_Y) return; // 出口必须处在可扫描的视野内。
    if (!passage && !cross_anchor(image, result->threshold, near_y + ROW_STEP, ROW_STEP, TRACK_WIDTH / 2, &near)) return; // 进入前必须有可靠入口。
    near_x = passage ? (cross_hint_x >= 0 ? cross_hint_x : TRACK_WIDTH / 2) : near.center; // 优先用本趟已确认的通行方向选出口。
    if (!cross_anchor(image, result->threshold, far_y - ROW_STEP, -ROW_STEP, near_x, &far)) return; // 没有出口证据时拒绝补线。
    if (!passage && (distance(near_x, far.center) > CROSS_ALIGNMENT || // 拒绝横向明显偏离的出口。
            ((near.left < 0 || far.left < 0) && (near.right < 0 || far.right < 0)))) return; // 单边场景至少有共同可见的一侧。
    if (passage) near_x = far.center; // 车头位于白带时用当前可见出口提供直行目标。
    result->cross = passage ? TRACK_CROSS_PASSAGE : TRACK_CROSS_ENTRY; // 输出证据，由控制层确认能否续行。
    result->cross_near_y = near_y; // 保存白带近端供屏幕绘制。
    result->cross_far_y = far_y; // 保存白带远端供屏幕绘制。
    if (passage) near.y = near_y; // 没有入口参考时使用白带近端位置。
    result->cross_near_x = near_x + (far.center - near_x) * (near.y - near_y) / (near.y - far.y); // 沿入口至出口连线取近端位置。
    result->cross_far_x = near_x + (far.center - near_x) * (near.y - far_y) / (near.y - far.y); // 沿同一条线取远端位置。
    y = clamp(CROSS_LOOK_Y, far_y, near_y); // 取最接近前瞻行的白带位置。
    result->cross_error = near_x + (far.center - near_x) * (near.y - y) / (near.y - far.y) - TRACK_WIDTH / 2; // 转换为给控制使用的中线偏差。
} // 完成本帧十字几何检查。

void track_vision_process_guided(const unsigned char *image, track_result_t *result, int cross_hint_x) // 提取赛道并在十字内沿已确认方向搜索。
{ // 开始处理一帧。
    int center = TRACK_WIDTH / 2; // 从画面中央开始寻找靠近车头的赛道。
    int width = 24 + FIRST_Y; // 缺少双边证据时按实测透视路宽给初值。
    int slope = 0; // 保存中心每个扫描步向左或向右的像素变化。
    int width_y = -1; // 首次同时看到两侧边界前没有有效的宽度测量。
    int width_delta = -3; // 远处赛道通常在画面上更窄，单位为每两个图像行的像素变化。
    int gap = 0; // 记录连续没有可用边界的扫描行数。
    int wide_streak = 0; // 记录连续的宽亮区行数。
    int near_wide = 0; // 保存近处区域的最长连续宽区。
    int ahead_wide = 0; // 保存前方区域的最长连续宽区。
    int last_measured_y = -1; // 保存上一条有可见边界的扫描行。
    int last_measured_x = center; // 保存上一条可见边界对应的中心。
    int sum = 0, weight = 0, reliable = 0; // 保存目标区域的加权中心和可见行数。
    int near_sum = 0, near_weight = 0, near_reliable = 0; // 前瞻区出画时用车头近处实测行兜底。
    int y; // 按行从近到远遍历画面。
    int near_rows = 0; // 统计车头附近连续有边可见的扫描行。
    int zebra_rows = 0; // 统计命中起终点斑马线的扫描行数。
    result->row_count = 0; // 清空上次的扫描结果。
    result->target_valid = 0; // 检出足够证据前不输出可用误差。
    result->error = 0; // 无有效目标时误差字段为零。
    result->wide_rows = 0; // 清空上次的宽区提示。
    result->steering_bend = 0; // 在本帧确认目标后才更新转向所用弯曲量。
    result->road_now = TRACK_ROAD_UNKNOWN; // 缺少新证据时近处路段为未知。
    result->road_ahead = TRACK_ROAD_UNKNOWN; // 缺少新证据时前方路段为未知。
    result->cross = TRACK_CROSS_NONE; // 每次重新从当前帧提取十字几何。
    result->cross_near_clear = 0; // 只有完整的近处连续边才可用来退出十字。
    result->ring[TRACK_RING_LEFT].cue = TRACK_RING_NONE; // 左环证据不足时保持未知。
    result->ring[TRACK_RING_LEFT].error = 0; // 清除上一帧的左环偏差。
    result->ring[TRACK_RING_LEFT].near_open = 0; // 清除上一帧左环近处敞开行数。
    result->ring[TRACK_RING_LEFT].near_pairs = 0; // 清除上一帧左环近处闭合行数。
    result->ring[TRACK_RING_RIGHT].cue = TRACK_RING_NONE; // 右环证据不足时保持未知。
    result->ring[TRACK_RING_RIGHT].error = 0; // 清除上一帧的右环偏差。
    result->ring[TRACK_RING_RIGHT].near_open = 0; // 清除上一帧右环近处敞开行数。
    result->ring[TRACK_RING_RIGHT].near_pairs = 0; // 清除上一帧右环近处闭合行数。
    result->threshold = threshold_for_frame(image); // 根据本帧照明重新估计亮暗分界。
    if (result->threshold < 0) return; // 本帧灰度反差不足，直接返回。
    for (y = FIRST_Y; y >= LAST_Y; y -= ROW_STEP) // 从近处开始，沿上一行方向向前追踪。
    { // 开始处理当前行。
        track_row_t row; // 暂存该行的边界和中点。
        int match; // 保存当前行的匹配类型。
        int predicted = clamp(center + slope, 0, TRACK_WIDTH - 1); // 将预测中线限制在画面内。
        int predicted_width = width_y < 0 ? clamp(24 + y, 36, TRACK_WIDTH) :
                clamp(width + ((width_y - y) / ROW_STEP) * width_delta,
                14, TRACK_WIDTH); // 未见双边时按实测透视公式估计，见双边后沿用实测变化。
        row.y = y; // 记录行坐标供 IPS 或电脑画点。
        if (find_zebra_row(image + y * TRACK_WIDTH, result->threshold, predicted, predicted_width, width_y >= 0, &row))
        {
            match = 1;
            ++zebra_rows;
        }
        else
        {
            match = find_row(image + y * TRACK_WIDTH,
                    result->threshold,
                    predicted, predicted_width, width_y >= 0, MIN_RUN, TRACK_WIDTH, &row); // 普通逐行扫描沿用原来的宽度范围。
        }
        if (match == 1) // 本行找到至少一侧可见边界。
        { // 开始用实测边界更新预测。
            int step = last_measured_y < 0 ? 0 :
                    clamp((row.center - last_measured_x) * ROW_STEP / (last_measured_y - y), -10, 10);
            // 平均单步位移，跨缺口时按实际间隔换算。
            slope = (slope + step) / 2; // 平滑相邻行中线的小幅波动。
            last_measured_y = y; // 保存本次测量所在行。
            last_measured_x = row.center; // 保存实测或由单边估计的中心。
            if (row.edges == 2) // 只有双边可信时才能更新宽度模型。
            { // 开始更新宽度。
                int measured_width = row.right - row.left + 1; // 计算两条可见边之间的距离。
                if (width_y >= 0) width_delta = (2 * width_delta +
                        clamp((measured_width - width) * ROW_STEP / (width_y - y), -9, 3)) / 3;
                // 用新旧两点平滑更新宽度变化率。
                width = measured_width; // 保存最近的双边宽度。
                width_y = y; // 记录该宽度对应的行坐标。
            } // 结束宽度更新。
            gap = 0; // 本行重新取得了边界证据。
            wide_streak = 0; // 当前连续宽区结束。
        } // 完成实测分支。
        else // 在十字宽区或边界暂时丢失时用入场方向补中线。
        { // 开始外推分支。
            gap++; // 累计连续外推行数。
            wide_streak = match == 2 ? wide_streak + 1 : 0; // 将宽区与普通缺失区分开计数。
            if (wide_streak > result->wide_rows) result->wide_rows = wide_streak; // 记录最长连续宽区，供诊断观察。
            if (y >= ROAD_SPLIT_Y && wide_streak > near_wide) near_wide = wide_streak; // 保留车头附近宽区的最大长度。
            if (y < ROAD_SPLIT_Y && wide_streak > 0) // 为前方宽区扣除跨区的近处扫描行。
            { // 开始记录前方的实际跨度。
                const int rows_in_ahead = (ROAD_SPLIT_Y - y) / ROW_STEP; // 计算从前方区域起点扫过的行数。
                const int local_streak = wide_streak < rows_in_ahead ? wide_streak : rows_in_ahead; // 只记录当前区域内的连续行。
                if (local_streak > ahead_wide) ahead_wide = local_streak; // 更新前方最大跨度。
            } // 完成前方宽区记录。
            if (last_measured_y < 0 && gap > MAX_GAP) continue;
            // 近处无边界时继续找远处，但不无限绘制预测点。
            if (gap > (match == 2 ? MAX_WIDE_GAP : MAX_GAP)) break;
            // 宽区允许更长的短距外推，其他缺失按普通限制退出。
            row.center = predicted; // 沿进场方向保留预测目标。
            row.left = TRACK_NO_EDGE; // 本行没有可以确认的左边界。
            row.right = TRACK_NO_EDGE; // 本行没有可以确认的右边界。
            row.edges = 0; // 上层可以把外推点画成不同颜色。
        } // 完成外推分支。
        result->rows[result->row_count++] = row; // 保存本行供显示和后续策略使用。
        if (y >= 96 && !result->cross_near_clear) // 只用靠近车头的扫描行判断是否已出十字。
        { // 检查常规边线是否连续。
            near_rows = row.edges > 0 ? near_rows + 1 : 0; // 宽区和外推行中断计数。
            if (near_rows >= 4) result->cross_near_clear = 1; // 连续四行提供恢复普通巡线的依据。
        } // 完成退出证据统计。
        center = row.center; // 以本行中心预测下一行。
        if (y >= 68 && y <= 100 && row.edges > 0) // 用中近处有边界证据的行计算转向误差。
        { // 开始累积目标位置。
            int w = row.edges * (18 - distance(y, 82)); // 让双边测量及靠近前瞻行的点权重更大。
            sum += w * center; // 汇总横向位置。
            weight += w; // 汇总同一批样本的权重。
            reliable++; // 累计有边界证据的行数。
        } // 结束目标累积。
        else if (y > 100 && row.edges > 0) // 急弯中前瞻区出画时，保留车头近处实测行做兜底。
        { // 近处证据只在没有前瞻样本时参与，避免影响正常弯道。
            int w = row.edges; // 近处各行等权，只用于补足行数。
            near_sum += w * center; // 汇总近处横向位置。
            near_weight += w; // 汇总近处权重。
            near_reliable++; // 累计近处实测行数。
        } // 结束近处兜底累计。
    } // 完成所有扫描行的处理。
    if (reliable >= 4 && weight > 0) // 至少有四条可信扫描行才认可误差。
    { // 开始输出有效目标。
        result->error = (sum + weight / 2) / weight - TRACK_WIDTH / 2; // 将目标位置换算成相对画面中心的偏差。
        result->target_valid = 1; // 标记本帧已找到可靠目标。
        measure_bend(result, 104, 96, 20, &result->steering_bend); // 沿用原控制的采样位置和有效条件。
    } // 完成有效目标输出。
    else if (reliable + near_reliable >= 4 && weight + near_weight > 0) // 远端出画但近处仍可见赛道。
    { // 用车头近处行兜底，避免急弯贴边单帧丢线直接停机。
        result->error = (sum + near_sum + (weight + near_weight) / 2) / (weight + near_weight) - TRACK_WIDTH / 2; // 合并近远样本输出偏差。
        result->target_valid = 1; // 标记本帧仍可循迹。
    } // 完成近处兜底输出。
    if (zebra_rows >= ZEBRA_MIN_ROWS) // 识别到起终点斑马线时直接当作直线全速冲过，禁止弯道/十字/环岛误判减速。
    {
        result->road_now = TRACK_ROAD_STRAIGHT;
        result->road_ahead = TRACK_ROAD_STRAIGHT;
        result->wide_rows = 0;
        result->steering_bend = 0;
        return;
    }
    result->road_now = classify_road(result, 112, 104, 16, near_wide); // 先判断靠近车头的可见路段。
    result->road_ahead = classify_road(result, 88, 80, 12, ahead_wide); // 再估计前方的可见路段。
    detect_cross(image, result, cross_hint_x); // 直接检查横向白带并寻找收窄后的出口。
    if (cross_hint_x < 0 && result->cross == TRACK_CROSS_NONE && result->wide_rows < 2 &&
            result->road_now != TRACK_ROAD_WIDE && result->road_ahead != TRACK_ROAD_WIDE) // 有十字证据或已出现横向宽带时不再让 S 弯劫持普通循迹。
    { // S 弯太靠近相机时，画面底部可能形成假的十字白带。
        detect_s_bend(result); // 近端出画时仍可用同一条边线确认并跟踪 S 弯。
        if (result->road_now == TRACK_ROAD_S_BEND) result->cross = TRACK_CROSS_NONE; // 有连续反弯实测边线时撤销未确认的十字续行候选。
    } // 完成反弯与近端白带的区分。
    detect_ring(image, result, TRACK_RING_LEFT); // 在原图中按左环方向采样，独立报告观测。
    detect_ring(image, result, TRACK_RING_RIGHT); // 按同一判据提取右环观测，交由控制层仲裁。
} // 结束单帧循迹处理。

void track_vision_process(const unsigned char *image, track_result_t *result) // 保留独立单帧识别入口。
{ // 在没有跨帧提示时执行视觉识别。
    track_vision_process_guided(image, result, TRACK_NO_EDGE); // 独立回放从本帧的通道证据判断。
} // 完成单帧识别。
