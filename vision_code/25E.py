#导入所需库：时间、数学运算、K210媒体库、串口、GPIO映射库
import time, math
from media.sensor import *    # 摄像头传感器库
from media.display import *   # 屏幕显示库
from media.media import *     # 媒体管理器
from machine import UART, FPIOA  # 串口、引脚映射

# --------------------------- 硬件初始化 ---------------------------
lcd_width = 800       # LCD屏幕宽度
lcd_height = 480      # LCD屏幕高度

# 串口初始化（用于发送目标坐标给下位机/单片机）
fpioa = FPIOA()
fpioa.set_function(11, FPIOA.UART2_TXD)  # 引脚11映射为UART2发送
fpioa.set_function(12, FPIOA.UART2_RXD)  # 引脚12映射为UART2接收
uart = UART(UART.UART2, baudrate=115200, bits=UART.EIGHTBITS, parity=UART.PARITY_NONE, stop=UART.STOPBITS_ONE)

# 摄像头初始化
sensor = Sensor(width=1920, height=1080)  # 初始最大分辨率
sensor.reset()                            # 复位传感器
sensor.set_framesize(width=320, height=240)  # 设置实际分辨率（保证帧率）
sensor.set_pixformat(Sensor.RGB565)         # 设置图像格式为RGB565

# 屏幕显示初始化
Display.init(Display.ST7701, width=lcd_width, height=lcd_height, to_ide=True)
MediaManager.init()  # 媒体系统初始化
sensor.run()         # 启动摄像头

# --------------------------- 配置参数 ---------------------------
# 动态阈值参数（用于二值化处理）
THRESHOLD_ADAPTIVE = True       # 开启自适应阈值
DEFAULT_THRESHOLD = 125         # 自适应失败时使用的默认阈值
MIN_AREA = 700                  # 检测目标最小面积
MAX_AREA = 120000               # 检测目标最大面积
MIN_ASPECT_RATIO = 0.2          # 目标最小宽高比
MAX_ASPECT_RATIO = 5.0          # 目标最大宽高比
MIN_EDGE_LENGTH = 20            # 矩形最小边长
MAX_EDGE_RATIO = 5.0            # 矩形最大边长比例

# 运动跟踪参数（控制跟踪流畅度和灵敏度）
SMOOTHING_FACTOR = 0.58         # 坐标平滑系数，值越大越平滑
CONFIDENCE_THRESHOLD = 3        # 目标置信度阈值，大于则判定为有效跟踪
TRACKING_WINDOW = 78            # 跟踪窗口大小，允许目标快速移动
PREDICTION_WEIGHT = 0.43        # 运动预测权重

# --------------------------- 状态变量 ---------------------------
# 跟踪目标类：存储目标的角点、中心、置信度、运动速度等信息
class TrackedObject:
    def __init__(self):
        self.corners = None       # 矩形四个角点坐标
        self.center = (0, 0)      # 目标中心点坐标
        self.confidence = 0       # 目标置信度（连续检测到次数）
        self.velocity = (0, 0)    # 目标运动速度 (dx, dy)
        self.prev_centers = []    # 历史中心点列表，用于运动预测
        self.max_history = 3      # 最多保存3帧历史位置

    def update_velocity(self, new_center):
        """更新目标运动速度，保存历史位置"""
        # 计算当前帧与上一帧的位移差
        if self.center != (0, 0):
            dx = new_center[0] - self.center[0]
            dy = new_center[1] - self.center[1]
            # 平滑速度变化，避免抖动
            self.velocity = (
                self.velocity[0] * 0.5 + dx * 0.5,
                self.velocity[1] * 0.5 + dy * 0.5
            )

        # 保存历史中心点，超过最大长度则删除最早的
        self.prev_centers.append(new_center)
        if len(self.prev_centers) > self.max_history:
            self.prev_centers.pop(0)

        self.center = new_center  # 更新当前中心

    def predict_position(self):
        """根据运动速度预测目标下一帧位置"""
        if len(self.prev_centers) < 2:
            return self.center  # 数据不足，直接返回当前位置

        # 基于速度计算预测坐标
        predicted_x = self.center[0] + self.velocity[0] * PREDICTION_WEIGHT
        predicted_y = self.center[1] + self.velocity[1] * PREDICTION_WEIGHT
        return (predicted_x, predicted_y)

# 创建跟踪对象实例
tracked_rect = TrackedObject()

# --------------------------- 工具函数 ---------------------------
def uart_send(x):
    """
    串口发送固定帧格式
    帧结构：0xAA(帧头) + 高8位 + 低8位 + 校验和 + 0x55(帧尾)
    校验和 = (高8位 + 低8位) & 0xFF （取低8位）
    """
    # 拆分高8位、低8位
    high_byte = (x >> 8) & 0xFF
    low_byte = x & 0xFF

    # 计算校验和
    checksum = (high_byte + low_byte) & 0xFF

    # 组装完整帧并发送
    frame = bytes([0xAA, high_byte, low_byte, checksum, 0x55])
    uart.write(frame)

def calculate_distance(p1, p2):
    """计算两点之间的欧氏距离"""
    return math.sqrt((p2[0] - p1[0])**2 + (p2[1] - p1[1])** 2)

def calculate_center(points):
    """计算一组点的中心点"""
    if not points:
        return (0, 0)
    sum_x = sum(p[0] for p in points)
    sum_y = sum(p[1] for p in points)
    return (sum_x / len(points), sum_y / len(points))

def calculate_area(corners):
    """用 shoelace 公式计算四边形面积"""
    area = 0
    for i in range(4):
        x1, y1 = corners[i]
        x2, y2 = corners[(i+1) % 4]
        area += (x1 * y2 - x2 * y1)
    return abs(area) / 2

def adaptive_threshold(gray_img):
    """自适应二值化：根据画面亮度自动调整阈值，兼容不同光线环境"""
    try:
        # 获取图像亮度统计
        stats = gray_img.statistics()
        if stats:
            # 取平均亮度作为基础阈值
            mean_brightness = stats.mean() if hasattr(stats, 'mean') else stats[2]
            threshold = int(mean_brightness) - 10
            # 限制阈值范围，避免异常
            return gray_img.binary([(0, max(30, min(200, threshold)))])
    except:
        pass  # 出错则使用默认阈值

    # 自适应失败，返回默认阈值二值化图像
    return gray_img.binary([(0, DEFAULT_THRESHOLD)])

def is_near_prediction(center, prediction, window):
    """判断目标中心是否在预测位置的跟踪窗口内"""
    return calculate_distance(center, prediction) < window

def iou(rect1, rect2):
    """计算两个矩形的交并比，用于目标匹配"""
    def get_bbox(corners):
        x = [p[0] for p in corners]
        y = [p[1] for p in corners]
        return (min(x), min(y), max(x), max(y))

    b1 = get_bbox(rect1)
    b2 = get_bbox(rect2)

    inter_x1 = max(b1[0], b2[0])
    inter_y1 = max(b1[1], b2[1])
    inter_x2 = min(b1[2], b2[2])
    inter_y2 = min(b1[3], b2[3])

    if inter_x1 >= inter_x2 or inter_y1 >= inter_y2:
        return 0.0

    inter_area = (inter_x2 - inter_x1) * (inter_y2 - inter_y1)
    area1 = (b1[2] - b1[0]) * (b1[3] - b1[1])
    area2 = (b2[2] - b2[0]) * (b2[3] - b2[1])

    return inter_area / (area1 + area2 - inter_area)

def is_valid_rect(corners):
    """筛选有效矩形：过滤掉不符合尺寸、比例的图形"""
    if len(corners) != 4:
        return False

    # 计算四条边长度
    edges = [
        calculate_distance(corners[0], corners[1]),
        calculate_distance(corners[1], corners[2]),
        calculate_distance(corners[2], corners[3]),
        calculate_distance(corners[3], corners[0])
    ]

    # 过滤过小边
    if any(e < MIN_EDGE_LENGTH for e in edges):
        return False

    # 对边比例检查
    ratio1 = edges[0] / max(edges[2], 0.1)
    ratio2 = edges[1] / max(edges[3], 0.1)
    if not (0.5 < ratio1 < 2.0 and 0.5 < ratio2 < 2.0):
        return False

    # 最大/最小边长比例检查
    max_e = max(edges)
    min_e = min(edges)
    if max_e / min_e > MAX_EDGE_RATIO:
        return False

    # 面积检查
    area = calculate_area(corners)
    if not (MIN_AREA < area < MAX_AREA):
        return False

    # 宽高比检查
    x = [p[0] for p in corners]
    y = [p[1] for p in corners]
    width = max(x) - min(x)
    height = max(y) - min(y)
    aspect_ratio = width / max(height, 0.1)
    if not (MIN_ASPECT_RATIO < aspect_ratio < MAX_ASPECT_RATIO):
        return False

    return True  # 全部通过则为有效矩形

def sort_corners(corners):
    """对矩形四个角点进行排序：左上→右上→右下→左下"""
    if len(corners) != 4:
        return corners

    corners_list = list(corners)
    corners_list.sort(key=lambda p: p[0] + p[1])
    top_left = corners_list[0]

    remaining = corners_list[1:]
    remaining.sort(key=lambda p: p[0] - p[1])

    if len(remaining) >= 3:
        top_right, bottom_left, bottom_right = remaining[:3]
        return [top_left, top_right, bottom_right, bottom_left]
    else:
        return corners_list

def smooth_corners(new_corners, old_corners, factor):
    """平滑角点坐标，减少画面抖动"""
    if old_corners is None:
        return new_corners

    smoothed = []
    for (nx, ny), (ox, oy) in zip(new_corners, old_corners):
        smoothed_x = ox + (nx - ox) * factor
        smoothed_y = oy + (ny - oy) * factor
        smoothed.append((smoothed_x, smoothed_y))
    return smoothed

# --------------------------- 主循环 ---------------------------
clock = time.clock()  # 用于计算帧率
while True:
    clock.tick()      # 开始计时
    img = sensor.snapshot()  # 获取一帧图像

    # 图像预处理：灰度化 + 中值滤波去噪
    gray_img = img.to_grayscale()
    gray_img.median(1)  # 中值滤波去除运动噪声

    # 二值化处理（自适应/默认阈值）
    if THRESHOLD_ADAPTIVE:
        binary_img = adaptive_threshold(gray_img)
    else:
        binary_img = gray_img.binary([(0, DEFAULT_THRESHOLD)])

    # 检测所有矩形候选目标
    candidate_rects = []
    prediction = tracked_rect.predict_position()  # 获取目标预测位置

    # 遍历检测到的矩形
    for r in binary_img.find_rects(threshold=10000):
        corners = r.corners()
        if is_valid_rect(corners):  # 只保留有效矩形
            center = calculate_center(corners)
            area = calculate_area(corners)

            # 给候选目标打分：跟踪中→靠近预测位置优先；未跟踪→面积大优先
            if tracked_rect.confidence > 0:
                dist_score = 1.0 / (1.0 + calculate_distance(center, prediction))
                score = dist_score * 0.7 + (area / 10000) * 0.3
            else:
                score = area

            candidate_rects.append((corners, area, score, center))

    # 选出分数最高的最佳目标
    best_rect = None
    best_center = None
    if candidate_rects:
        candidate_rects.sort(key=lambda x: x[2], reverse=True)
        best_rect = candidate_rects[0][0]
        best_center = candidate_rects[0][3]

    # 更新跟踪状态
    if best_rect is not None:
        # 如果目标远离预测位置，降低置信度
        if tracked_rect.confidence > 0 and not is_near_prediction(
                best_center, prediction, TRACKING_WINDOW):
            tracked_rect.confidence = max(0, tracked_rect.confidence - 1)
        else:
            # 正常跟踪：角点排序 + 平滑处理
            sorted_corners = sort_corners(best_rect)
            if tracked_rect.corners is not None:
                smoothed_corners = smooth_corners(
                    sorted_corners, tracked_rect.corners, SMOOTHING_FACTOR
                )
                tracked_rect.corners = smoothed_corners
            else:
                tracked_rect.corners = sorted_corners

            # 更新位置、速度、置信度
            tracked_rect.update_velocity(best_center)
            tracked_rect.confidence += 1

    else:
        # 未检测到目标，置信度衰减
        tracked_rect.confidence = max(0, tracked_rect.confidence - 1)

    # 置信度达标 → 绘制跟踪结果 + 发送坐标
    if tracked_rect.confidence >= CONFIDENCE_THRESHOLD:
        # 绘制预测位置（黄色圆圈）
        pred_x, pred_y = tracked_rect.predict_position()
        img.draw_circle(int(pred_x), int(pred_y), 8, color=(255, 255, 0), thickness=1, fill=False)

        # 串口发送目标X坐标 + 打印调试
        uart_send(int(tracked_rect.center[0]))
        print("center:{}".format(int(tracked_rect.center[0])))

        # 绘制目标矩形（绿色）
        corners = tracked_rect.corners
        for i in range(4):
            x1, y1 = int(corners[i][0]), int(corners[i][1])
            x2, y2 = int(corners[(i+1) % 4][0]), int(corners[(i+1) % 4][1])
            img.draw_line(x1, y1, x2, y2, color=(0, 255, 0), thickness=2)

        # 绘制目标中心点（蓝色）
        img.draw_circle(
            int(tracked_rect.center[0]),
            int(tracked_rect.center[1]),
            5, color=(0, 0, 255), thickness=2
        )

        # 绘制运动速度向量（紫色）
        vel_x = int(tracked_rect.center[0] + tracked_rect.velocity[0])
        vel_y = int(tracked_rect.center[1] + tracked_rect.velocity[1])
        img.draw_line(
            int(tracked_rect.center[0]), int(tracked_rect.center[1]),
            vel_x, vel_y,
            color=(255, 0, 255), thickness=2
        )

    # 显示状态信息
    fps = clock.fps()
    status = "Tracking" if tracked_rect.confidence >= CONFIDENCE_THRESHOLD else "Searching"
    # 屏幕绘制X坐标（放大10倍显示）
    img.draw_string_advanced(10, 10, 25, f"X: {tracked_rect.center[0]*10} ",color = (0,255,0))
#    img.draw_string_advanced(10, 45, 25, f"FPS: {fps:.1f}", color=(255, 0, 0))
    # 将图像显示到LCD屏幕中央
    Display.show_image(
        img,
        x=round((lcd_width - sensor.width())/2),
        y=round((lcd_height - sensor.height())/2)
    )

    # 置信度归零，重置跟踪器
    if tracked_rect.confidence <= 0:
        tracked_rect = TrackedObject()
