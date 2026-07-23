
import sensor
import gc
import display
from pyb import Pin, Timer
from pid import PID
import math

Board = False  # 普通版本
if gc.mem_free() > 4000000:  # PLUS版本
    Board = True

# 设置P1为底盘舵机，P9为俯仰角舵机
p1 = Pin('P1', Pin.OUT_PP)
p9 = Pin('P9', Pin.OUT_PP)
detect_count = 0
cx_0=80
cy_0=64

White=(255,255,255)
Black=(0,0,0)
Red=(255,0,0)
Green=(0,255,0)
Blue=(0,0,255)

RECT_THRESHOLD = 10000
error_threshold = 2

# A4纸原生比例：210/297≈0.709（竖放）、297/210≈1.414（横放）
# 优化：同时支持横/竖放，且放宽比例误差
A4_RATIO_LIST = [210/297, 297/210]  # 竖放/横放比例
RATIO_ERR = 0.27  # 比例误差从0.2放宽到0.4，允许更大偏差
MIN_AREA = 800   # 最小面积从800降低到500，识别更小的A4纸
MAX_AREA = 15000 # 最大面积从15000提高到20000，识别更大的A4纸
MAX_ANGLE = 45   # 允许的最大倾斜角度（度）

pan_pid = PID(p=0.18, i=0, imax=90)
tilt_pid = PID(p=0.13, i=0, imax=90)

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QQVGA)
sensor.set_auto_whitebal(False)
sensor.set_auto_gain(False)
sensor.set_auto_exposure(False)
sensor.skip_frames(50)
lcd = display.SPIDisplay()
pan_angle = 10.0
tilt_angle = 90.0
pan_angle_limit = [0, 180.0]
tilt_angle_limit = [80, 125.0]

# 扫射相关参数
scan_dir = 1  # 扫射方向：1=向右（角度增大），-1=向左（角度减小）
scan_step = 1.8  # 每次扫射的步长（角度），可根据需求调整
scan_speed_delay = 1  # 扫射速度控制（循环间隔），值越小扫得越快
scan_counter = 0  # 扫射计数器，控制步长触发频率

# 目标锁定相关变量
locked_target = None  # 锁定的目标（存储矩形区域和中心坐标）
LOCK_LOST_FRAMES = 10  # 连续多少帧丢失目标后，解除锁定
lost_frame_count = 0   # 丢失目标的帧数计数器

#P1 PWM
p1_tim_pluse = Timer(12)
p1_tim_main = Timer(13, freq=50)
def P1_ISR0(t):
    p1.low()
    p1_tim_pluse.deinit()
def P1_ISR(t):
    psr = int(pan_angle*1000/9+5000) - 1
    p1.high()
    p1_tim_pluse.init(prescaler=psr, period=23)
    p1_tim_pluse.callback(P1_ISR0)
p1_tim_main.callback(P1_ISR)

#P9 PWM
p9_tim_pluse = Timer(14)
p9_tim_main = Timer(15, freq=50)
def P9_ISR0(t):
    p9.low()
    p9_tim_pluse.deinit()
def P9_ISR(t):
    psr = int(tilt_angle*1000/9+5000) - 1
    p9.high()
    p9_tim_pluse.init(prescaler=psr, period=23)
    p9_tim_pluse.callback(P9_ISR0)
p9_tim_main.callback(P9_ISR)

# 优化后的A4纸筛选函数（支持倾斜、横/竖放）
def is_a4_paper(r):
    # 1. 面积筛选（放宽范围）
    area = r.w() * r.h()
    if not MIN_AREA <= area <= MAX_AREA:
        return False

    # 2. 计算矩形的倾斜角度（基于四个角点）
    corners = r.corners()
    # 取第一条边（左上角→右上角）计算角度
    x0, y0 = corners[0]
    x1, y1 = corners[1]
    # 计算边的水平夹角（弧度转角度）
    if x1 - x0 == 0:  # 垂直边
        angle = 90
    else:
        angle = math.degrees(math.atan(abs(y1 - y0) / abs(x1 - x0)))
    # 倾斜角度不能超过阈值
    if angle > MAX_ANGLE:
        return False

    # 3. 计算真实宽高比（不区分横竖，取最小/最大值）
    w = r.w()
    h = r.h()
    real_ratio = min(w, h) / max(w, h)  # 统一转为「短边/长边」，避免横竖区分

    # 4. 匹配A4比例（允许更大误差）
    for standard_ratio in A4_RATIO_LIST:
        if abs(real_ratio - standard_ratio) < RATIO_ERR:
            return True
    return False

# 匹配锁定目标的函数（优化：放宽位置/尺寸偏差）
def match_locked_target(r, locked_target):
    if locked_target is None:
        return False
    # 提取锁定目标的特征
    lock_cx, lock_cy, lock_w, lock_h = locked_target['cx'], locked_target['cy'], locked_target['w'], locked_target['h']
    # 计算当前矩形的中心
    curr_cx = (r.x() + r.w()/2)
    curr_cy = (r.y() + r.h()/2)
    # 优化：位置偏差阈值从30提高到50
    pos_threshold = 50
    # 优化：尺寸偏差阈值从0.3提高到0.5
    size_threshold = 0.5

    # 位置偏差小 + 尺寸偏差小 → 匹配成功
    pos_match = abs(curr_cx - lock_cx) < pos_threshold and abs(curr_cy - lock_cy) < pos_threshold
    size_match = abs(r.w() - lock_w)/lock_w < size_threshold and abs(r.h() - lock_h)/lock_h < size_threshold
    return pos_match and size_match

while True:
    img = sensor.snapshot()
    img.draw_cross(cx_0, cy_0, color=Red)
    target_detected = False  # 标记是否检测到目标

    # 目标锁定逻辑
    if locked_target is not None:
        # 已锁定目标 → 优先找匹配的目标
        matched = False
        for r in img.find_rects(threshold=RECT_THRESHOLD):
            if is_a4_paper(r) and match_locked_target(r, locked_target):
                # 匹配到锁定的目标
                matched = True
                target_detected = True
                lost_frame_count = 0  # 重置丢失帧数

                # 计算目标中心（兼容倾斜矩形）
                corners = r.corners()
                x0, y0 = corners[0]
                x1, y1 = corners[1]
                x2, y2 = corners[2]
                x3, y3 = corners[3]

                denominator = (x0 - x2) * (y1 - y3) - (y0 - y2) * (x1 - x3)
                if denominator != 0:
                    cx = ((x0 * y2 - y0 * x2) * (x1 - x3) - (x1 * y3 - y1 * x3) * (x0 - x2)) / denominator
                    cy = ((x0 * y2 - y0 * x2) * (y1 - y3) - (x1 * y3 - y1 * x3) * (y0 - y2)) / denominator
                else:
                    cx = (x0 + x1 + x2 + x3) / 4
                    cy = (y0 + y1 + y2 + y3) / 4
                cx = int(cx)
                cy = int(cy)

                # 更新锁定目标的特征
                locked_target = {
                    'cx': cx,
                    'cy': cy,
                    'w': r.w(),
                    'h': r.h(),
                    'rect': r
                }

                # 绘制目标
                img.draw_line((x0, y0, x1, y1), Green)
                img.draw_line((x1, y1, x2, y2), Green)
                img.draw_line((x2, y2, x3, y3), Green)
                img.draw_line((x3, y3, x0, y0), Green)
                img.draw_cross(cx, cy, color=Red)
                img.draw_string(10, 10, "Locked", color=Green)  # 显示锁定状态

                # PID控制
                print(f"锁定目标: cx={cx},cy={cy},dx={cx-cx_0},dy={cy-cy_0}")
                pan_error = cx - cx_0
                tilt_error = cy - cy_0

                if pan_error < -error_threshold or pan_error > error_threshold:
                    pan_output = pan_pid.get_pid(pan_error, 1)/2
                    if (pan_angle - pan_output) < pan_angle_limit[0]:
                        pan_angle = pan_angle_limit[0]
                    elif (pan_angle - pan_output) > pan_angle_limit[1]:
                        pan_angle = pan_angle_limit[1]
                    else:
                        pan_angle -= pan_output
                    print("pan_angle=%d, pan_output=%d" % (pan_angle, pan_output))

                if tilt_error < -error_threshold or tilt_error > error_threshold:
                    tilt_output = tilt_pid.get_pid(tilt_error, 1)
                    if (tilt_angle + tilt_output) < tilt_angle_limit[0]:
                        tilt_angle = tilt_angle_limit[0]
                    elif (tilt_angle + tilt_output) > tilt_angle_limit[1]:
                        tilt_angle = tilt_angle_limit[1]
                    else:
                        tilt_angle += tilt_output
                    print("tilt_angle=%d, tilt_output=%d" % (tilt_angle, tilt_output))
                break  # 锁定目标后，跳过其他矩形

        if not matched:
            # 未匹配到锁定目标 → 计数+1
            lost_frame_count += 1
            if lost_frame_count >= LOCK_LOST_FRAMES:
                # 连续丢失超过阈值 → 解除锁定
                locked_target = None
                lost_frame_count = 0
                print("目标丢失，解除锁定")
    else:
        # 未锁定目标 → 检测所有符合条件的A4纸，锁定第一个
        for r in img.find_rects(threshold=RECT_THRESHOLD):
            if not is_a4_paper(r):
                continue

            target_detected = True
            # 计算目标中心
            corners = r.corners()
            x0, y0 = corners[0]
            x1, y1 = corners[1]
            x2, y2 = corners[2]
            x3, y3 = corners[3]

            denominator = (x0 - x2) * (y1 - y3) - (y0 - y2) * (x1 - x3)
            if denominator != 0:
                cx = ((x0 * y2 - y0 * x2) * (x1 - x3) - (x1 * y3 - y1 * x3) * (x0 - x2)) / denominator
                cy = ((x0 * y2 - y0 * x2) * (y1 - y3) - (x1 * y3 - y1 * x3) * (y0 - y2)) / denominator
            else:
                cx = (x0 + x1 + x2 + x3) / 4
                cy = (y0 + y1 + y2 + y3) / 4
            cx = int(cx)
            cy = int(cy)

            # 绘制目标
            img.draw_line((x0, y0, x1, y1), Green)
            img.draw_line((x1, y1, x2, y2), Green)
            img.draw_line((x2, y2, x3, y3), Green)
            img.draw_line((x3, y3, x0, y0), Green)
            img.draw_cross(cx, cy, color=Red)
            img.draw_string(10, 10, "Locking", color=Blue)  # 显示锁定中

            # 锁定该目标
            locked_target = {
                'cx': cx,
                'cy': cy,
                'w': r.w(),
                'h': r.h(),
                'rect': r
            }
            print(f"锁定新目标: cx={cx},cy={cy},dx={cx-cx_0},dy={cy-cy_0}")

            # PID控制
            pan_error = cx - cx_0
            tilt_error = cy - cy_0

            if pan_error < -error_threshold or pan_error > error_threshold:
                pan_output = pan_pid.get_pid(pan_error, 1)/2
                if (pan_angle - pan_output) < pan_angle_limit[0]:
                    pan_angle = pan_angle_limit[0]
                elif (pan_angle - pan_output) > pan_angle_limit[1]:
                    pan_angle = pan_angle_limit[1]
                else:
                    pan_angle -= pan_output
                print("pan_angle=%d, pan_output=%d" % (pan_angle, pan_output))

            if tilt_error < -error_threshold or tilt_error > error_threshold:
                tilt_output = tilt_pid.get_pid(tilt_error, 1)
                if (tilt_angle + tilt_output) < tilt_angle_limit[0]:
                    tilt_angle = tilt_angle_limit[0]
                elif (tilt_angle + tilt_output) > tilt_angle_limit[1]:
                    tilt_angle = tilt_angle_limit[1]
                else:
                    tilt_angle += tilt_output
                print("tilt_angle=%d, tilt_output=%d" % (tilt_angle, tilt_output))
            break  # 锁定第一个有效目标后，跳过其他矩形

    # 未检测到目标时，执行水平扫射逻辑
    if not target_detected:
        scan_counter += 1
        if scan_counter >= scan_speed_delay:
            scan_counter = 0
            pan_angle += scan_dir * scan_step
            if pan_angle >= pan_angle_limit[1]:
                scan_dir = -1
                pan_angle = pan_angle_limit[1]
            elif pan_angle <= pan_angle_limit[0]:
                scan_dir = 1
                pan_angle = pan_angle_limit[0]
            print(f"扫射中：pan_angle={pan_angle:.1f}, 方向={scan_dir}")
    else:
        scan_counter = 0

    lcd.write(img)
