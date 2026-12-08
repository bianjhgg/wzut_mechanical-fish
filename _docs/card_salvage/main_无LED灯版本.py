# ================================================================
#  main_无LED灯版本.py
#  ----------------------------------------------------------------
#  基于原比赛程序（main_有LED灯版本.py），只替换【视觉处理】部分：
#      原：find_gap_center()  +  get_regression()  +  find_blobs/find_circles
#      新：NoLEDVision（GPT 交接包的"无 LED 白带"方案）
#
#  保持不变的部分：
#      · 相机 / 舵机 / UART / 声光 的全部初始化
#      · Servomove() 的摆动方式
#      · 上报逻辑（detect_count 1~8、500ms 冷却、p1.write）
#      · 主循环结构
#
#  视觉模块依赖（必须和本文件一起放在 SD 卡根目录）：
#      noled_vision.py
#      noled_kernels.py
#      noled_config.py
# ================================================================

import sensor, time, pyb
from pyb import Pin

# ---- 视觉模块（无 LED 白带方案）----
try:
    from noled_vision import NoLEDVision
    vision = NoLEDVision()
    VISION_OK = True
    print(">>> NoLEDVision 加载成功")
except Exception as e:
    vision = None
    VISION_OK = False
    print(">>> NoLEDVision 加载失败:", e)

p8 = Pin('P8', Pin.OUT_PP)
p1 = pyb.UART(1, 9600)

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QQVGA)
sensor.skip_frames(time=2000)
sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)

s1 = pyb.Servo(1)

# ---------------- 巡线 / 上报参数 ----------------
SERVO_MOVE_INTERVAL = 160      # 舵机摆动周期（ms）
STEER_GAIN          = 0.5      # 偏差 -> 角度
STEER_LIMIT         = 25       # 舵机安全限幅 ±25（防止撞 −90/+90 限位）
HEADING_GAIN        = 0.4      # 没有横向偏差时改用航向角
PRINT_STATE         = False    # 状态变化打印（已按要求关闭）
DRAW_DEBUG          = False    # 视觉模块的框线叠加（出问题就保持 False）

last_servo_time = 0
black_detected  = False
circle_prev     = False
last_send_time  = 0
detect_count    = 0
clock           = time.clock()
last_state      = ''
vision_failed   = False
last_proc_ms    = 0
last_total_ms   = 0


def Servomove(output):
    s1.angle(-40 + output)
    time.sleep_ms(80)
    s1.angle(30 + output)
    time.sleep_ms(80)


def combined_tracking():
    global last_servo_time, circle_prev, last_send_time, detect_count
    global last_state, vision_failed, last_proc_ms, last_total_ms

    t_frame = time.ticks_ms()
    current_time = t_frame
    img = sensor.snapshot()

    # ==================== 视觉处理 ====================
    r = None
    state = 'NO_VISION'
    if VISION_OK and not vision_failed:
        try:
            t_proc = time.ticks_ms()
            r = vision.process(img)
            last_proc_ms = time.ticks_diff(time.ticks_ms(), t_proc)
            state = r.state
        except Exception as e:
            last_proc_ms = time.ticks_diff(time.ticks_ms(), t_proc)
            if not vision_failed:
                print(">>> vision.process 失败:", e)
                vision_failed = True
            r = None
            state = 'ERR'

    if r is None:
        # 视觉不可用：只做丢线搜线，不做上报
        if time.ticks_diff(current_time, last_servo_time) >= SERVO_MOVE_INTERVAL:
            s1.angle(70)
            time.sleep_ms(80)
            s1.angle(90)
            time.sleep_ms(80)
            last_servo_time = current_time
        last_total_ms = time.ticks_diff(time.ticks_ms(), t_frame)
        return False, False, state

    # ==================== 巡线 ====================
    line_detected = r.line.valid

    if line_detected:
        if r.line.offset_valid and r.line.offset_px is not None:
            err = r.line.offset_px
        else:
            err = r.line.heading_deg * HEADING_GAIN

        output = err * STEER_GAIN
        if output > STEER_LIMIT:
            output = STEER_LIMIT
        elif output < -STEER_LIMIT:
            output = -STEER_LIMIT

        if time.ticks_diff(current_time, last_servo_time) >= SERVO_MOVE_INTERVAL:
            Servomove(output)
            last_servo_time = current_time

    # ==================== 检测 ====================
    black_found = (r.state == 'BLACK_MARKER') or (r.state == 'BOTH')

    if black_found:
        p8.high()
        if (not circle_prev) and time.ticks_diff(current_time, last_send_time) >= 500:
            last_send_time = current_time
            if detect_count < 8:
                detect_count = detect_count + 1
                p1.write(str(detect_count).encode('UTF-8'))
                print("检测到第", detect_count, "个点")
            else:
                print("以报满 8 个点，忽略")
        black_detected = True
        circle_prev = True
    else:
        black_detected = False
        circle_prev = False
        p8.low()

    # ==================== 调试叠加 ====================
    if DRAW_DEBUG:
        try:
            vision.draw_debug(img)
        except Exception:
            pass

    # ==================== 丢线搜线 ====================
    if not line_detected and time.ticks_diff(current_time, last_servo_time) >= SERVO_MOVE_INTERVAL:
        s1.angle(70)
        time.sleep_ms(80)
        s1.angle(90)
        time.sleep_ms(80)
        last_servo_time = current_time

    last_total_ms = time.ticks_diff(time.ticks_ms(), t_frame)
    return line_detected, black_found, state


# ==================== 主循环 ====================
_frame = 0
while True:
    clock.tick()
    line_detected, black_found, state = combined_tracking()
    _frame += 1

    if _frame % 10 == 0:
        print("[%d] 巡线:%s 黑点:%s 状态:%s 视觉:%dms 整帧:%dms FPS:%.1f" % (
            _frame,
            "是" if line_detected else "否",
            "是" if black_found else "否",
            state,
            last_proc_ms,
            last_total_ms,
            clock.fps()
        ))
