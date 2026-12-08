# ================================================================
#  main_无LED灯版本_Y扫弦.py
#  视觉处理 = ppp.py 的 "Y-Sweep Gap Center" 算法，移植到 OpenMV
#  白带：彩色图 LAB 阈值 find_blobs（merge=True + margin 合并相邻块）
#
#  ★ 新增：PID 状态日志 → 运行结束自动写 CSV 到 SD 卡
# ================================================================

import sensor, time, pyb, os
from pyb import Pin

# ================================================================
#  ★ 集中参数区 ★
# ================================================================
WHITE_THRESHOLD  = (58, 9, 29, -101, 62, -54)  # 白带 LAB 阈值 (Lmin,Lmax,Amin,Amax,Bmin,Bmax)

MIN_CONTOUR_AREA = 40      # 面积阈值：pixels_threshold 和 area_threshold
EDGE_BAND        = 8       # 上块底部 / 下块顶部的边缘带厚度(px)
MIN_GAP_AREA     = 100     # 缺口面积下限
MIN_ASPECT       = 0       # 长宽比过滤：0=不过滤，建议 2.5
MERGE_MARGIN     = 2       # 相邻 blob 合并间距(px)，0=只合并重叠的

RADIUS              = 5    # 调试画圈半径
SCAN_STEP           = 10   # 扫弦步长（记录用）
SERVO_MOVE_INTERVAL = 160  # 舵机摆动周期（ms）
STEER_GAIN          = 0.5  # 偏差 -> 角度
STEER_LIMIT         = 25   # 舵机限幅 ±25
DRAW_DEBUG          = True # 是否画调试框

# ★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★
# ★ 额外添加：舵机中位补偿（治"一直往左偏"）
# ★   正值 = 摆幅中位往右移（鱼往右修正）
# ★   负值 = 摆幅中位往左移（鱼往左修正）
# ★   原来中位是 (-40 + 30)/2 = -5°，加 5 就到 0°
# ★   往左偏 → 加大；往右偏 → 减小
# ★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★
SERVO_TRIM          = 5
# ★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★

# ---------------- 日志参数 ----------------
LOG_ENABLE = True          # 是否记录日志
LOG_DIR    = "/sdcard"     # 日志目录
LOG_PREFIX = "pid"         # 文件名前缀 -> pid0000.csv
LOG_EVERY  = 20            # 每多少行刷一次盘（约 4.4 秒，防断电丢数据）

# ---------- 视觉识别日志参数（额外添加）----------
VIS_ENABLE = True          # 是否记录视觉识别日志
VIS_PREFIX = "vis"         # 文件名前缀 -> vis0000.csv
VIS_EVERY  = 20            # 每多少行刷一次盘
# ================================================================

p8 = Pin('P8', Pin.OUT_PP)
p1 = pyb.UART(1, 9600)

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QQVGA)
sensor.skip_frames(time=2000)
sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)

s1 = pyb.Servo(1)

last_servo_time = 0
circle_prev     = False
last_send_time  = 0
detect_count    = 0
clock           = time.clock()
last_proc_ms    = 0
last_total_ms   = 0

# ---------------- 日志运行时状态 ----------------
log_file  = None
log_path  = ""
log_buf   = []
log_ok    = False
log_frame = 0
log_t0    = 0

# ★额外添加：视觉识别日志的运行时状态
vis_file  = None
vis_path  = ""
vis_buf   = []
vis_ok    = False
vis_frame = 0


# ==================== 日志函数 ====================
def log_open():
    """打开一个新编号的 CSV，写表头"""
    global log_file, log_path, log_ok
    n = 0
    try:
        nums = []
        for f in os.listdir(LOG_DIR):
            if f.startswith(LOG_PREFIX) and f.endswith(".csv"):
                try:
                    nums.append(int(f[len(LOG_PREFIX):-4]))
                except ValueError:
                    pass
        if nums:
            n = max(nums) + 1
    except OSError:
        n = 0

    path = "%s/%s%04d.csv" % (LOG_DIR, LOG_PREFIX, n)
    try:
        f = open(path, "w")
        f.write("frame,t_ms,nblob,strip_cx,err,output,srv_lo,srv_hi,"
                "moved,gap,gx,gy,garea,black,cnt,proc_ms,total_ms\n")
        f.flush()
        os.sync()                       # 表头立刻落盘（否则目录项大小是 0）
        log_file = f
        log_path = path
        log_ok = True
        print(">>> 日志已创建:", path)
    except OSError as e:
        log_ok = False
        print(">>> 日志打开失败:", e)


def log_write(line):
    """写一行到缓冲，够 LOG_EVERY 行就刷盘"""
    global log_buf
    if not log_ok:
        return
    log_buf.append(line)
    if len(log_buf) >= LOG_EVERY:
        log_flush()


def log_flush():
    """把缓冲写进文件，并强制落盘"""
    global log_buf
    if log_ok and log_buf:
        try:
            log_file.write("".join(log_buf))
            log_buf = []
            log_file.flush()            # 刷出 Python 缓冲
            os.sync()                   # 强制 FatFS 更新目录项（关键！）
        except OSError:
            pass


def log_close():
    """收尾：刷盘 + 关闭 + sync"""
    log_flush()
    if log_ok:
        try:
            log_file.close()
        except Exception:
            pass
    try:
        os.sync()
    except Exception:
        pass
    if log_path:
        print(">>> 日志已保存:", log_path)


# ★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★
# ★ 额外添加：视觉识别日志（vis0000.csv）
# ★ 每帧记录：块数 / 前 3 个 blob 的 rect+面积+重心 / 缺口 / 巡线x
# ★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★
VIS_HEADER = ("frame,t_ms,nblob,proc_ms,"
              "b0x,b0y,b0w,b0h,b0px,b0cx,b0cy,"
              "b1x,b1y,b1w,b1h,b1px,b1cx,b1cy,"
              "b2x,b2y,b2w,b2h,b2px,b2cx,b2cy,"
              "gap,gx,gy,gw,gh,garea,strip_cx\n")


def vis_open():
    """打开一个新的视觉日志 CSV（自动续号），写表头并立刻落盘"""
    global vis_file, vis_path, vis_ok
    n = 0
    try:
        nums = []
        for f in os.listdir(LOG_DIR):
            if f.startswith(VIS_PREFIX) and f.endswith(".csv"):
                try:
                    nums.append(int(f[len(VIS_PREFIX):-4]))
                except ValueError:
                    pass
        if nums:
            n = max(nums) + 1
    except OSError:
        n = 0

    path = "%s/%s%04d.csv" % (LOG_DIR, VIS_PREFIX, n)
    try:
        f = open(path, "w")
        f.write(VIS_HEADER)
        f.flush()
        os.sync()
        vis_file = f
        vis_path = path
        vis_ok = True
        print(">>> 视觉日志已创建:", path)
    except OSError as e:
        vis_ok = False
        print(">>> 视觉日志打开失败:", e)


def vis_write(line):
    global vis_buf
    if not vis_ok:
        return
    vis_buf.append(line)
    if len(vis_buf) >= VIS_EVERY:
        vis_flush()


def vis_flush():
    global vis_buf
    if vis_ok and vis_buf:
        try:
            vis_file.write("".join(vis_buf))
            vis_buf = []
            vis_file.flush()
            os.sync()
        except OSError:
            pass


def vis_close():
    vis_flush()
    if vis_ok:
        try:
            vis_file.close()
        except Exception:
            pass
    try:
        os.sync()
    except Exception:
        pass
    if vis_path:
        print(">>> 视觉日志已保存:", vis_path)
# ★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★


# ==================== 舵机 ====================
def Servomove(output):
    # ★额外添加：+ SERVO_TRIM 做中位补偿（治一直往左偏）
    s1.angle(-40 + output + SERVO_TRIM)
    time.sleep_ms(80)
    s1.angle(30 + output + SERVO_TRIM)
    time.sleep_ms(80)


# ==================== 视觉 ====================
def y_sweep_gap(img):
    """
    返回 (gap, strip_cx, blobs):
        gap      = (cx, cy, area, (x, y, w, h)) 或 None
        strip_cx = 最靠下那块白带的中心 x 或 None
        blobs    = 所有白带块
    """
    blobs = img.find_blobs([WHITE_THRESHOLD],
                           pixels_threshold=MIN_CONTOUR_AREA,
                           area_threshold=MIN_CONTOUR_AREA,
                           merge=True,
                           margin=MERGE_MARGIN)

    if not blobs:
        return None, None, None

    # ---- 可选：长宽比过滤 ----
    if MIN_ASPECT > 0:
        blobs = [b for b in blobs if b.elongation() >= MIN_ASPECT]
        if not blobs:
            return None, None, None

    # ---- 巡线：取最靠下（离鱼最近）的那块 ----
    near = max(blobs, key=lambda b: b.cy())
    strip_cx = near.cx()

    if len(blobs) < 2:
        return None, strip_cx, blobs

    # ---- 取像素最多的两块，按重心 Y 分上下 ----
    two = sorted(blobs, key=lambda b: b.pixels(), reverse=True)[:2]
    b1, b2 = two[0], two[1]
    if b1.cy() < b2.cy():
        top, bottom = b1, b2
    else:
        top, bottom = b2, b1

    # ---- 缺口区域 ----
    y_top = top.y() + top.h() - EDGE_BAND
    y_bot = bottom.y() + EDGE_BAND
    if y_bot <= y_top:
        return None, strip_cx, blobs

    x_min = min(top.x(), bottom.x())
    x_max = max(top.x() + top.w(), bottom.x() + bottom.w())
    if x_max <= x_min:
        return None, strip_cx, blobs

    gw = x_max - x_min
    gh = y_bot - y_top
    area = gw * gh

    if area < MIN_GAP_AREA:
        return None, strip_cx, blobs

    cx = x_min + gw // 2
    cy = y_top + gh // 2
    return (cx, cy, area, (x_min, y_top, gw, gh)), strip_cx, blobs


# ==================== 主逻辑 ====================
def combined_tracking():
    global last_servo_time, circle_prev, last_send_time, detect_count
    global last_proc_ms, last_total_ms, log_frame, vis_frame

    t_frame = time.ticks_ms()
    current_time = t_frame
    img = sensor.snapshot()

    # ==================== 视觉处理 ====================
    blobs = None
    try:
        t_proc = time.ticks_ms()
        gap, strip_cx, blobs = y_sweep_gap(img)
        last_proc_ms = time.ticks_diff(time.ticks_ms(), t_proc)
    except Exception as e:
        print(">>> 视觉失败:", e)
        gap = None
        strip_cx = None
        blobs = None

    # ==================== 巡线 ====================
    line_detected = (strip_cx is not None)

    err = 0.0
    output = 0.0
    moved = 0

    if line_detected:
        err = strip_cx - img.width() / 2
        output = err * STEER_GAIN
        if output > STEER_LIMIT:
            output = STEER_LIMIT
        elif output < -STEER_LIMIT:
            output = -STEER_LIMIT

        if time.ticks_diff(current_time, last_servo_time) >= SERVO_MOVE_INTERVAL:
            Servomove(output)
            last_servo_time = current_time
            moved = 1

    # ==================== 检测（缺口）====================
    black_found = (gap is not None)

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
        circle_prev = True
    else:
        circle_prev = False
        p8.low()

    # ==================== 调试叠加 ====================
    if DRAW_DEBUG:
        # ① 白带范围：绿框 + 绿十字
        if blobs:
            for b in blobs:
                img.draw_rectangle(b.rect(), color=(0, 255, 0))
                img.draw_cross(int(b.cx()), int(b.cy()), color=(0, 255, 0), size=3)

        # ② 组成缺口的两个块：蓝框；缺口区域：黄框
        if gap is not None and blobs and len(blobs) >= 2:
            two = sorted(blobs, key=lambda b: b.pixels(), reverse=True)[:2]
            for b in two:
                img.draw_rectangle(b.rect(), color=(0, 0, 255))
            img.draw_rectangle(gap[3], color=(255, 255, 0))

        # ③ 缺口中心
        if gap is not None:
            img.draw_circle(gap[0], gap[1], RADIUS, color=(0, 255, 0))
            img.draw_cross(gap[0], gap[1], color=(0, 255, 0))

        # ④ 巡线用的竖线
        if strip_cx is not None:
            cx = int(strip_cx)
            img.draw_line(cx, 0, cx, img.height() - 1, color=(255, 255, 255))

    # ==================== 丢线搜线 ====================
    if not line_detected and time.ticks_diff(current_time, last_servo_time) >= SERVO_MOVE_INTERVAL:
        s1.angle(70)
        time.sleep_ms(80)
        s1.angle(90)
        time.sleep_ms(80)
        last_servo_time = current_time
        moved = 1

    last_total_ms = time.ticks_diff(time.ticks_ms(), t_frame)

    # ==================== 写日志 ====================
    log_frame += 1
    if LOG_ENABLE and log_ok:
        if gap is not None:
            gap_flag = 1
            gx, gy, garea = gap[0], gap[1], gap[2]
        else:
            gap_flag = 0
            gx, gy, garea = -1, -1, 0

        scx = strip_cx if strip_cx is not None else -1.0
        nblob = len(blobs) if blobs else 0

        log_write("%d,%d,%d,%.1f,%.1f,%.1f,%.0f,%.0f,%d,%d,%d,%d,%d,%d,%d,%d,%d\n" % (
            log_frame,
            time.ticks_diff(current_time, log_t0),
            nblob,
            scx,
            err,
            output,
            -40 + output,
            30 + output,
            moved,
            gap_flag,
            gx, gy, garea,
            1 if black_found else 0,
            detect_count,
            last_proc_ms,
            last_total_ms
        ))

    # ★额外添加：写视觉识别日志 ====================
    vis_frame += 1
    if VIS_ENABLE and vis_ok:
        n = len(blobs) if blobs else 0
        parts = ["%d,%d,%d,%d" % (vis_frame,
                                  time.ticks_diff(current_time, log_t0),
                                  n, last_proc_ms)]
        # 前 3 个 blob 的 rect / 面积 / 重心
        for i in range(3):
            if i < n:
                b = blobs[i]
                parts.append("%d,%d,%d,%d,%d,%.1f,%.1f" % (
                    b.x(), b.y(), b.w(), b.h(), b.pixels(), b.cx(), b.cy()))
            else:
                parts.append("-1,-1,-1,-1,0,-1,-1")
        # 缺口：flag,gx,gy,gw,gh,garea
        if gap is not None:
            parts.append("%d,%d,%d,%d,%d,%d" % (
                1, gap[0], gap[1], gap[3][2], gap[3][3], gap[2]))
        else:
            parts.append("0,-1,-1,-1,-1,0")
        # 巡线用的 x
        parts.append("%.1f" % (strip_cx if strip_cx is not None else -1.0))
        vis_write(",".join(parts) + "\n")
    # ★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★★

    return line_detected, black_found


# ==================== 主循环 ====================
log_t0 = time.ticks_ms()       # 两个日志共用同一个时间起点

if LOG_ENABLE:
    log_open()
if VIS_ENABLE:                 # ★额外添加：打开视觉识别日志
    vis_open()

_frame = 0
try:
    while True:
        clock.tick()
        line_detected, black_found = combined_tracking()
        _frame += 1

        if _frame % 10 == 0:
            print("[%d] 巡线:%s 缺口:%s 视觉:%dms 整帧:%dms FPS:%.1f" % (
                _frame,
                "是" if line_detected else "否",
                "是" if black_found else "否",
                last_proc_ms,
                last_total_ms,
                clock.fps()
            ))
finally:
    # 无论是 Ctrl-C、异常还是正常退出，都这里收尾
    if LOG_ENABLE:
        log_close()
    if VIS_ENABLE:             # ★额外添加：收尾视觉识别日志
        vis_close()
