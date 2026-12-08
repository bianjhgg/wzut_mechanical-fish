import sensor, time, pyb
from pyb import Pin
p8 = Pin('P8', Pin.OUT_PP)
p1 = pyb.UART(1, 9600)

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QQVGA)
sensor.skip_frames(time=2000)
sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)

s1 = pyb.Servo(1)
LINE_THRESHOLD =(51, 95, -50, 59, 4, 35)
BLOB_THRESHOLDS = (0, 35, -20, 20, -20, 20)


# ---- ppp.py 移植过来的缺口检测参数 ----
THRESHOLD     = 180     # Threshold 滑条
MIN_GAP_AREA  = 100     # Min Gap Area 滑条
MIN_BLOB_AREA = 500     # ppp.py 第 72 行写死
EDGE_BAND     = 30      # ppp.py 第 89-90 行写死

last_servo_time = 0
SERVO_MOVE_INTERVAL = 160
black_detected = False
circle_prev = False
last_send_time = 0
detect_count = 0
clock = time.clock()

def find_gap_center(img):
    g = img.to_grayscale(copy=True)
    g.gaussian(1)
    g.binary([(THRESHOLD, 255)])
    g.open(1)

    blobs = g.find_blobs([(128, 255)],
                         pixels_threshold=MIN_BLOB_AREA,
                         area_threshold=MIN_BLOB_AREA,
                         merge=False)
    if not blobs or len(blobs) < 2:
        return None

    blobs = sorted(blobs, key=lambda b: b.pixels(), reverse=True)[:2]
    b1, b2 = blobs[0], blobs[1]
    if b1.cy() < b2.cy():
        top, bottom = b1, b2
    else:
        top, bottom = b2, b1

    y_top = top.y() + top.h() - EDGE_BAND
    y_bottom = bottom.y() + EDGE_BAND
    if y_bottom <= y_top:
        return None

    x_left = min(top.x(), bottom.x())
    x_right = max(top.x() + top.w(), bottom.x() + bottom.w())
    if x_right <= x_left:
        return None

    gw = x_right - x_left
    gh = y_bottom - y_top
    area = gw * gh
    if area < MIN_GAP_AREA:
        return None

    cx = x_left + gw // 2
    cy = y_top + gh // 2
    return (cx, cy, area)

def Servomove(output):
    s1.angle(-40 + output)
    time.sleep_ms(80)
    s1.angle(30 + output)
    time.sleep_ms(80)

def combined_tracking():
    global black_detected, last_servo_time, circle_prev, last_send_time, detect_count
    current_time = time.ticks_ms()
    img = sensor.snapshot()
    gap = find_gap_center(img)
    line = img.get_regression([LINE_THRESHOLD], robust=True)
    line_detected = False
    if line and line.magnitude() > 15:
        rho_err = abs(line.rho()) - img.width() / 2
        if line.theta() > 90:
            theta_err = line.theta() - 180
        else:
            theta_err = line.theta()
        rho_output = rho_err
        theta_output = theta_err
        output = 0.5 * (rho_output + theta_output)
        if time.ticks_diff(current_time, last_servo_time) >= SERVO_MOVE_INTERVAL:
            Servomove(output)
            last_servo_time = current_time
        line_detected = True
        img.draw_line(line.line(), color=(255, 0, 0))
    blobs = img.find_blobs([BLOB_THRESHOLDS], pixels_threshold=50, area_threshold=100, merge=True)
    circle_detected = False
    if blobs:
        for blob in blobs:
            img.draw_rectangle(blob.rect(), color=(0, 255, 0))
            img.draw_cross(blob.cx(), blob.cy(), color=(0, 255, 0))
            x, y, w, h = blob.rect()
            roi_scale = 1.5
            new_w = int(w * roi_scale)
            new_h = int(h * roi_scale)
            new_x = max(0, blob.cx() - new_w // 2)
            new_y = max(0, blob.cy() - new_h // 2)
            new_w = min(new_w, img.width() - new_x)
            new_h = min(new_h, img.height() - new_y)
            circles = img.find_circles(
                threshold=1600,
                x_margin=10,
                y_margin=10,
                r_margin=10,
                r_min=3,
                r_max=25,
                roi=(new_x, new_y, new_w, new_h)
            )
            if circles:
                circle_detected = True
                for circle in circles:
                    img.draw_circle(circle.x(), circle.y(), circle.r(), color=(255, 255, 0))
                    img.draw_cross(circle.x(), circle.y(), color=(255, 255, 0))
                break

    # 缺口检测 或 圆检测，任一命中即算检测到
    if gap is not None or circle_detected:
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

    if gap is not None:
        img.draw_circle(gap[0], gap[1], 10, color=(0, 255, 0))
        img.draw_cross(gap[0], gap[1], color=(0, 255, 0))
    if not line_detected and time.ticks_diff(current_time, last_servo_time) >= SERVO_MOVE_INTERVAL:
        s1.angle(70)
        time.sleep_ms(80)
        s1.angle(90)
        time.sleep_ms(80)
        last_servo_time = current_time
    return line_detected, len(blobs) > 0


while True:
    clock.tick()
    line_detected, blob_detected = combined_tracking()
    if clock.fps() % 10 == 0:
        status = "巡线: {}, 色块: {}, FPS: {:.1f}".format(
            "是" if line_detected else "否",
            "是" if blob_detected else "否",
            clock.fps()
        )
        print(status)
