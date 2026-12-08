# ================================================================
#  capture_v2.py —— 换场景重新采集（每 20 秒一张，倒计时期间预览保持刷新）
#  ----------------------------------------------------------------
#  用法：
#    1. OpenMV IDE 连上板子，打开本文件（或卡上的 main.py）
#    2. 点绿色三角运行
#    3. 每 20 秒拍一张，共 COUNT 张
#    4. 每张之间 20 秒的空档，你可以从容摆好场景
#    5. 拍完：断开 IDE → 断电 → 取卡 → 读卡器
#  ----------------------------------------------------------------
#  说明：
#    · 倒计时期间持续 sensor.snapshot()，帧缓冲区画面是活的，不会冻住
#    · 编号自动续接，多次运行不会覆盖
#    · 舵机中位、声光关闭，避免干扰画面
# ================================================================

import sensor, image, time, os
import pyb
from pyb import Pin

# ------------------ 参数（只改这里） ------------------
SAVE_DIR    = "/sdcard/v2"       # 换新目录，和之前的数据分开
PREFIX      = "v2"               # 文件名前缀 -> v2_0000.jpg
COUNT       = 15                 # 一共拍多少张
INTERVAL_S  = 8                  # 每张间隔（秒）

# ------------------ 1. 准备目录 ------------------
try:
    os.listdir(SAVE_DIR)
    print(">>> 目录已存在:", SAVE_DIR)
except OSError:
    try:
        os.mkdir(SAVE_DIR)
        print(">>> 已创建目录:", SAVE_DIR)
    except OSError as e:
        print(">>> 建目录失败:", e, "-> 改存 /sdcard")
        SAVE_DIR = "/sdcard"

# ------------------ 2. 续接编号 ------------------
start = 0
try:
    nums = []
    for f in os.listdir(SAVE_DIR):
        if f.startswith(PREFIX + "_") and f.endswith(".jpg"):
            try:
                nums.append(int(f[len(PREFIX) + 1:-4]))
            except ValueError:
                pass
    if nums:
        start = max(nums) + 1
except OSError:
    pass
print(">>> 起始编号:", start)

# ------------------ 3. 相机初始化 ------------------
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QQVGA)
sensor.skip_frames(time=2000)
sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)

# ------------------ 4. 舵机中位 + 关灯 ------------------
try:
    s1 = pyb.Servo(1)
    s1.angle(-5)
except Exception as e:
    print(">>> 舵机初始化失败:", e)

try:
    p8 = Pin('P8', Pin.OUT_PP)
    p8.low()
except Exception as e:
    print(">>> P8 初始化失败:", e)

# ------------------ 5. 开始拍摄 ------------------
total_s = COUNT * INTERVAL_S
print("")
print("==================================================")
print("  每 %d 秒拍一张，共 %d 张" % (INTERVAL_S, COUNT))
print("  总时长约 %d 分 %d 秒" % (total_s // 60, total_s % 60))
print("  倒计时期间画面实时刷新，可以边摆边看")
print("==================================================")
print("")

ok = 0
fail = 0

for k in range(COUNT):
    img = sensor.snapshot()
    path = "%s/%s_%04d.jpg" % (SAVE_DIR, PREFIX, start + k)

    try:
        t_save = time.ticks_ms()
        img.save(path)
        dt_save = time.ticks_diff(time.ticks_ms(), t_save)
        ok += 1
        print("[%d/%d] 已保存 %s   (写卡耗时 %d ms)" % (ok, COUNT, path, dt_save))
    except OSError as e:
        fail += 1
        print("[%d/%d] 失败 %s" % (k + 1, COUNT, e))

    # ---------------- 倒计时：持续取帧，预览不冻 ----------------
    if k < COUNT - 1:
        print("       下一张倒计时：")
        for sec in range(INTERVAL_S, 0, -1):
            if sec % 5 == 0 or sec <= 3 or sec == INTERVAL_S:
                print("         %d ..." % sec)

            t_end = time.ticks_ms() + 1000
            while time.ticks_diff(t_end, time.ticks_ms()) > 0:
                sensor.snapshot()

# ------------------ 6. 收尾 ------------------
try:
    os.sync()
except Exception:
    pass

print("")
print(">>> 拍完了：成功", ok, "张，失败", fail, "张")
print(">>> 文件在:", SAVE_DIR)
print(">>> 下一步：断 IDE -> 断电 -> 取卡 -> 看 E:\\v2")
