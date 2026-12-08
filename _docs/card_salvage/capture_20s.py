# ================================================================
#  连接电脑 · 每 20 秒自动拍一张（每 5 秒报一次倒计时）
#  ----------------------------------------------------------------
#  用法：
#    1. 贴进 OpenMV IDE，点绿色三角运行
#    2. 每 20 秒拍一张，共 COUNT 张
#    3. 20 秒的空档足够你摆好一个场景
#    4. 拍完后：拔 USB → 等 3 秒 → 重插 → 看 E:\shot2
#  ================================================================

import sensor, image, time, os
import pyb
from pyb import Pin

# ------------------ 参数（只改这里） ------------------
SAVE_DIR    = "/sdcard/shot2"    # 换新目录，避开 365 个旧文件
PREFIX      = "s"
COUNT       = 15                 # 一共拍多少张
INTERVAL_S  = 20                 # 每张间隔（秒）

# ------------------ 1. 准备目录 ------------------
try:
    os.listdir(SAVE_DIR)
    print(">>> 目录已存在:", SAVE_DIR)
except OSError:
    try:
        os.mkdir(SAVE_DIR)
        print(">>> 已创建目录:", SAVE_DIR)
    except OSError as e:
        print(">>> 建目录失败:", e, "→ 改存 /sdcard")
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
print("  每张之间有 %d 秒，够你摆好一个场景" % INTERVAL_S)
print("==================================================")
print("")

ok = 0
fail = 0

for k in range(COUNT):
    img = sensor.snapshot()
    path = "%s/%s_%04d.jpg" % (SAVE_DIR, PREFIX, start + k)

    try:
        img.save(path)
        ok += 1
        print("[%d/%d] 已保存 %s" % (ok, COUNT, path))
    except OSError as e:
        fail += 1
        print("[%d/%d] 失败 %s" % (k + 1, COUNT, e))

    # 倒计时：每 5 秒报一次，最后 3 秒逐秒报
    if k < COUNT - 1:
        print("       下一张倒计时：")
        for sec in range(INTERVAL_S, 0, -1):
            if sec % 5 == 0 or sec <= 3:
                print("         %d ..." % sec)
            time.sleep_ms(1000)

# ------------------ 6. 收尾 ------------------
try:
    os.sync()
except Exception:
    pass

print("")
print(">>> 拍完了：成功", ok, "张，失败", fail, "张")
print(">>> 下一步：拔 USB → 等 3 秒 → 重插 → 看 E:\\shot2")
