# ================================================================
#  连接电脑 · IDE 预览 + 按 S 手动拍照
#  ----------------------------------------------------------------
#  用法：
#    1. OpenMV IDE 连上板子，把这份代码贴进编辑器
#    2. 点绿色三角运行
#    3. 帧缓冲区会一直显示实时画面（可以照着调镜头）
#    4. 【用鼠标点一下底部串行终端，让焦点进去】
#    5. 按 S 拍一张；按 Q 退出
#    6. 拍完：拔 USB → 等 3 秒 → 重插 → 看 E:\pool
# ================================================================

import sensor, image, time, os, sys
import pyb
from pyb import Pin

# ------------------ 参数 ------------------
SAVE_DIR = "/sdcard/pool"
PREFIX   = "pool"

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

# ------------------ 5. 按 S 拍照主循环 ------------------
print("")
print("================================================")
print("  用鼠标点一下这个终端窗口，然后：")
print("      按  S  = 拍一张")
print("      按  Q  = 退出")
print("================================================")
print("")

count = 0
fail = 0

while True:
    # 持续取帧 → 帧缓冲区实时刷新
    img = sensor.snapshot()

    # 非阻塞检查有没有按键
    try:
        n = sys.stdin.any()
    except Exception:
        n = 0

    if n:
        ch = sys.stdin.read(1)

        # ---- 按 S 拍照 ----
        if ch in (b's', b'S'):
            path = "%s/%s_%04d.jpg" % (SAVE_DIR, PREFIX, start + count)
            try:
                img.save(path)
                count += 1
                print("[%d] 已保存 %s" % (count, path))
            except OSError as e:
                fail += 1
                print("[失败]", path, e)

        # ---- 按 Q 退出 ----
        elif ch in (b'q', b'Q'):
            print(">>> 收到 Q，退出")
            break

    time.sleep_ms(20)

# ------------------ 6. 收尾 ------------------
try:
    os.sync()
except Exception:
    pass

print("")
print(">>> 结束：拍了", count, "张，失败", fail, "张")
print(">>> 下一步：拔 USB → 等 3 秒 → 重插 → 看 E:\\pool")
