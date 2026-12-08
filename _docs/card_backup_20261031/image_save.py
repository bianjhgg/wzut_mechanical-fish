import sensor, image, time, os

SCENE    = "bare"                  # ← 每次拍摄改这里
SAVE_DIR = "/sdcard/dataset"       # ← 实测挂载点是 /sdcard
COUNT    = 3                       # ← 每组拍几张

# ================= 准备存储 =================
try:
    roots = os.listdir("/")
except OSError:
    roots = []

if "sdcard" not in roots:
    print(">>> 警告：根目录里没看到 sdcard，检查 TF 卡 <<<")

try:
    os.listdir(SAVE_DIR)
    print("目录已存在:", SAVE_DIR)
except OSError:
    try:
        os.mkdir(SAVE_DIR)
        print("已创建目录:", SAVE_DIR)
    except OSError as e:
        print(">>> 创建目录失败:", e)

# ================= 初始化相机 =================
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.skip_frames(time=2000)
sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)

# ================= 拍摄 =================
print("开始拍摄场景:", SCENE, "共", COUNT, "张")
for i in range(COUNT):
    img = sensor.snapshot()
    path = "%s/%s_%02d.jpg" % (SAVE_DIR, SCENE, i)
    try:
        img.save(path)
        print("已保存", path)
    except OSError as e:
        print(">>> 保存失败:", path, e)
    time.sleep_ms(2000)

print("拍完了:", SCENE, "共", COUNT, "张，在", SAVE_DIR)
