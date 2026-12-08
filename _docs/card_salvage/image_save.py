import sensor, image, time, os

SCENE    = "bare"             # ← 每次拍摄改这里：bare / line / far / mid / near / edge / white
SAVE_DIR = "/sd/dataset"      # ← 所有图片都存这个文件夹

# ================= 准备存储 =================
try:
    roots = os.listdir("/")
except OSError:
    roots = []

if "sd" not in roots:
    print(">>> 警告：根目录里没看到 sd，如果保存失败请检查 TF 卡 <<<")

try:
    os.mkdir(SAVE_DIR)
    print("已创建目录:", SAVE_DIR)
except OSError:
    print("目录已存在，直接使用:", SAVE_DIR)

# ================= 初始化相机 =================
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.skip_frames(time=2000)
sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)

# ================= 拍摄 =================
print("开始拍摄场景:", SCENE)
for i in range(10):
    img = sensor.snapshot()
    path = "%s/%s_%02d.jpg" % (SAVE_DIR, SCENE, i)
    img.save(path)
    print("已保存", path)
    time.sleep_ms(2000)

print("拍完了:", SCENE, "共 10 张，在", SAVE_DIR)
