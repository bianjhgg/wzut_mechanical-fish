import pyb, time

s = pyb.Servo(1)

print("开始，每个角度停 1 秒")
for a in (-90, -45, 0, 45, 90, 45, 0, -45):
    s.angle(a)
    print("角度", a)
    time.sleep_ms(1000)
print("结束")
