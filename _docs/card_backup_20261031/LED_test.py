import pyb
import time

s1 = pyb.Servo(1)

print(">>> 只驱动 P7，看 LED 亮不亮")
for ang in [-90, -45, 0, 45, 90, 45, 0, -45]:
    s1.angle(ang)
    print("   P7 角度", ang, " <<< 看灯")
    time.sleep_ms(1500)

print(">>> 结束")
