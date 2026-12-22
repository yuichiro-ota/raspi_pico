import machine
import utime
from machine import PWM,Pin
import time,math
import math

LED1=PWM(Pin(16))
LED1.freq(50)
max_duty=65535
per=0
LED1.duty_u16(int(max_duty*(per/100)))

while True:
    LED1.duty_u16(int(max_duty*(per/100)))
    print("LED:",per,"%")
    time.sleep(1)
    per+=10
    time.sleep(1)
    if 100 <= per:
        per = 0
