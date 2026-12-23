# スイッチのテスト（GP17とGNDの間にスイッチ）
from machine import Pin
import time

sw = Pin(17, Pin.IN, Pin.PULL_UP)   # GP17、内蔵プルアップ
led = Pin("LED", Pin.OUT)           # Pico本体のLED

while True:
    pressed = sw.value() == 0       # 押すと0
    led.value(pressed)
    print("押した" if pressed else "離した", sw.value())
    time.sleep(0.2)