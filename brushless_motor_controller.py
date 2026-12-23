# A2212 + ESC テスト2 (Enter不要版 / Raspberry Pi Pico / MicroPython)
# 必ずプロペラを外して実行すること
# 実行すると15秒後に自動で回り始める
from machine import Pin, PWM
import time

ESC_PIN = 15     # ESCの信号線をつなぐGP番号
STOP_US = 1000   # 停止 (マイクロ秒)
MAX_US = 1250    # このテストでの上限 (全開は2000)
WAIT_S = 15      # 回り始めるまでの秒数

esc = PWM(Pin(ESC_PIN))
esc.freq(50)


def set_us(us):
    us = max(STOP_US, min(MAX_US, us))
    esc.duty_ns(us * 1000)


try:
    set_us(STOP_US)
    print("停止信号を出しています。今すぐESCにバッテリーをつないでください")
    for s in range(WAIT_S, 0, -1):
        print("あと", s, "秒で回ります")
        time.sleep(1)

    print("少しずつ加速")
    for us in range(STOP_US, MAX_US + 1, 5):
        set_us(us)
        if us % 50 == 0:
            print("信号:", us)
        time.sleep_ms(50)

    print("3秒間そのまま")
    time.sleep(3)

    print("減速")
    for us in range(MAX_US, STOP_US - 1, -5):
        set_us(us)
        time.sleep_ms(50)
finally:
    # 途中で止めた場合 (Ctrl+C) も必ず停止信号に戻す
    set_us(STOP_US)
    print("停止しました。バッテリーを外してください")