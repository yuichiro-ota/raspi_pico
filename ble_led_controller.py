"""
ゲームパッドで LED を光らせるプログラム
対象: Raspberry Pi Pico W / Pico 2 W + MicroPython
blegamepad.py を Pico 本体に保存しておくこと

A ボタン      : 押している間、いちばん明るく光る
左スティック  : 倒すほど明るくなり、離すと消える (どの方向でもよい)
"""

from math import sqrt
from time import sleep_ms

import bluetooth
from machine import PWM, Pin

from blegamepad import connect_gamepad, gamepad


# ==================================================
# 設定
# ==================================================
PAD_ADDRESS = "03:00:00:12:40:E9"
LED_PIN = 16          # GP16 (21番ピン)
LED_FREQUENCY = 1000  # 点滅の速さ [Hz] (目には点きっぱなしに見える)
STICK_DEAD_ZONE = 10  # これより小さい傾きは 0 とみなす
STICK_MAX = 127       # いっぱいに倒したときの値


def stick_to_percent(x, y):
    """スティックを倒した量を 0 ~ 100 % にする"""
    tilt = sqrt(x * x + y * y)
    ratio = (tilt - STICK_DEAD_ZONE) / (STICK_MAX - STICK_DEAD_ZONE)
    return round(100 * max(0, min(1, ratio)))


def set_brightness(led, percent):
    """明るさを 0 ~ 100 % で設定する"""
    ratio = percent / 100
    # 目には暗い側の変化が大きく見えるので、2乗して自然な変化にする
    led.duty_u16(int(65535 * ratio * ratio))


def main():
    led = PWM(Pin(LED_PIN))
    led.freq(LED_FREQUENCY)
    set_brightness(led, 0)
    ble = bluetooth.BLE()
    pad = gamepad(ble)

    try:
        if not connect_gamepad(pad, PAD_ADDRESS):
            print("つながりませんでした")
            return
        print("つながりました。A ボタンか左スティックで操作してください")

        last_percent = 0
        while pad.is_connected():
            state = pad.status()
            if state.btnA:
                percent = 100
            else:
                percent = stick_to_percent(state.axes[0], state.axes[1])

            if percent != last_percent:   # 変化したときだけ処理する
                last_percent = percent
                set_brightness(led, percent)
                print("明るさ:", percent, "%")
            sleep_ms(20)

        print("切断されました")
    except KeyboardInterrupt:
        print("終了しました")
    finally:
        set_brightness(led, 0)
        led.deinit()
        ble.active(False)


main()
