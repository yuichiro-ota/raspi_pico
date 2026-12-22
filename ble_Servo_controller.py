"""
ゲームパッドでサーボ DS3218 (270度タイプ) を1度ずつ回すプログラム
対象: Raspberry Pi Pico W / Pico 2 W + MicroPython
blegamepad.py を Pico 本体に保存しておくこと

L ボタン: 1回押すと 1 度増える (左回転)
R ボタン: 1回押すと 1 度減る   (右回転)
押し続けると、離すまで 1 度ずつ動き続ける
"""

from time import sleep_ms, ticks_add, ticks_diff, ticks_ms

import bluetooth
from machine import PWM, Pin

from blegamepad import connect_gamepad, gamepad


# ==================================================
# 設定
# ==================================================
PAD_ADDRESS = "03:00:00:12:40:E9"

SERVO_PIN = 17        # GP17 (基板の22番ピン)
FREQUENCY = 50        # サーボの信号の周波数 [Hz]

MAX_ANGLE = 270       # サーボの最大角度 [度]
MIN_PULSE_US = 500    # 0度のときのパルス幅 [マイクロ秒]
MAX_PULSE_US = 2500   # 最大角度のときのパルス幅 [マイクロ秒]

START_ANGLE = 0       # つながった直後の角度 [度]
STEP_ANGLE = 1        # 1回に動かす角度 [度]
HOLD_MS = 400         # これより長く押すと、連続で動き始める [ミリ秒]
REPEAT_MS = 20        # 連続で動くときの間隔 [ミリ秒] (小さいほど速い)
PRINT_MS = 100        # 角度を表示する間隔 [ミリ秒]


# ==================================================
# サーボ
# ==================================================
class Servo:
    def __init__(self, pin):
        self.pwm = PWM(Pin(pin))
        self.pwm.freq(FREQUENCY)

    def move_to(self, angle):
        """指定した角度 (0 ~ MAX_ANGLE) へ動かす"""
        pulse_range = MAX_PULSE_US - MIN_PULSE_US
        pulse_us = MIN_PULSE_US + pulse_range * angle / MAX_ANGLE
        self.pwm.duty_ns(int(pulse_us * 1000))

    def stop(self):
        """信号を止める (サーボの力が抜けることがある)"""
        self.pwm.deinit()


# ==================================================
# メイン処理
# ==================================================
def limit_angle(angle):
    """角度を 0 ~ MAX_ANGLE に収める"""
    return max(0, min(MAX_ANGLE, angle))


def read_direction(state):
    """L だけなら 1 (増加)、R だけなら -1 (減少)、それ以外は 0 を返す"""
    return int(bool(state.btnL)) - int(bool(state.btnR))


def control_servo(pad, servo):
    """つながっている間、ボタンに合わせてサーボを動かす"""
    angle = START_ANGLE
    servo.move_to(angle)
    print("角度:", angle)

    last_direction = 0
    next_move = ticks_ms()     # 次に動かす時刻
    printed_angle = angle
    last_print = ticks_ms()

    while pad.is_connected():
        now = ticks_ms()
        direction = read_direction(pad.status())
        is_new_press = direction != last_direction
        last_direction = direction

        # 押した瞬間に1回、押し続けたら REPEAT_MS ごとに動かす
        if direction != 0 and (is_new_press or ticks_diff(now, next_move) >= 0):
            angle = limit_angle(angle + direction * STEP_ANGLE)
            servo.move_to(angle)
            next_move = ticks_add(now, HOLD_MS if is_new_press else REPEAT_MS)

        if angle != printed_angle and ticks_diff(now, last_print) >= PRINT_MS:
            print("角度:", angle)
            printed_angle = angle
            last_print = now

        sleep_ms(5)


def main():
    ble = bluetooth.BLE()
    pad = gamepad(ble)
    servo = None

    try:
        if not connect_gamepad(pad, PAD_ADDRESS):
            print("つながりませんでした")
            return
        print("つながりました。L / R ボタンで操作してください")
        servo = Servo(SERVO_PIN)
        control_servo(pad, servo)
        print("切断されました")
    except KeyboardInterrupt:
        print("終了しました")
    finally:
        if servo:
            servo.stop()
        ble.active(False)


main()