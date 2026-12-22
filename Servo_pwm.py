"""
サーボ DS3218 (270度タイプ) を30度ずつ回すプログラム
対象: Raspberry Pi Pico + MicroPython

0 → 30 → 60 → ... → 270 → 240 → ... → 0 をくり返す
"""

from machine import PWM, Pin
from time import sleep_ms


# ==================================================
# 設定
# ==================================================
SERVO_PIN = 17        # GP17 (基板の22番ピン)
FREQUENCY = 50        # サーボの信号の周波数 [Hz]

MAX_ANGLE = 270       # サーボの最大角度 [度]
MIN_PULSE_US = 500    # 0度のときのパルス幅 [マイクロ秒]
MAX_PULSE_US = 2500   # 最大角度のときのパルス幅 [マイクロ秒]

STEP_ANGLE = 30       # 1回に動かす角度 [度]
WAIT_MS = 1000        # 1回動かすごとに待つ時間 [ミリ秒]


# ==================================================
# サーボ
# ==================================================
class Servo:
    def __init__(self, pin):
        self.pwm = PWM(Pin(pin))
        self.pwm.freq(FREQUENCY)

    def move_to(self, angle):
        """指定した角度 (0 ~ MAX_ANGLE) へ動かす"""
        angle = max(0, min(MAX_ANGLE, angle))
        pulse_range = MAX_PULSE_US - MIN_PULSE_US
        pulse_us = MIN_PULSE_US + pulse_range * angle / MAX_ANGLE
        self.pwm.duty_ns(int(pulse_us * 1000))

    def stop(self):
        """信号を止める (サーボの力が抜けることがある)"""
        self.pwm.deinit()


# ==================================================
# メイン処理
# ==================================================
def main():
    servo = Servo(SERVO_PIN)
    going = range(0, MAX_ANGLE, STEP_ANGLE)           # 0, 30, ..., 240
    returning = range(MAX_ANGLE, 0, -STEP_ANGLE)      # 270, 240, ..., 30

    try:
        while True:
            for angles in (going, returning):
                for angle in angles:
                    print("角度:", angle)
                    servo.move_to(angle)
                    sleep_ms(WAIT_MS)
    except KeyboardInterrupt:
        print("終了しました")
    finally:
        servo.stop()


main()