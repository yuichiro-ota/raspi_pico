"""
MPU6050 のロール角に合わせて、サーボ DS3218 を滑らかに回すプログラム
対象: Raspberry Pi Pico + MicroPython

ロール角 0 ~ 90 度を、サーボの 0 ~ 270 度に対応させて連続的に動かす
"""

from machine import I2C, PWM, Pin
from math import atan2, degrees
from time import sleep_ms, ticks_diff, ticks_us
import struct


# ==================================================
# 設定
# ==================================================
# MPU6050
I2C_ID = 1           # GP26/GP27 は 1
SDA_PIN = 26         # GP26 (31番ピン)
SCL_PIN = 27         # GP27 (32番ピン)
I2C_FREQ = 400_000   # 通信が不安定なら 100_000 にする
MPU6050_ADDRESS = 0x68

# サーボ
SERVO_PIN = 17        # GP17 (22番ピン)
SERVO_FREQUENCY = 50  # [Hz]
SERVO_MAX_ANGLE = 270 # [度]
MIN_PULSE_US = 500    # 0度のときのパルス幅
MAX_PULSE_US = 2500   # 270度のときのパルス幅

# 動かし方 (ロール角の範囲を、サーボの範囲に対応させる)
ROLL_MIN = 0          # このロール角でサーボが SERVO_MIN になる
ROLL_MAX = 90         # このロール角でサーボが SERVO_MAX になる
SERVO_MIN = 0
SERVO_MAX = 270

SMOOTHNESS = 0.8      # 大きいほど滑らかだが遅れる (0 ~ 0.99)
MIN_MOVE = 0.5        # これより小さい変化では動かさない (震え防止) [度]

# 角度の計算
UPDATE_INTERVAL_MS = 10
PRINT_INTERVAL_MS = 200
GYRO_WEIGHT = 0.98          # ジャイロを信用する割合 (0 ~ 1)
GYRO_OFFSET_SAMPLES = 200   # 起動時にジャイロのずれを測る回数


# ==================================================
# センサ
# ==================================================
class MPU6050:
    REG_FILTER = 0x1A
    REG_ACCEL = 0x3B
    REG_GYRO = 0x43
    REG_POWER = 0x6B

    RESET = 0x80
    WAKE_UP = 0x00
    FILTER_44HZ = 0x03

    G_PER_COUNT = 1 / 16384   # ±2g のとき
    DPS_PER_COUNT = 1 / 131   # ±250deg/s のとき

    def __init__(self, i2c, address):
        self.i2c = i2c
        self.address = address
        self._write(self.REG_POWER, self.RESET)
        sleep_ms(100)
        self._write(self.REG_POWER, self.WAKE_UP)
        sleep_ms(100)
        self._write(self.REG_FILTER, self.FILTER_44HZ)

    def _write(self, register, value):
        self.i2c.writeto_mem(self.address, register, bytes([value]))

    def _read_xyz(self, register, scale):
        data = self.i2c.readfrom_mem(self.address, register, 6)
        x, y, z = struct.unpack(">hhh", data)
        return x * scale, y * scale, z * scale

    def read_accel(self):
        """加速度 (x, y, z) を g 単位で返す"""
        return self._read_xyz(self.REG_ACCEL, self.G_PER_COUNT)

    def read_gyro(self):
        """角速度 (x, y, z) を deg/s 単位で返す"""
        return self._read_xyz(self.REG_GYRO, self.DPS_PER_COUNT)


# ==================================================
# サーボ
# ==================================================
class Servo:
    def __init__(self, pin):
        self.pwm = PWM(Pin(pin))
        self.pwm.freq(SERVO_FREQUENCY)

    def move_to(self, angle):
        """指定した角度 (0 ~ SERVO_MAX_ANGLE) へ動かす"""
        angle = max(0, min(SERVO_MAX_ANGLE, angle))
        pulse_range = MAX_PULSE_US - MIN_PULSE_US
        pulse_us = MIN_PULSE_US + pulse_range * angle / SERVO_MAX_ANGLE
        self.pwm.duty_ns(int(pulse_us * 1000))

    def stop(self):
        self.pwm.deinit()


# ==================================================
# ロール角の計算
# ==================================================
def wrap_angle(angle):
    """角度を -180 ~ 180 度の範囲に直す"""
    return (angle + 180) % 360 - 180


def roll_from_accel(accel):
    """重力の向きからロール角を求める"""
    _x, y, z = accel
    return degrees(atan2(y, z))


def complementary_filter(gyro_angle, accel_angle):
    """ジャイロの角度を、加速度の角度へ少しだけ近づける"""
    difference = wrap_angle(accel_angle - gyro_angle)
    return wrap_angle(gyro_angle + (1 - GYRO_WEIGHT) * difference)


def measure_gyro_offset(sensor):
    """静止中のジャイロ X の平均値 (ずれ) を求める"""
    total = 0
    for _ in range(GYRO_OFFSET_SAMPLES):
        total += sensor.read_gyro()[0]
        sleep_ms(10)
    return total / GYRO_OFFSET_SAMPLES


# ==================================================
# ロール角 → サーボの角度
# ==================================================
def roll_to_servo(roll):
    """ロール角に対応するサーボの角度を求める"""
    ratio = (roll - ROLL_MIN) / (ROLL_MAX - ROLL_MIN)
    ratio = max(0, min(1, ratio))
    return SERVO_MIN + (SERVO_MAX - SERVO_MIN) * ratio


# ==================================================
# メイン処理
# ==================================================
def main():
    i2c = I2C(I2C_ID, sda=Pin(SDA_PIN), scl=Pin(SCL_PIN), freq=I2C_FREQ)
    sensor = MPU6050(i2c, MPU6050_ADDRESS)

    print("ジャイロを調整中です。約2秒間、動かさないでください")
    gyro_offset = measure_gyro_offset(sensor)
    roll = roll_from_accel(sensor.read_accel())

    servo = Servo(SERVO_PIN)
    smooth_angle = roll_to_servo(roll)   # 滑らかにした目標角度
    servo_angle = smooth_angle           # サーボに最後に送った角度
    servo.move_to(servo_angle)

    last_update = ticks_us()
    last_print = last_update

    try:
        while True:
            accel_roll = roll_from_accel(sensor.read_accel())
            roll_rate = sensor.read_gyro()[0] - gyro_offset

            now = ticks_us()
            seconds = ticks_diff(now, last_update) / 1_000_000
            last_update = now
            roll = complementary_filter(roll + roll_rate * seconds, accel_roll)

            # 目標へ一気に動かさず、少しずつ近づける
            target = roll_to_servo(roll)
            smooth_angle += (1 - SMOOTHNESS) * (target - smooth_angle)

            if abs(smooth_angle - servo_angle) >= MIN_MOVE:
                servo_angle = smooth_angle
                servo.move_to(servo_angle)

            if ticks_diff(now, last_print) >= PRINT_INTERVAL_MS * 1000:
                last_print = now
                print("ロール角:{:7.2f}  サーボ:{:7.2f}".format(
                    roll, servo_angle))

            sleep_ms(UPDATE_INTERVAL_MS)
    finally:
        servo.stop()


try:
    main()
except KeyboardInterrupt:
    print("終了しました")