"""
BMX055 (9軸センサ) を I2C で読み取るプログラム
対象: Raspberry Pi Pico + MicroPython

表示する値
    加速度 [g] / 角速度 [deg/s] / 地磁気 [uT] / 角度 [deg]

角度の意味
    X: X軸まわりの傾き (水平で 0)
    Y: Y軸まわりの傾き (水平で 0)
    Z: 水平方向の回転   (起動時の向きが 0)
"""

from machine import I2C, Pin
from math import atan2, degrees, sqrt
from time import sleep_ms, ticks_diff, ticks_us
import struct


# ==================================================
# 設定 (配線や基板に合わせて変更する場所)
# ==================================================
I2C_ID = 0
SDA_PIN = 0          # GP0 (1番ピン)
SCL_PIN = 1          # GP1 (2番ピン)
I2C_FREQ = 400_000   # 通信が不安定なら 100_000 にする

ACCEL_ADDRESS = 0x19  # 基板の設定により 0x18 の場合あり
GYRO_ADDRESS = 0x69   # 基板の設定により 0x68 の場合あり
MAG_ADDRESS = 0x13    # 基板の設定により 0x10 ~ 0x12 の場合あり

PRINT_INTERVAL_MS = 200   # 表示間隔 [ミリ秒]
UPDATE_INTERVAL_MS = 10   # 角度の計算間隔 [ミリ秒]

GYRO_WEIGHT = 0.98          # 角度計算でジャイロを信用する割合 (0 ~ 1)
GYRO_OFFSET_SAMPLES = 200   # 起動時にジャイロのずれを測る回数


# ==================================================
# 加速度センサ
# ==================================================
class Accelerometer:
    REG_DATA = 0x02
    REG_RANGE = 0x0F
    REG_BANDWIDTH = 0x10

    RANGE_2G = 0x03
    BANDWIDTH_62HZ = 0x0B
    G_PER_COUNT = 1 / 1024   # ±2g のとき 1g = 1024

    def __init__(self, i2c, address):
        self.i2c = i2c
        self.address = address
        self._write(self.REG_RANGE, self.RANGE_2G)
        self._write(self.REG_BANDWIDTH, self.BANDWIDTH_62HZ)

    def _write(self, register, value):
        self.i2c.writeto_mem(self.address, register, bytes([value]))

    def read(self):
        """加速度 (x, y, z) を g 単位で返す"""
        data = self.i2c.readfrom_mem(self.address, self.REG_DATA, 6)
        x, y, z = struct.unpack("<hhh", data)

        # 12ビットの値が左詰めで入っているので、右に4ビットずらす
        return (
            (x >> 4) * self.G_PER_COUNT,
            (y >> 4) * self.G_PER_COUNT,
            (z >> 4) * self.G_PER_COUNT,
        )


# ==================================================
# ジャイロセンサ
# ==================================================
class Gyroscope:
    REG_DATA = 0x02
    REG_RANGE = 0x0F
    REG_BANDWIDTH = 0x10

    RANGE_250DPS = 0x03
    BANDWIDTH_32HZ = 0x07
    DPS_PER_COUNT = 1 / 131.2   # ±250deg/s のとき 1deg/s = 131.2

    def __init__(self, i2c, address):
        self.i2c = i2c
        self.address = address
        self._write(self.REG_RANGE, self.RANGE_250DPS)
        self._write(self.REG_BANDWIDTH, self.BANDWIDTH_32HZ)

    def _write(self, register, value):
        self.i2c.writeto_mem(self.address, register, bytes([value]))

    def read(self):
        """角速度 (x, y, z) を deg/s 単位で返す"""
        data = self.i2c.readfrom_mem(self.address, self.REG_DATA, 6)
        x, y, z = struct.unpack("<hhh", data)
        return (
            x * self.DPS_PER_COUNT,
            y * self.DPS_PER_COUNT,
            z * self.DPS_PER_COUNT,
        )


# ==================================================
# 地磁気センサ
# ==================================================
class Magnetometer:
    REG_DATA = 0x42
    REG_POWER = 0x4B
    REG_MODE = 0x4C
    REG_REPEAT_XY = 0x51
    REG_REPEAT_Z = 0x52

    POWER_ON = 0x01
    MODE_NORMAL_10HZ = 0x00
    REPEAT_XY_9_TIMES = 0x04
    REPEAT_Z_15_TIMES = 0x0E

    # 測定範囲を超えたときにセンサが出す値
    OVERFLOW_XY = -4096
    OVERFLOW_Z = -16384

    def __init__(self, i2c, address):
        self.i2c = i2c
        self.address = address

        # 電源投入直後はスリープ状態なので、最初に起こす
        self._write(self.REG_POWER, self.POWER_ON)
        sleep_ms(10)

        self._load_trim_values()
        self._write(self.REG_REPEAT_XY, self.REPEAT_XY_9_TIMES)
        self._write(self.REG_REPEAT_Z, self.REPEAT_Z_15_TIMES)
        self._write(self.REG_MODE, self.MODE_NORMAL_10HZ)

    def _write(self, register, value):
        self.i2c.writeto_mem(self.address, register, bytes([value]))

    def _read_value(self, register, data_format):
        size = struct.calcsize(data_format)
        data = self.i2c.readfrom_mem(self.address, register, size)
        return struct.unpack(data_format, data)[0]

    def _load_trim_values(self):
        """センサ内に保存されている、個体ごとの補正値を読み込む"""
        self.x1 = self._read_value(0x5D, "<b")
        self.y1 = self._read_value(0x5E, "<b")
        self.z4 = self._read_value(0x62, "<h")
        self.x2 = self._read_value(0x64, "<b")
        self.y2 = self._read_value(0x65, "<b")
        self.z2 = self._read_value(0x68, "<h")
        self.z1 = self._read_value(0x6A, "<H")
        self.xyz1 = self._read_value(0x6C, "<H")
        self.z3 = self._read_value(0x6E, "<h")
        self.xy2 = self._read_value(0x70, "<b")
        self.xy1 = self._read_value(0x71, "<B")

    def read(self):
        """地磁気 (x, y, z) を uT 単位で返す。測定できないときは None"""
        data = self.i2c.readfrom_mem(self.address, self.REG_DATA, 8)
        x, y, z, hall = struct.unpack("<hhhH", data)

        # 左詰めの値を右にずらす (x, y: 13ビット / z: 15ビット / hall: 14ビット)
        x >>= 3
        y >>= 3
        z >>= 1
        hall >>= 2

        is_overflow = (
            x == self.OVERFLOW_XY
            or y == self.OVERFLOW_XY
            or z == self.OVERFLOW_Z
        )
        if is_overflow or hall == 0:
            return None

        return (
            self._compensate_xy(x, hall, self.x1, self.x2),
            self._compensate_xy(y, hall, self.y1, self.y2),
            self._compensate_z(z, hall),
        )

    # 以下の2つは、センサメーカー (Bosch) の補正計算式

    def _compensate_xy(self, raw, hall, trim1, trim2):
        ratio = self.xyz1 * 16384 / hall - 16384
        curve = self.xy2 * ratio * ratio / 268435456 + ratio * self.xy1 / 16384
        scaled = raw * (curve + 256) * (trim2 + 160) / 8192
        return (scaled + trim1 * 8) / 16

    def _compensate_z(self, raw, hall):
        numerator = (raw - self.z4) * 131072 - self.z3 * (hall - self.xyz1)
        denominator = (self.z2 + self.z1 * hall / 32768) * 4
        return numerator / denominator / 16


# ==================================================
# 角度の計算
# ==================================================
def wrap_angle(angle):
    """角度を -180 ~ 180 度の範囲に直す"""
    return (angle + 180) % 360 - 180


def tilt_from_accel(accel):
    """重力の向きから、X軸とY軸まわりの傾きを求める"""
    x, y, z = accel
    angle_x = degrees(atan2(y, z))
    angle_y = degrees(atan2(-x, sqrt(y * y + z * z)))
    return angle_x, angle_y


def measure_gyro_offset(gyroscope):
    """静止中のジャイロの平均値 (ずれ) を求める"""
    total = [0, 0, 0]
    for _ in range(GYRO_OFFSET_SAMPLES):
        for axis, value in enumerate(gyroscope.read()):
            total[axis] += value
        sleep_ms(10)
    return [value / GYRO_OFFSET_SAMPLES for value in total]


class AngleEstimator:
    """ジャイロと加速度を組み合わせて角度を求める (相補フィルタ)"""

    def __init__(self, accel, gyro_offset):
        self.gyro_offset = gyro_offset
        self.x, self.y = tilt_from_accel(accel)
        self.z = 0

    def update(self, accel, gyro, seconds):
        """前回から seconds 秒たった後の角度に更新する"""
        rate_x, rate_y, rate_z = [
            value - offset for value, offset in zip(gyro, self.gyro_offset)
        ]
        accel_x, accel_y = tilt_from_accel(accel)

        self.x = self._combine(self.x + rate_x * seconds, accel_x)
        self.y = self._combine(self.y + rate_y * seconds, accel_y)

        # Z軸の回転は重力では分からないので、ジャイロだけで求める
        self.z = wrap_angle(self.z + rate_z * seconds)

    def _combine(self, gyro_angle, accel_angle):
        """ジャイロの角度を、加速度の角度へ少しだけ近づける"""
        difference = wrap_angle(accel_angle - gyro_angle)
        return wrap_angle(gyro_angle + (1 - GYRO_WEIGHT) * difference)

    def read(self):
        """角度 (x, y, z) を度の単位で返す"""
        return self.x, self.y, self.z


# ==================================================
# メイン処理
# ==================================================
def check_connection(i2c):
    """3つのセンサが見つからなければ、エラーで止める"""
    found = i2c.scan()
    print("見つかったI2Cアドレス:", [hex(address) for address in found])

    sensors = (
        ("加速度", ACCEL_ADDRESS),
        ("ジャイロ", GYRO_ADDRESS),
        ("地磁気", MAG_ADDRESS),
    )
    for name, address in sensors:
        if address not in found:
            raise RuntimeError(
                "{}センサ ({}) が見つかりません。配線とアドレスを確認してください".format(
                    name, hex(address)
                )
            )


def format_xyz(values):
    if values is None:
        return "測定できません"
    return "X:{:8.2f}  Y:{:8.2f}  Z:{:8.2f}".format(*values)


def main():
    i2c = I2C(I2C_ID, sda=Pin(SDA_PIN), scl=Pin(SCL_PIN), freq=I2C_FREQ)
    check_connection(i2c)

    accelerometer = Accelerometer(i2c, ACCEL_ADDRESS)
    gyroscope = Gyroscope(i2c, GYRO_ADDRESS)
    magnetometer = Magnetometer(i2c, MAG_ADDRESS)
    sleep_ms(200)   # 最初の測定が終わるまで待つ

    print("ジャイロを調整中です。約2秒間、動かさないでください")
    gyro_offset = measure_gyro_offset(gyroscope)
    angle = AngleEstimator(accelerometer.read(), gyro_offset)

    last_update = ticks_us()
    last_print = last_update

    while True:
        accel = accelerometer.read()
        gyro = gyroscope.read()

        now = ticks_us()
        angle.update(accel, gyro, ticks_diff(now, last_update) / 1_000_000)
        last_update = now

        if ticks_diff(now, last_print) >= PRINT_INTERVAL_MS * 1000:
            last_print = now
            print("加速度 [g]    ", format_xyz(accel))
            print("角速度 [deg/s]", format_xyz(gyro))
            print("地磁気 [uT]   ", format_xyz(magnetometer.read()))
            print("角度 [deg]    ", format_xyz(angle.read()))
            print()

        sleep_ms(UPDATE_INTERVAL_MS)


try:
    main()
except KeyboardInterrupt:
    print("計測を終了しました")