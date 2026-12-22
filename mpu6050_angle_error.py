import math
import time
import ustruct
from machine import I2C, Pin, Timer


class mpu6050:
    def __init__(self, scl, sda):
        self.i2c = I2C(1, scl=scl, sda=sda, freq=400000)
        self.slvAddr = 0x68
        self.writeByte(0x6B, 0x80)  # レジスタをリセットする
        time.sleep(0.1)
        self.writeByte(0x6B, 0x00)  # スリープを解除する
        time.sleep(0.1)
        self.writeByte(0x1A, 0x03)  # ノイズを減らすフィルタを入れる (44Hz)

    def readXYZ(self):
        """加速度 (x, y, z) を g 単位で返す"""
        x, y, z = ustruct.unpack(">hhh", self.readByte(0x3B, 6))
        return x / 16384, y / 16384, z / 16384

    def readgyroXYZ(self):
        """角速度 (x, y, z) を deg/s 単位で返す"""
        x, y, z = ustruct.unpack(">hhh", self.readByte(0x43, 6))
        return x / 131, y / 131, z / 131

    def writeByte(self, addr, data):
        self.i2c.writeto_mem(self.slvAddr, addr, bytes([data]))

    def readByte(self, addr, num):
        return self.i2c.readfrom_mem(self.slvAddr, addr, num)


# ---------- 設定 ----------
scl = Pin(27)       # GP27 (27番ピン)
sda = Pin(26)       # GP26 (26番ピン)
K = 0.98           # 相補フィルタ係数 (ジャイロを信用する割合)
dt = 1000           # 角度の計算周期 [ms]
PRINT_EVERY = 1   # 何回計算するごとに表示するか (1回)
SAMPLES = 200      # ジャイロのずれを測る回数


# ---------- 角度の計算 ----------
def wrap(angle):
    """角度を -180 ~ 180 度の範囲に直す"""
    return (angle + 180) % 360 - 180


def calc_angle(ax, ay, az):
    """加速度から roll と pitch [deg] を求める"""
    roll = math.degrees(math.atan2(ay, az))
    pitch = math.degrees(math.atan2(-ax, math.sqrt(ay * ay + az * az)))
    return roll, pitch


def complementary_filter(gyro_angle, accel_angle):
    """ジャイロの角度を、加速度の角度へ少しだけ近づける"""
    return wrap(gyro_angle + (1 - K) * wrap(accel_angle - gyro_angle))


# ---------- 準備 ----------
snsr = mpu6050(scl, sda)

print("ジャイロを調整中です。約2秒間、動かさないでください")
offset_x = 0
offset_y = 0
for _ in range(SAMPLES):
    gyro_x, gyro_y, gyro_z = snsr.readgyroXYZ()
    offset_x += gyro_x / SAMPLES
    offset_y += gyro_y / SAMPLES
    time.sleep_ms(10)

roll_angle, pitch_angle = calc_angle(*snsr.readXYZ())  # 角度の初期値
count = 0


# ---------- タイマ割り込み関数 ----------
def callback(timer):
    global roll_angle, pitch_angle, count

    roll, pitch = calc_angle(*snsr.readXYZ())
    gyro_x, gyro_y, gyro_z = snsr.readgyroXYZ()
    gyro_x -= offset_x
    gyro_y -= offset_y

    roll_angle = complementary_filter(roll_angle + gyro_x * dt / 1000, roll)
    pitch_angle = complementary_filter(pitch_angle + gyro_y * dt / 1000, pitch)

    count += 1
    if count >= PRINT_EVERY:
        count = 0
        print('roll：', round(roll, 2), 'roll(F)：', round(roll_angle, 2),
              'pitch：', round(pitch, 2), 'pitch(F)：', round(pitch_angle, 2),
              'x軸角速度：', round(gyro_x, 2), 'y軸角速度：', round(gyro_y, 2))


timer = Timer(-1)
timer.init(period=dt, mode=Timer.PERIODIC, callback=callback)