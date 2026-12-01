#!/usr/bin/env python3
"""BNO055 检查（在机器人的 Orange Pi 上运行，Python 3.6，不需要 smbus / ROS，不动舵机）。

    python3 imu_test.py [--seconds 5] [--live] [--bus 1] [--addr 0x28]

读芯片 ID、自检和状态，切到 6 轴融合（IMU 模式，不用磁力计），统计姿态、重力和陀螺仪噪声，
结束后恢复原来的模式。--live 持续显示姿态，用手倾斜机器人看方向，Ctrl+C 结束。
"""
import argparse
import fcntl
import math
import os
import struct
import sys
import time

I2C_SLAVE = 0x0703
CHIP_ID, ACC, GYR, EUL, QUA, GRV, TEMP, CALIB, SELFTEST, STATUS, ERR, UNIT, MODE, PAGE = (
    0x00, 0x08, 0x14, 0x1A, 0x20, 0x2E, 0x34, 0x35, 0x36, 0x39, 0x3A, 0x3B, 0x3D, 0x07)
MODE_CONFIG, MODE_IMU = 0x00, 0x08


class Bno055:
    def __init__(self, bus, addr):
        self.fd = os.open('/dev/i2c-%d' % bus, os.O_RDWR)
        fcntl.ioctl(self.fd, I2C_SLAVE, addr)

    def read(self, reg, n=1):
        for i in range(3):
            try:
                os.write(self.fd, bytes([reg]))
                return os.read(self.fd, n)
            except OSError:
                if i == 2:
                    raise
                time.sleep(0.002)

    def write(self, reg, value):
        os.write(self.fd, bytes([reg, value]))

    def vec(self, reg, scale, n=3):
        return [v / scale for v in struct.unpack('<%dh' % n, self.read(reg, 2 * n))]

    def mode(self, m):
        self.write(MODE, m)
        time.sleep(0.03 if m == MODE_CONFIG else 0.02)


def pitch_roll(g):
    """重力向量 → 绕传感器两个水平轴的倾角（度），传感器坐标系。"""
    x, y, z = g
    return math.degrees(math.atan2(-x, math.hypot(y, z))), math.degrees(math.atan2(y, z))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bus', type=int, default=1)
    ap.add_argument('--addr', type=lambda s: int(s, 0), default=0x28)
    ap.add_argument('--seconds', type=float, default=5.0)
    ap.add_argument('--live', action='store_true')
    a = ap.parse_args()
    imu = Bno055(a.bus, a.addr)
    cid = imu.read(CHIP_ID)[0]
    print('芯片 ID 0x%02X %s' % (cid, '(BNO055)' if cid == 0xA0 else '不是 BNO055!'))
    if cid != 0xA0:
        sys.exit(1)
    imu.write(PAGE, 0)
    st = imu.read(SELFTEST)[0]
    print('自检 加速度 %s 磁力计 %s 陀螺仪 %s 处理器 %s' % tuple(
        '通过' if st >> i & 1 else '失败' for i in range(4)))
    old, unit = imu.read(MODE)[0] & 0x0F, imu.read(UNIT)[0]
    print('原来的模式 0x%02X 单位 0x%02X 状态 %d 错误 %d' % (
        old, unit, imu.read(STATUS)[0], imu.read(ERR)[0]))
    try:
        imu.mode(MODE_CONFIG)
        imu.mode(MODE_IMU)
        time.sleep(0.6)
        print('6 轴融合: 状态 %d (5 = 融合运行中) 错误 %d 温度 %d C' % (
            imu.read(STATUS)[0], imu.read(ERR)[0], imu.read(TEMP)[0]))
        deg = 1.0 if unit & 0x04 else 16.0  # 欧拉角默认 16 LSB/度
        rows, errors, t0, nxt = [], 0, time.time(), time.time()
        while a.live:  # only what is shown, nothing stored; newest values only
            try:
                g, w = imu.vec(GRV, 100.0), imu.vec(GYR, 16.0)
                p, r = pitch_roll(g)
                sys.stdout.write('\r倾角A %+6.1f 倾角B %+6.1f 度  重力 %+5.2f %+5.2f %+5.2f  '
                                 '陀螺 %+6.1f %+6.1f %+6.1f 度/s ' % ((p, r) + tuple(g) + tuple(w)))
                sys.stdout.flush()
            except OSError:
                errors += 1
            time.sleep(0.03)
        while time.time() - t0 < a.seconds:
            try:
                g, w, q = imu.vec(GRV, 100.0), imu.vec(GYR, 16.0), imu.vec(QUA, 16384.0, 4)
                rows.append((time.time() - t0, g, w, q, imu.vec(ACC, 100.0)))
            except OSError:
                errors += 1
            nxt += 0.01
            time.sleep(max(0.0, nxt - time.time()))
    except KeyboardInterrupt:
        print()
    finally:
        c = imu.read(CALIB)[0]
        imu.mode(MODE_CONFIG)
        if old != MODE_CONFIG:
            imu.mode(old)
        print('已恢复模式 0x%02X' % (imu.read(MODE)[0] & 0x0F))
    if a.live or not rows:
        return
    mean = lambda v: sum(v) / len(v)
    sd = lambda v: math.sqrt(sum((x - mean(v)) ** 2 for x in v) / len(v))
    col = lambda k, i: [r[k][i] for r in rows]
    print('读了 %d 次，%.0f Hz，失败 %d 次，单次最长间隔 %.0f ms' % (
        len(rows), len(rows) / rows[-1][0], errors,
        1000 * max(b[0] - x[0] for x, b in zip(rows, rows[1:]))))
    g = [mean(col(1, i)) for i in range(3)]
    print('重力 %+.2f %+.2f %+.2f  大小 %.2f m/s2（应约 9.8）' % (tuple(g) + (math.sqrt(sum(v * v for v in g)),)))
    ac = [mean(col(4, i)) for i in range(3)]
    print('加速度计 大小 %.2f，噪声 %s' % (math.sqrt(sum(v * v for v in ac)), ['%.3f' % sd(col(4, i)) for i in range(3)]))
    pr = [pitch_roll(r[1]) for r in rows]
    print('倾角 %.2f / %.2f 度，抖动 %.3f / %.3f 度' % (mean([x[0] for x in pr]), mean([x[1] for x in pr]),
                                                sd([x[0] for x in pr]), sd([x[1] for x in pr])))
    print('陀螺仪 零偏 %s 度/s 噪声 %s' % (['%.2f' % mean(col(2, i)) for i in range(3)], ['%.2f' % sd(col(2, i)) for i in range(3)]))
    qn = [math.sqrt(sum(v * v for v in r[3])) for r in rows]
    print('四元数模长 %.4f（应为 1）' % mean(qn))
    print('不同的重力读数 %d 个 / %d（都一样说明数据没在更新）' % (len(set(tuple(r[1]) for r in rows)), len(rows)))
    print('校准 系统 %d 陀螺 %d 加速度 %d 磁 %d（0~3）' % (c >> 6, c >> 4 & 3, c >> 2 & 3, c & 3))


if __name__ == '__main__':
    main()
