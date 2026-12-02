#!/usr/bin/env python3
"""Minimal BNO055 raw-data reader for the Orange Pi (Python 3.6).

This module never writes calibration or offset registers and never defines the
current pose as zero.  It only selects the non-fusion AMG operating mode so the
accelerometer and gyroscope produce samples, then restores the previous mode
when closed.  Values and tilt angles remain in the physical sensor frame until
the fixed sensor-to-robot mounting transform is measured.
"""
import fcntl
import argparse
import math
import os
import struct
import sys
import time

I2C_SLAVE = 0x0703
CHIP_ID = 0x00
PAGE = 0x07
ACC = 0x08
GYR = 0x14
UNIT = 0x3B
MODE = 0x3D

MODE_CONFIG = 0x00
MODE_AMG = 0x07


class Bno055Raw:
    """Read raw SI-unit samples without calibration writes or pose zeroing."""

    def __init__(self, bus=1, addr=0x28):
        self.fd = os.open('/dev/i2c-%d' % bus, os.O_RDWR)
        fcntl.ioctl(self.fd, I2C_SLAVE, addr)
        self.old_page = self._read(PAGE)[0]
        if self.old_page != 0:
            os.close(self.fd)
            self.fd = None
            raise OSError('BNO055 register page is %d, expected page 0' % self.old_page)
        if self._read(CHIP_ID)[0] != 0xA0:
            self.close()
            raise OSError('device at 0x%02X is not a BNO055' % addr)
        self.unit = self._read(UNIT)[0]
        self.old_mode = self._read(MODE)[0] & 0x0F
        if self.old_mode != MODE_CONFIG:
            self._set_mode(MODE_CONFIG)
        self._set_mode(MODE_AMG)

    def _read(self, reg, size=1):
        for attempt in range(3):
            try:
                os.write(self.fd, bytes([reg]))
                return os.read(self.fd, size)
            except OSError:
                if attempt == 2:
                    raise
                time.sleep(0.002)

    def _write(self, reg, value):
        os.write(self.fd, bytes([reg, value]))

    def _set_mode(self, mode):
        self._write(MODE, mode)
        time.sleep(0.03)

    def sample(self):
        # ACC..GYR is one contiguous block. Magnetometer bytes in the middle are ignored.
        data = self._read(ACC, 18)
        accel_raw = struct.unpack('<3h', data[0:6])
        gyro_raw = struct.unpack('<3h', data[12:18])
        if self.unit & 0x01:  # mg
            accel = [v * 0.00980665 for v in accel_raw]
        else:                 # 100 LSB per m/s^2
            accel = [v / 100.0 for v in accel_raw]
        if self.unit & 0x02:  # 900 LSB per rad/s
            gyro = [v / 900.0 for v in gyro_raw]
        else:                 # 16 LSB per degree/s
            gyro = [math.radians(v / 16.0) for v in gyro_raw]
        ax, ay, az = accel
        tilt = [math.atan2(-ax, math.hypot(ay, az)), math.atan2(ay, az)]
        return {'accel': accel, 'gyro': gyro, 'tilt': tilt}

    def close(self):
        if getattr(self, 'fd', None) is None:
            return
        try:
            if hasattr(self, 'old_mode'):
                self._set_mode(MODE_CONFIG)
            if hasattr(self, 'old_mode') and self.old_mode != MODE_CONFIG:
                self._set_mode(self.old_mode)
        finally:
            os.close(self.fd)
            self.fd = None


def main():
    ap = argparse.ArgumentParser(description='Read raw BNO055 axes; does not move servos or zero IMU')
    ap.add_argument('--bus', type=int, default=1)
    ap.add_argument('--addr', type=lambda s: int(s, 0), default=0x28)
    ap.add_argument('--rate', type=float, default=20.0)
    args = ap.parse_args()
    imu = Bno055Raw(args.bus, args.addr)
    try:
        while True:
            sample = imu.sample()
            accel = sample['accel']
            gyro = [math.degrees(v) for v in sample['gyro']]
            tilt = [math.degrees(v) for v in sample['tilt']]
            sys.stdout.write('\raccel %+.2f %+.2f %+.2f m/s2  '
                             'gyro %+.1f %+.1f %+.1f deg/s  tilt %+.1f %+.1f deg   '
                             % (tuple(accel) + tuple(gyro) + tuple(tilt)))
            sys.stdout.flush()
            time.sleep(1.0 / args.rate)
    except KeyboardInterrupt:
        print()
    finally:
        imu.close()


if __name__ == '__main__':
    main()
