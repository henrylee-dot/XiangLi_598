#!/usr/bin/env python3
"""用手摆机器人，把 16 个关节的角度连续记录下来（只读，不开力矩）。

电脑上（U2D2 插电脑）或机器人的 Orange Pi 上都能用（Python 3.6，不需要 ROS / numpy）：
    python3 record_pose.py [--out 文件名.csv] [--port /dev/ttyUSB0] [--rate 25]
运行中：  回车 = 打一个标记（例如：1 站直、2 半蹲、3 全蹲……按顺序）
          q 回车 或 Ctrl+C = 结束并保存
CSV 每行：时间(秒)、标记号(0 = 没有)、16 个角度(°，仿真的关节方向)、16 个原始位置、电压中位
角度按 real_robot_calibration.yaml 换算；舵机有力矩时手摆不动，程序会提示，不会替你关。
"""
import argparse
import csv
import os
import select
import sys
import time

import yaml
from dynamixel_sdk import COMM_SUCCESS, GroupSyncRead, PacketHandler, PortHandler

DEG = 57.29578
HERE = os.path.dirname(os.path.abspath(__file__))
START, LENGTH = 24, 27  # 24..50：力矩开关、目标力矩、位置、负载、电压、温度、错误


def find_calibration():
    for p in (os.path.join(HERE, 'real_robot_calibration.yaml'),
              os.path.join(HERE, '..', 'config', 'real_robot_calibration.yaml')):
        if os.path.exists(p):
            return p
    sys.exit('找不到 real_robot_calibration.yaml')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=time.strftime('pose_%Y%m%d_%H%M%S.csv'))
    ap.add_argument('--port', default='/dev/ttyUSB0')
    ap.add_argument('--rate', type=float, default=25.0)
    args = ap.parse_args()
    with open(find_calibration()) as f:
        cal = yaml.safe_load(f)
    names = list(cal['joints'])
    port, packet = PortHandler(args.port), PacketHandler(2.0)
    try:
        port.openPort()
        port.setBaudRate(1000000)
    except Exception as e:  # noqa: BLE001
        sys.exit('打不开 %s：%s（U2D2 插好、挂载好了吗？有没有别的程序占用？）' % (args.port, e))
    reader = GroupSyncRead(port, packet, START, LENGTH)
    for n in names:
        reader.addParam(cal['joints'][n]['id'])

    def read():
        for _ in range(3):
            if reader.txRxPacket() == COMM_SUCCESS:
                return {n: {'torque': reader.getData(cal['joints'][n]['id'], 24, 1),
                            'pos': reader.getData(cal['joints'][n]['id'], 37, 2),
                            'volt': reader.getData(cal['joints'][n]['id'], 45, 1) / 10.0}
                        for n in names}
        return None

    first = read()
    if first is None:
        sys.exit('16 个舵机没有全部回应，先用 dxl_scan.py 检查')
    on = [n for n in names if first[n]['torque']]
    if on:
        sys.exit('这些舵机的力矩还开着，手摆不动：%s\n先断电重启机器人再来。' % ', '.join(on))

    out = open(args.out, 'w', newline='')
    w = csv.writer(out)
    w.writerow(['t', 'mark'] + names + ['raw_' + n for n in names] + ['volt'])
    print('开始记录到 %s\n慢慢摆。回车 = 打标记，q 回车 = 结束' % os.path.abspath(args.out))
    t0, mark, rows, misses, marks = time.time(), 0, 0, 0, []
    try:
        while True:
            t = time.time()
            s = read()
            this_mark = 0
            if select.select([sys.stdin], [], [], 0)[0]:
                line = sys.stdin.readline()
                if line == '' or line.strip().lower() == 'q':
                    break
                if s is not None:
                    mark += 1
                    this_mark = mark
            if s is None:
                misses += 1
            else:
                ang = {n: (s[n]['pos'] - cal['joints'][n]['center'])
                       / (cal['joints'][n]['sign'] * cal['units_per_rad']) * DEG for n in names}
                volts = sorted(v['volt'] for v in s.values())
                w.writerow(['%.3f' % (t - t0), this_mark] + ['%.1f' % ang[n] for n in names]
                           + [s[n]['pos'] for n in names] + ['%.1f' % volts[len(volts) // 2]])
                rows += 1
                tilt = {side: sign * (ang[side + '_thigh_joint'] + ang[side + '_knee_joint']
                                      - ang[side + '_ankle_joint'])
                        for side, sign in (('l', 1), ('r', -1))}
                if this_mark:
                    marks.append((this_mark, t - t0, ang, tilt))
                    out.flush()
                    print('\r\033[K标记 %d  %.1f s  大腿 %.0f/%.0f  膝 %.0f/%.0f  踝 %.0f/%.0f  上身相对脚底 %+.0f/%+.0f 度' % (
                        this_mark, t - t0, ang['l_thigh_joint'], -ang['r_thigh_joint'],
                        -ang['l_knee_joint'], ang['r_knee_joint'], -ang['l_ankle_joint'],
                        ang['r_ankle_joint'], tilt['l'], tilt['r']))
                sys.stdout.write('\r\033[K%5.1f s  左/右 大腿 %4.0f/%4.0f  膝 %4.0f/%4.0f  踝 %4.0f/%4.0f  '
                                 '髋侧 %3.0f/%3.0f  上身相对脚底 %+4.0f/%+4.0f 度' % (
                                     t - t0, ang['l_thigh_joint'], -ang['r_thigh_joint'],
                                     -ang['l_knee_joint'], ang['r_knee_joint'],
                                     -ang['l_ankle_joint'], ang['r_ankle_joint'],
                                     ang['l_hip_joint'], ang['r_hip_joint'], tilt['l'], tilt['r']))
                sys.stdout.flush()
            time.sleep(max(0.0, 1.0 / args.rate - (time.time() - t)))
    except KeyboardInterrupt:
        pass
    finally:
        out.close()
        port.closePort()
    print('\n保存 %s：%d 行，%.1f 秒，读失败 %d 次，标记 %d 个' % (
        os.path.abspath(args.out), rows, time.time() - t0, misses, len(marks)))


if __name__ == '__main__':
    main()
