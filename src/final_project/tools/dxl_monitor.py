#!/usr/bin/env python3
"""实时监视 Dynamixel 总线：不停地读 16 个舵机的在线状态、位置、负载、电压、温度和硬件错误，
全屏原地刷新（curses，窗口太小时多出的行会被截掉），掉线 / 恢复 / 报警会记在下方的事件列表里。只读，不开力矩，舵机不会动。
适合一边插拔、换线一边看哪个舵机掉了。Ctrl+C 退出。

用法（系统 python3，需要先 source /opt/ros/noetic/setup.bash；没有串口权限时前面加 sg dialout -c）:
    python3 dxl_monitor.py [串口，默认 /dev/ttyUSB0] [--rate 刷新频率Hz，默认 5]
"""
import argparse
import curses
import locale
import time
from collections import deque

from dynamixel_sdk import COMM_SUCCESS, PacketHandler, PortHandler

from dxl_scan import ID_NAMES

# XL-320 控制表（Protocol 2.0）：从 37 开始一次读 14 字节，37..50
ADDR_START, LENGTH = 37, 14
OFF_POS, OFF_LOAD, OFF_VOLT, OFF_TEMP, OFF_HWERR = 0, 4, 8, 9, 13  # 相对 37 的偏移
ADDR_TORQUE_ENABLE = 24
HW_ERRORS = {1: '过载', 2: '过热', 4: '输入电压异常'}  # Hardware Error Status 各位
EXTRA_IDS = list(range(17, 31))  # 偶尔扫一下：恢复出厂的舵机会变成别的 ID（出厂是 1）


def hw_text(code):
    return '、'.join(t for bit, t in HW_ERRORS.items() if code & bit) or '-'


def read_servo(port, packet, dxl_id):
    """返回 dict，读不到返回 None。"""
    data, result, error = packet.readTxRx(port, dxl_id, ADDR_START, LENGTH)
    if result != COMM_SUCCESS or len(data) < LENGTH:
        return None
    pos = data[OFF_POS] | data[OFF_POS + 1] << 8
    load = data[OFF_LOAD] | data[OFF_LOAD + 1] << 8
    torque, r2, _ = packet.read1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE)
    return dict(pos=pos, angle=(pos - 512) * 0.293,
                load=(load % 1024) / 10.23 * (-1 if load >= 1024 else 1),  # % 最大扭矩，负 = 顺时针
                volt=data[OFF_VOLT] / 10, temp=data[OFF_TEMP], hw=data[OFF_HWERR],
                status_err=error, torque=torque if r2 == COMM_SUCCESS else None)


def run(screen, port, packet, args):
    curses.curs_set(0)
    screen.nodelay(True)
    curses.start_color(); curses.use_default_colors()
    for n, c in enumerate((curses.COLOR_GREEN, curses.COLOR_RED, curses.COLOR_YELLOW), 1):
        curses.init_pair(n, c, -1)
    GREEN, RED, YELLOW = (curses.color_pair(n) for n in (1, 2, 3))
    online = {}                    # id -> 上一轮是否在线
    fail_streak = {i: 0 for i in ID_NAMES}
    hw_seen = {}                   # id -> 上次读到的硬件错误码
    events = deque(maxlen=10)      # (文字, 颜色)
    extra_found, last_extra = [], 0.0
    t_start = time.time()
    while True:
        t0 = time.time()
        rows = {i: read_servo(port, packet, i) for i in ID_NAMES}
        stamp = time.strftime('%H:%M:%S')
        for i, r in rows.items():
            ok = r is not None
            fail_streak[i] = 0 if ok else fail_streak[i] + 1
            if i in online and ok != online[i]:
                events.appendleft((f"{stamp}  ID {i:2d} {ID_NAMES[i]} " + ("恢复在线" if ok else "掉线"),
                                   GREEN if ok else RED))
            hw = r['hw'] if ok else 0
            if hw and hw != hw_seen.get(i, 0):
                events.appendleft((f"{stamp}  ID {i:2d} {ID_NAMES[i]} 硬件报警：{hw_text(hw)}", RED))
            if ok:
                hw_seen[i] = hw
            online[i] = ok
        if time.time() - last_extra > 5.0:  # 每 5 秒扫一次额外 ID
            last_extra = time.time()
            new = [i for i in EXTRA_IDS if packet.ping(port, i)[1] == COMM_SUCCESS]
            if new and new != extra_found:
                events.appendleft((f"{stamp}  发现额外的 ID：{new}（可能是换上 / 恢复出厂的舵机）", YELLOW))
            extra_found = new

        n_on = sum(online.values())
        volts = sorted(r['volt'] for r in rows.values() if r)
        lines = [[(f"Dynamixel 实时监视  {args.port} 1 Mbps   运行 {time.time() - t_start:4.0f} s   ", 0),
                  (f"在线 {n_on}/16", GREEN if n_on == 16 else RED),
                  ((f"   电压中位 {volts[len(volts) // 2]:.1f} V" if volts else '') + "   q / Ctrl+C 退出", 0)],
                 [],
                 [(" ID  部位          状态  力矩  角度(°)  负载(%)  电压(V)  温度(°C)  硬件错误", curses.A_BOLD)]]
        for i, r in rows.items():
            name = f"{i:3d}  {ID_NAMES[i]:12s}  "
            if r is None:
                lines.append([(name, 0), ("掉线", RED | curses.A_BOLD), (f"  连续 {fail_streak[i]} 次读不到", 0)])
                continue
            tq = {1: '开', 0: '关'}.get(r['torque'], '?')
            lines.append([(name, 0), ("报警" if r['hw'] else "在线", RED if r['hw'] else GREEN),
                          (f"   {tq}  {r['angle']:7.1f}  {r['load']:7.0f}    ", 0),
                          (f"{r['volt']:5.1f}", YELLOW if r['volt'] < 6.5 else 0), ("    ", 0),
                          (f"{r['temp']:5d}", RED if r['temp'] > 60 else 0),
                          (f"     {hw_text(r['hw'])}", RED if r['hw'] else 0)])
        lines += [[], [(f"额外 ID（17-30）：{extra_found or '无'}", 0)], [], [("事件：", curses.A_BOLD)]]
        lines += [[("  " + e, c)] for e, c in events] or [[("  （暂无）", 0)]]

        screen.erase()
        h, w = screen.getmaxyx()
        for y, segs in enumerate(lines[:h]):
            x = 0
            for text, attr in segs:
                if x >= w - 1:
                    break
                try:
                    screen.addnstr(y, x, text, w - 1 - x, attr)
                except curses.error:
                    pass
                x += sum(2 if ord(ch) > 0x2E80 else 1 for ch in text)  # 中文占两列
        screen.refresh()
        while True:  # 至少看一次按键：有舵机掉线时一轮读取就比刷新周期长
            if screen.getch() in (ord('q'), ord('Q')):
                return
            if time.time() - t0 >= 1.0 / args.rate:
                break
            time.sleep(0.02)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('port', nargs='?', default='/dev/ttyUSB0')
    ap.add_argument('--rate', type=float, default=5.0)
    args = ap.parse_args()

    port, packet = PortHandler(args.port), PacketHandler(2.0)
    if not port.openPort() or not port.setBaudRate(1000000):
        print(f"打不开串口 {args.port}。检查 U2D2 是否已用 usbipd 挂进 WSL（ls /dev/ttyUSB*），"
              "以及串口权限（sg dialout -c ...）。")
        return
    locale.setlocale(locale.LC_ALL, '')
    try:
        curses.wrapper(run, port, packet, args)
    except KeyboardInterrupt:
        pass
    finally:
        port.closePort()
    print('已退出')


if __name__ == '__main__':
    main()
