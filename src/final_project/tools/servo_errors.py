#!/usr/bin/env python3
"""Error state of all 16 servos (read only), on the PC or on the robot's Orange Pi.

    python3 servo_errors.py [--port /dev/ttyUSB0] [--reboot ID ...]

--reboot restarts the given servos, which clears an overload / overheating shutdown. The
servo then has no torque: hold the robot. Nothing else is written.
"""
import argparse
import time

from dynamixel_sdk import COMM_SUCCESS, GroupSyncRead, PacketHandler, PortHandler

BITS = ((1, 'overload'), (2, 'overheating'), (4, 'input voltage'))

ap = argparse.ArgumentParser()
ap.add_argument('--port', default='/dev/ttyUSB0')
ap.add_argument('--reboot', type=int, nargs='*', default=[], metavar='ID')
args = ap.parse_args()
port, packet = PortHandler(args.port), PacketHandler(2.0)
port.openPort()
port.setBaudRate(1000000)
for i in args.reboot:
    result, error = packet.reboot(port, i)
    print('reboot ID %d: %s' % (i, packet.getTxRxResult(result)))
    time.sleep(1.5)
reader = GroupSyncRead(port, packet, 24, 27)
for i in range(1, 17):
    reader.addParam(i)
ok = sum(reader.txRxPacket() == COMM_SUCCESS for _ in range(20))
print('complete readings: %d/20' % ok)
if reader.txRxPacket() != COMM_SUCCESS:
    print('answering:', [i for i in range(1, 17) if packet.ping(port, i)[1] == COMM_SUCCESS])
else:
    get = reader.getData
    for i in range(1, 17):
        e = get(i, 50, 1)
        print('ID %2d  error %d %-28s enabled %d  goal %6.1f  goal torque %4d  angle %6.1f  load %3.0f%%  %.1f V  %d C' % (
            i, e, '(' + ', '.join(t for b, t in BITS if e & b) + ')' if e else '',
            get(i, 24, 1), (get(i, 30, 2) - 512) * 0.293, get(i, 35, 2),
            (get(i, 37, 2) - 512) * 0.293, get(i, 41, 2) % 1024 / 10.23,
            get(i, 45, 1) / 10.0, get(i, 46, 1)))
port.closePort()
