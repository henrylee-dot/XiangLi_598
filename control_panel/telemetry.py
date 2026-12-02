#!/usr/bin/env python3
"""Prints robot telemetry as one JSON line every 0.5 s for the control panel.

Reads /robotis_mini/servo_status (16 volts then 16 degC, real robot only) and
/robotis_mini/joint_states. Started by server.py while a run is active.
"""
import json
import sys
import time

import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray

state = {'volt': None, 'temp': None, 'joints': None, 'js_time': 0.0, 'st_time': 0.0}


def on_status(msg):
    d = list(msg.data)
    n = len(d) // 2
    volts, temps = [v for v in d[:n] if v > 0], [t for t in d[n:] if t > 0]
    if volts:
        volts.sort()
        state['volt'] = volts[len(volts) // 2]
    state['temp'] = max(temps) if temps else None
    state['st_time'] = time.monotonic()


def on_joints(msg):
    state['joints'] = {n: round(p, 3) for n, p in zip(msg.name, msg.position)}
    state['js_time'] = time.monotonic()


def main():
    rospy.init_node('control_panel_telemetry', anonymous=True, disable_signals=True)
    rospy.Subscriber('/robotis_mini/servo_status', Float32MultiArray, on_status, queue_size=1)
    rospy.Subscriber('/robotis_mini/joint_states', JointState, on_joints, queue_size=1)
    while True:
        now = time.monotonic()
        out = {
            'volt': state['volt'] if now - state['st_time'] < 3 else None,
            'temp': state['temp'] if now - state['st_time'] < 3 else None,
            'joints': state['joints'] if now - state['js_time'] < 3 else None,
        }
        sys.stdout.write(json.dumps(out) + '\n')
        sys.stdout.flush()
        time.sleep(0.5)


if __name__ == '__main__':
    try:
        main()
    except (KeyboardInterrupt, BrokenPipeError):
        pass
