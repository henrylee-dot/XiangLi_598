#!/usr/bin/env python3
"""Move the robot into a low, symmetric crouch before torque goes off.

Used by the control panel's Stop button. Run it only after pose_imitation has been
stopped, otherwise its commands overwrite these. Works for all three modes because the
simulator, the wired bridge and the wireless bridge all follow the same command topic.

The crouch follows the robot's own squat path (mini_joints.squat_thigh), the same path the
balance filter uses for squats, so the center of mass stays over the feet on the way down.
The target is ramped in over --ramp seconds from the measured pose; the bridges add their
own speed limits on top.

Exit code 0 = crouch reached, 2 = timed out (the caller still turns torque off), 1 = error.
"""
import argparse
import os
import sys
import time

import rospy
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'final_project', 'src'))
from mini_joints import JOINT_NAMES, STAND_POSE, squat_thigh  # noqa: E402

COMMAND = '/robotis_mini/whole_body_controller/command'
STATES = '/robotis_mini/joint_states'


def crouch_pose(knee):
    """Both legs on the squat path at this knee bend (rad), arms hanging."""
    thigh = squat_thigh(knee)
    ankle = min(1.55, knee - thigh)
    pose = dict(STAND_POSE)
    for s, sign in (('l', 1.0), ('r', -1.0)):
        pose.update({s + '_hip_joint': 0.0, s + '_thigh_joint': sign * thigh,
                     s + '_knee_joint': -sign * knee, s + '_ankle_joint': -sign * ankle,
                     s + '_foot_joint': 0.0})
    return pose


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--knee', type=float, default=1.4, help='knee bend of the crouch, rad')
    ap.add_argument('--ramp', type=float, default=2.5, help='seconds to blend into the crouch')
    ap.add_argument('--timeout', type=float, default=8.0)
    ap.add_argument('--tolerance', type=float, default=0.2, help='rad, knees')
    args = ap.parse_args()

    rospy.init_node('safe_crouch', anonymous=True, disable_signals=True)
    pub = rospy.Publisher(COMMAND, JointTrajectory, queue_size=1)
    target = crouch_pose(args.knee)
    try:
        msg = rospy.wait_for_message(STATES, JointState, timeout=3.0)
        start = {n: p for n, p in zip(msg.name, msg.position) if n in target}
    except rospy.ROSException:
        print('safe_crouch: no joint states, sending the crouch directly', flush=True)
        start = {}
    start = {n: start.get(n, target[n]) for n in JOINT_NAMES}

    latest = {}
    rospy.Subscriber(STATES, JointState,
                     lambda m: latest.update(zip(m.name, m.position)), queue_size=1)
    deadline = time.monotonic() + 3.0
    while pub.get_num_connections() == 0 and time.monotonic() < deadline:
        time.sleep(0.05)

    print('safe_crouch: moving to a crouch (knees %.0f deg)' % (args.knee * 57.3), flush=True)
    t0 = time.monotonic()
    reached_at = None
    while True:
        t = time.monotonic() - t0
        a = min(1.0, t / max(args.ramp, 0.1))
        a = a * a * (3.0 - 2.0 * a)
        goal = {n: start[n] + a * (target[n] - start[n]) for n in JOINT_NAMES}
        out = JointTrajectory()
        out.joint_names = JOINT_NAMES
        out.points = [JointTrajectoryPoint(positions=[goal[n] for n in JOINT_NAMES],
                                           time_from_start=rospy.Duration(0.1))]
        pub.publish(out)

        if a >= 1.0 and latest:
            err = max(abs(latest.get(n, 0.0) - target[n]) for n in ('l_knee_joint', 'r_knee_joint'))
            if err < args.tolerance:
                reached_at = reached_at or time.monotonic()
                if time.monotonic() - reached_at > 0.6:   # let it settle
                    print('safe_crouch: crouch reached', flush=True)
                    return 0
        if t > args.ramp + args.timeout:
            print('safe_crouch: crouch not confirmed in time', flush=True)
            return 2
        time.sleep(0.05)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Exception as e:  # noqa: BLE001
        print('safe_crouch: %s' % e, flush=True)
        sys.exit(1)
