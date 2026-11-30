"""起立 / 下蹲控制（src/leg_governor.py）的仿真测试：用录下来的指令，膝盖放开到 129°、力矩受限，
并可在躯干上加一个持续的前后拉力（模拟数据线拉扯）。看上身（俯仰）偏离竖直多少、会不会倒。

用法（仿真 venv 的 python，在 mini_ros_simulation 目录下）:
    robotis_mini_mujoco/.venv/bin/python3 <本文件> robotis_mini_description/urdf/mini_scene.xml \
        <final_project/src> <frames.npz> [开始秒 结束秒]
"""
import sys
import mujoco
import numpy as np
sys.path.insert(0, sys.argv[2])
from leg_governor import LegGovernor  # noqa: E402
from motion_smoother import MotionSmoother  # noqa: E402
from mini_joints import DEFAULT_POSE, limits_with_knee  # noqa: E402

LIM = limits_with_knee(2.25)


def load():
    F = np.load(sys.argv[3], allow_pickle=True)
    names, t, c = list(F['joint_names']), F['t_read'] - F['t_read'][0], F['cmd']
    a, b = (float(x) for x in sys.argv[4:6]) if len(sys.argv) > 5 else (0.0, 1e9)
    keep = ~np.isnan(c[:, 0]) & (t >= a) & (t <= b)
    return names, t[keep] - t[keep][0], c[keep]


# The servos here are stiffer than real XL-320s (full torque at ~4 deg of error), so a limit on the
# knee lead that starves the real motors does not show up in this test
def run(data, kp=6.0, frc=0.39, pull=0.0, kp_other=10.0, tail=4.0, trace=None, smooth=None,
        off=False, **gov):
    """Returns dict(fell, pitch min/max/mean |.|, over squat frames). kp: knee stiffness."""
    names, T, C = data
    m = mujoco.MjModel.from_xml_path(sys.argv[1])
    act = [m.joint(m.actuator_trnid[a, 0]).name for a in range(m.nu)]
    for a, n in enumerate(act):
        k = kp if 'knee' in n else kp_other
        if 'knee' in n:
            m.jnt_range[m.joint(n).id] = [-2.3, 2.3]
            m.actuator_ctrlrange[a] = [-2.3, 2.3]
        m.jnt_actfrcrange[m.joint(n).id] = [-frc, frc]
        m.actuator_gainprm[a, 0], m.actuator_biasprm[a, 1] = k, -k
    d = mujoco.MjData(m)
    for n, v in DEFAULT_POSE.items():
        d.qpos[m.jnt_qposadr[m.joint(n).id]] = v
    d.ctrl[:] = [DEFAULT_POSE[n] for n in act]
    for _ in range(1000):
        mujoco.mj_step(m, d)
    qa = {n: m.jnt_qposadr[m.joint(n).id] for n in act}
    g, c = LegGovernor(LIM, **gov), dict(DEFAULT_POSE)
    sm = MotionSmoother(**smooth) if smooth is not None else None
    if sm:
        sm.reset(c)
    meas = pend = {n: d.qpos[qa[n]] for n in act}
    dt, sub, t, k, i, pitch, deep = .02, int(round(.02 / m.opt.timestep)), 0.0, 0, 0, [], 0.0
    events = []
    while t < T[-1] + tail:
        while k + 1 < len(T) and T[k + 1] <= t:
            k += 1
        if i % 2 == 0:  # 25 Hz 反馈，晚一拍
            meas, pend = pend, {n: d.qpos[qa[n]] for n in act}
        target = dict(zip(names, C[k]))
        if sm:
            target = sm.update(target, dt)
        if off:  # no governor: every joint at its own 2 rad/s
            c = {n: c[n] + float(np.clip(target[n] - c[n], -2 * dt, 2 * dt)) for n in c}
            out = c
        else:
            c = g.advance(c, target, meas, dt, 2.0 * dt)
            out = g.compensate(c, meas, dt)
        if g.event:
            events.append(round(t, 1))
            g.event = ''
        d.ctrl[:] = [out[n] for n in act]
        d.xfrc_applied[1, 0] = pull if t > 1.0 else 0.0
        for _ in range(sub):
            mujoco.mj_step(m, d)
        R = d.xmat[1].reshape(3, 3)
        p = np.degrees(np.arctan2(R[0, 2], R[2, 2]))  # + 前倾
        deep = max(deep, np.degrees(abs(d.qpos[qa['r_knee_joint']])))
        pitch.append(p)
        if trace is not None:
            trace.append((t, p, np.degrees(abs(c['r_knee_joint'])), np.degrees(abs(d.qpos[qa['r_knee_joint']])),
                          np.degrees(np.arctan2(R[2, 1], R[2, 2]))))
        t, i = t + dt, i + 1
        if abs(p) > 45 or R[2, 2] < 0.7:
            return dict(fell='%s倒 %.1fs' % ('前' if p > 0 else '后', t), pitch=pitch, deep=deep, events=events)
    return dict(fell='', pitch=pitch, deep=deep, events=events)


def text(r):
    p = np.array(r['pitch'])
    return '%-10s 俯仰 %4.0f ~ %3.0f 度 平均|%.1f| 最深膝 %.0f%s' % (
        r['fell'] or '站稳', p.min(), p.max(), np.abs(p).mean(), r['deep'],
        ' 抬不动@%s' % r['events'] if r['events'] else '')


if __name__ == '__main__':
    data = load()
    for frc in (0.39, 0.33):
        for pull in (0.0, -0.2, -0.4, 0.3):
            print('力矩 %.2f 拉力 %+.1f N | %s' % (
                frc, pull, text(run(data, frc=frc, pull=pull, smooth={}))), flush=True)
