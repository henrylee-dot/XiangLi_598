"""Joint names, poses and limits. Standard library only and Python 3.6 compatible: also
used on the robot's Orange Pi (robot_receiver.py)."""
from math import radians

# Robot's default crouched standing pose (robotis_mini_mujoco/config/robotis_mini.yaml)
DEFAULT_POSE = {
    'r_hip_joint': 0.0, 'r_thigh_joint': -0.111, 'r_knee_joint': 1.12,
    'r_ankle_joint': 1.03, 'r_foot_joint': 0.0,
    'l_hip_joint': 0.0, 'l_thigh_joint': 0.111, 'l_knee_joint': -1.12,
    'l_ankle_joint': -1.03, 'l_foot_joint': 0.0,
    'l_shoulder_joint': 0.0, 'l_biceps_joint': 0.501, 'l_elbow_joint': 1.39,
    'r_shoulder_joint': 0.0, 'r_biceps_joint': -0.501, 'r_elbow_joint': -1.39,
}
JOINT_NAMES = list(DEFAULT_POSE)

# Standing as posed by hand (recordings/hand2.csv, marks 11-12): knees 30, thighs 11 deg; ankles
# so that the torso is level, arms hanging
STAND_POSE = {
    'r_hip_joint': 0.0, 'r_thigh_joint': -0.192, 'r_knee_joint': 0.524,
    'r_ankle_joint': 0.332, 'r_foot_joint': 0.0,
    'l_hip_joint': 0.0, 'l_thigh_joint': 0.192, 'l_knee_joint': -0.524,
    'l_ankle_joint': -0.332, 'l_foot_joint': 0.0,
    'l_shoulder_joint': 0.0, 'l_biceps_joint': 1.31, 'l_elbow_joint': 0.26,
    'r_shoulder_joint': 0.0, 'r_biceps_joint': -1.31, 'r_elbow_joint': -0.26,
}
START_POSES = {'default': DEFAULT_POSE, 'stand': STAND_POSE}

# Actuator ctrlrange (robotis_mini.xml)
LIMITS = {n: (-1.5708, 1.5708) for n in DEFAULT_POSE}
LIMITS.update({'l_shoulder_joint': (-1.5708, radians(160.0)),
               'r_shoulder_joint': (-radians(160.0), 1.5708),
               'r_thigh_joint': (-1.5708, 0.86), 'l_thigh_joint': (-0.86, 1.5708),
               'r_knee_joint': (-0.189, 1.5708), 'l_knee_joint': (-1.5708, 0.189)})


def limits_with_knee(max_knee):
    """LIMITS with the knee flexion limit changed (the real robot folds to ~129 deg,
    the MuJoCo model only to 90 deg)."""
    lim = dict(LIMITS)
    lim['r_knee_joint'] = (LIMITS['r_knee_joint'][0], max_knee)
    lim['l_knee_joint'] = (-max_knee, LIMITS['l_knee_joint'][1])
    return lim


# Squat path: thigh flexion for a knee bend (deg), from the robot posed by hand
# (recordings/hand2.csv, mean of going down and coming up)
SQUAT_PATH = ((0, 0.0), (30, 11.0), (40, 19.0), (50, 25.0), (60, 31.0), (70, 37.0), (80, 40.5),
              (100, 42.0), (110, 44.0), (130, 45.0))


def squat_thigh(knee):
    """Thigh flexion (rad) that belongs to a knee bend (rad) on the squat path."""
    k = knee * 57.29578
    for (k0, t0), (k1, t1) in zip(SQUAT_PATH, SQUAT_PATH[1:]):
        if k <= k1:
            return radians(t0 + (t1 - t0) * max(0.0, (k - k0) / (k1 - k0)))
    return radians(SQUAT_PATH[-1][1])
