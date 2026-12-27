"""Leg inverse kinematics: foot position (mm) to servo angles (degrees)."""

import math

# Copied from robot-dog-firmware/include/config.h. Keep the two in sync.

# Leg links (mm)
L8 = 115.718
L10 = 108.55

# Servo 3 shaft position (mm)
S3_X = 22.48573
S3_Z = 35.505

# Ab/ad (sideways) axis position, from the bottom servo's shaft (mm).
# y is sideways, + = away from the body.
S1_Y = -20.5
S1_Z = 105.0

# Timing belt pulley tooth counts
T_SERVO = 40
T_LEG = 40

# Ab/ad travel limits, degrees from leg straight down
ABAD_MAX_IN = 20
ABAD_MAX_OUT = 45

# Servo directions: +1 or -1
SIGMAS1 = [-1, 1, 1, -1]  # ab/ad, per leg: FL, FR, RL, RR. From CAD, not tested.
SIGMAS2 = [1, -1, 1, -1]  # hip, per leg: the right legs are mirrored
SIGMAS3 = [1, -1, 1, -1]  # knee

# Degrees to add per leg so that each joint stands where the IK thinks it stands: (ab/ad, hip, knee)
TRIMS = [(0, 0, 0), (0, 0, 0), (0, 0, 0), (0, 0, 0)]


def wrap180(a):
    while a > 180:
        a -= 360
    while a <= -180:
        a += 360

    return a


def ik_parallelogram(x, z, leg=0):
    """Return (theta2, theta3) in degrees, or None if the foot can't get there."""
    # Foot position measured from the servo shaft
    delta_x = x - S3_X
    delta_z = z - S3_Z

    # Straight-line distance from the shaft to the foot
    r = math.hypot(delta_x, delta_z)

    # Leg folded back on itself / leg fully straight
    r_min = abs(L8 - L10)
    r_max = L8 + L10
    if r < r_min or r > r_max:
        return None

    # Knee bend from the law of cosines (0 = straight leg)
    c = (r**2 - L8**2 - L10**2) / (2 * L8 * L10)
    c = max(-1.0, min(1.0, c))  # rounding can push c just past 1, which crashes acos
    psi = -math.acos(c)  # negative: the side this leg's knee bends to

    # Direction each link points (radians)
    phi_8 = math.atan2(delta_z, delta_x) - math.atan2(L10 * math.sin(psi), L8 + L10 * math.cos(psi))
    phi_1 = phi_8 + psi - math.pi / 2

    # How far each link has turned from where its servo reads 135:
    # L1 pointing left (180 degrees), L8 pointing right (0 degrees)
    d1 = wrap180(math.degrees(phi_1) - 180)
    d2 = wrap180(math.degrees(phi_8))

    theta2 = 135 + SIGMAS2[leg] * d1 + TRIMS[leg][1]
    theta3 = 135 + SIGMAS3[leg] * d2 + TRIMS[leg][2]

    # The servos only turn 0 to 270 degrees
    if not (0 <= theta2 <= 270 and 0 <= theta3 <= 270):
        return None

    return theta2, theta3


def leg_ik(x, y, z, leg=0):
    """Return (theta1, theta2, theta3) in degrees, or None if the foot can't get there.

    y is sideways, + = away from the body. leg: 0 = FL, 1 = FR, 2 = RL, 3 = RR.
    """
    # Foot relative to the ab/ad axis, seen from the front
    delta_y = y - S1_Y
    delta_z = z - S1_Z

    # The foot plane stays |S1_Y| away from the axis, so the rest is leg height
    h_squared = delta_y**2 + delta_z**2 - S1_Y**2
    if h_squared < 0:
        return None
    h = -math.sqrt(h_squared)  # negative: the leg hangs below the axis

    # Sideways swing angle, + = outward
    phi_abad = wrap180(math.degrees(math.atan2(delta_z, delta_y) - math.atan2(h, -S1_Y)))
    if phi_abad < -ABAD_MAX_IN or phi_abad > ABAD_MAX_OUT:
        return None

    theta1 = 135 + SIGMAS1[leg] * phi_abad * (T_LEG / T_SERVO) + TRIMS[leg][0]
    if not 0 <= theta1 <= 270:
        return None

    # With the swing undone, the leg is flat again
    angles = ik_parallelogram(x, h + S1_Z, leg)
    if angles is None:
        return None

    return theta1, *angles


if __name__ == '__main__':
    print(leg_ik(138.3, 0, -73))  # calibration pose: about 135, 135, 135
    print(leg_ik(500, 0, -73))    # too far: None
