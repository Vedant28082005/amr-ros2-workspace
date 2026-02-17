import time
import math
from robot_base import motors
from robot_base import encoders
from robot_base import odometry
from robot_base.config import *
from robot_base. config import *

def clamp(v, vmin=0.0, vmax=1.0):
    if v < vmin:
        return vmin
    if v > vmax:
        return vmax
    return v


def normalize_angle(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


# ---------- DISTANCE ----------
def _distance_cm():
    avg = (abs(encoders.count_L) + abs(encoders.count_R)) / 2
    return (avg / ENCODER_CPR) * math.pi * WHEEL_DIAMETER_CM

def move_distance(cm):
    encoders.reset()
    odometry.reset()
    motors.kick()

    while True:
        odometry.update()
        dist = _distance_cm()
        err = cm - dist
        if err <= 0:
            break

        base = max(MIN_SPEED, min(BASE_SPEED, KP_DIST * err))
        diff = abs(encoders.count_L) - abs(encoders.count_R)

        motors.forward(
            base - diff * CORR_GAIN,
            base + diff * CORR_GAIN
        )

        time.sleep(0.02)

    motors.stop()

# ---------- TURN ----------
def turn_left(angle_deg):
    encoders.reset()
    odometry.reset()

    target_pulses = (
        WHEEL_BASE_CM * angle_deg / 360.0
    ) * (
        ENCODER_CPR / WHEEL_DIAMETER_CM
    )

    motors.turn_left()

    while True:
        avg = (abs(encoders.count_L) + abs(encoders.count_R)) / 2
        odometry.update()

        if avg >= target_pulses:
            break

        time.sleep(0.01)

    motors.stop()

def turn_to_heading(target_theta):
    while True:
        odometry.update()
        error = normalize_angle(target_theta - odometry.theta)

        if abs(error) < math.radians(2):   # ~2 degree tolerance
            break

        if error > 0:
            motors.turn_left()
        else:
            # turn right
            motors.forward(0.3, -0.3)

        time.sleep(0.01)

    motors.stop()

def go_to(target_x, target_y):
    print(f"Going to ({target_x}, {target_y})")

    while True:
        odometry.update()

        dx = target_x - odometry.x
        dy = target_y - odometry.y
        distance = math.hypot(dx, dy)

        if distance < 3.0:   # stop radius (cm)
            break

        target_theta = math.atan2(dy, dx)
        heading_error = normalize_angle(target_theta - odometry.theta)

        # Heading correction while moving
        base = max(MIN_SPEED, min(BASE_SPEED, KP_DIST * distance))
        turn = 0.8 * heading_error   # heading P-control

        left = base - turn
        right = base + turn

        motors.forward(clamp(left),clamp(right))

        time.sleep(0.02)

    motors.stop()
    print("Target reached")
