import math

# ==========================
# ROBOT PARAMETERS
# ==========================

WHEEL_DIAMETER_CM = 6.65
WHEEL_BASE_CM = 17.95
ENCODER_CPR = 565

WHEEL_DIAMETER_M = WHEEL_DIAMETER_CM / 100.0
WHEEL_BASE_M = WHEEL_BASE_CM / 100.0

DIST_PER_TICK = (math.pi * WHEEL_DIAMETER_M) / ENCODER_CPR

# Max speeds
MAX_LINEAR = 0.4      # m/s
MAX_ANGULAR = 1.5     # rad/s
