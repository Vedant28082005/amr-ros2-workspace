from gpiozero import DigitalOutputDevice, PWMOutputDevice

# ============================================
# TB6612FNG PIN CONFIGURATION
# ============================================

# -------- LEFT MOTOR (Motor A) --------
PWMA = PWMOutputDevice(13)     # PWM
AIN1 = DigitalOutputDevice(5)
AIN2 = DigitalOutputDevice(6)

# -------- RIGHT MOTOR (Motor B) --------
PWMB = PWMOutputDevice(18)     # PWM
BIN1 = DigitalOutputDevice(23)
BIN2 = DigitalOutputDevice(24)

# -------- STANDBY PIN --------
STBY = DigitalOutputDevice(16)

# Enable the motor driver
STBY.on()

# ============================================
# WHEEL CALIBRATION GAINS (Adjust if needed)
# ============================================

LEFT_GAIN  = 1.00
RIGHT_GAIN = 1.00   # Change after testing drift

# ============================================
# INTERNAL MOTOR CONTROL FUNCTION
# ============================================

def _set_motor(pwm, in1, in2, speed):
    """
    speed: -1.0 to +1.0
    """

    speed = max(min(speed, 1.0), -1.0)

    if speed > 0:
        in1.on()
        in2.off()
        pwm.value = abs(speed)

    elif speed < 0:
        in1.off()
        in2.on()
        pwm.value = abs(speed)

    else:
        pwm.value = 0
        in1.off()
        in2.off()

# ============================================
# PUBLIC API USED BY base_node.py
# ============================================

def set_wheels(left, right):
    """
    left, right: -1.0 to +1.0
    """

    left  *= LEFT_GAIN
    right *= RIGHT_GAIN

    _set_motor(PWMA, AIN1, AIN2, left)
    _set_motor(PWMB, BIN1, BIN2, right)

def stop():
    set_wheels(0.0, 0.0)
