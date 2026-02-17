from gpiozero import DigitalInputDevice

# ==============================
# ENCODER PINS
# ==============================

ENC_L_A = DigitalInputDevice(17, pull_up=True)
ENC_L_B = DigitalInputDevice(27, pull_up=True)

ENC_R_A = DigitalInputDevice(22, pull_up=True)
ENC_R_B = DigitalInputDevice(10, pull_up=True)

# ==============================
# INTERNAL STATE
# ==============================

count_left = 0
count_right = 0

last_left_state = ENC_L_A.value
last_right_state = ENC_R_A.value

# ==============================
# RESET FUNCTION
# ==============================

def reset():
    global count_left, count_right
    count_left = 0
    count_right = 0

# ==============================
# LEFT ENCODER CALLBACK
# ==============================

def left_callback():
    global count_left

    if ENC_L_B.value:
        count_left += 1
    else:
        count_left -= 1


# ==============================
# RIGHT ENCODER CALLBACK
# ==============================

def right_callback():
    global count_right

    if ENC_R_B.value:
        count_right += 1
    else:
        count_right -= 1


# Attach interrupts
ENC_L_A.when_activated = left_callback


ENC_R_A.when_activated = right_callback


# ==============================
# GETTERS (Required by ROS node)
# ==============================

def get_left_ticks():
    return count_left

def get_right_ticks():
    return count_right
