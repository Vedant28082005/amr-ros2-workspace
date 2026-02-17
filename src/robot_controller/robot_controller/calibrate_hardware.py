from gpiozero import PWMOutputDevice, DigitalOutputDevice, RotaryEncoder
import time

# --- GPIO Setup (Using your existing pins) ---
# Motors
l_pwm = PWMOutputDevice(13)
l_in1 = DigitalOutputDevice(5)
l_in2 = DigitalOutputDevice(6)

r_pwm = PWMOutputDevice(18)
r_in1 = DigitalOutputDevice(23)
r_in2 = DigitalOutputDevice(24)

# Encoders
l_encoder = RotaryEncoder(17, 27, max_steps=0)
r_encoder = RotaryEncoder(22, 10, max_steps=0)

def set_motors(left_speed, right_speed):
    # Left Motor
    l_pwm.value = abs(left_speed)
    if left_speed > 0:
        l_in1.on(); l_in2.off()
    else:
        l_in1.off(); l_in2.on()
        
    # Right Motor
    r_pwm.value = abs(right_speed)
    if right_speed > 0:
        r_in1.on(); r_in2.off()
    else:
        r_in1.off(); r_in2.on()

print("--- HARDWARE CALIBRATION START ---")
print("Lifting wheels... Running motors forward for 3 seconds...")

try:
    # Reset counts
    l_encoder.steps = 0
    r_encoder.steps = 0
    
    # Run motors at 40% speed
    set_motors(0.4, 0.4)
    time.sleep(3.0)
    set_motors(0, 0)
    
    left_final = l_encoder.steps
    right_final = r_encoder.steps
    
    print("\n--- RESULTS ---")
    print(f"Left Motor Ticks:  {left_final}")
    print(f"Right Motor Ticks: {right_final}")
    
    # Check Direction
    if left_final < 0:
        print("ALERT: Left Encoder is counting BACKWARDS. Swap pins (17, 27).")
    if right_final < 0:
        print("ALERT: Right Encoder is counting BACKWARDS. Swap pins (22, 10).")
        
    # Calculate Torque Imbalance
    if left_final != 0 and right_final != 0:
        ratio = abs(left_final / right_final)
        print(f"Torque Ratio (L/R): {ratio:.4f}")
        if ratio > 1.05 or ratio < 0.95:
            print(f"SUGGESTION: Apply a multiplier of {1/ratio:.4f} to the stronger motor in hardware_node.py")

except KeyboardInterrupt:
    set_motors(0, 0)

