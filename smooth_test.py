
import time
import math
import lgpio

# Configuration Parameters
SERVO_PIN = 18        # BCM GPIO pin number connected to the servo signal wire
FREQ_HZ = 50          # Standard servo PWM frequency (50 Hz = 20,000 us period)
MIN_PW = 500          # Minimum pulse width in microseconds (corresponds to 0 degrees)
MAX_PW = 2500         # Maximum pulse width in microseconds (corresponds to 180 degrees)
UPDATE_RATE_HZ = 50   # Control loop update frequency (50 Hz = 20 ms cycle time)

# Open the GPIO chip device (gpiochip0 is the default on Raspberry Pi 4)
h = lgpio.gpiochip_open(0)

def set_servo_angle(angle):
    """Convert target angle (0-180 deg) to PWM duty cycle and transmit to servo."""
    angle = max(0.0, min(180.0, angle))
    pw_us = MIN_PW + (angle / 180.0) * (MAX_PW - MIN_PW)
    
    # Convert pulse width in microseconds to duty cycle percentage (out of 20,000 us)
    duty_cycle = (pw_us / 20000.0) * 100.0
    lgpio.tx_pwm(h, SERVO_PIN, FREQ_HZ, duty_cycle)

def move_smooth(start_angle, target_angle, duration_sec):
    """Execute smooth joint motion using Cosine (S-Curve) velocity interpolation."""
    dt = 1.0 / UPDATE_RATE_HZ
    steps = int(duration_sec * UPDATE_RATE_HZ)
    
    if steps <= 0:
        set_servo_angle(target_angle)
        return

    for step in range(1, steps + 1):
        t0 = time.monotonic()
        
        # Normalized progress (0.0 to 1.0) mapped to a smooth cosine S-curve
        progress = float(step) / steps
        smooth_factor = (1.0 - math.cos(math.pi * progress)) / 2.0
        
        current_angle = start_angle + (target_angle - start_angle) * smooth_factor
        set_servo_angle(current_angle)
        
        # Maintain deterministic loop timing (20 ms cycle)
        sleep_time = dt - (time.monotonic() - t0)
        if sleep_time > 0:
            time.sleep(sleep_time)

try:
    print("Step 1.1: Moving to center position (90 deg)...")
    set_servo_angle(90)
    time.sleep(1.5)

    print("Step 1.2: Smooth motion from 90 to 140 deg...")
    move_smooth(90, 140, 2.0)
    time.sleep(0.5)

    print("Smooth motion from 140 to 45 deg...")
    move_smooth(140, 45, 2.5)
    time.sleep(0.5)

    print("Returning smoothly to center (90 deg)...")
    move_smooth(45, 90, 1.5)

finally:
    # Disable PWM signal and release GPIO resources to prevent servo overheating
    time.sleep(0.5)
    lgpio.tx_pwm(h, SERVO_PIN, FREQ_HZ, 0)
    lgpio.gpiochip_close(h)
    print("Done! Step 1.1 & 1.2 completed.")
