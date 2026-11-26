import time
import math
import pigpio

SERVO_PIN = 25        # BCM GPIO25 (Physical Pin 22) - Gripper Servo
MIN_PW = 500          # 0 degrees
MAX_PW = 1600         # 25 degrees
UPDATE_RATE_HZ = 50   # 50 updates per second (20ms cycle)

# Connect to pigpiod daemon
pi = pigpio.pi()
if not pi.connected:
    raise RuntimeError("Cannot connect to pigpiod. Run 'sudo pigpiod' first.")

def set_angle(angle):
    """Convert 0-180 degrees to pulse width and send to gripper servo."""
    angle = min(25, max(0.0, float(angle))) # Safe mechanical limits for gripper
    pw = int(MIN_PW + (angle / 180.0) * (MAX_PW - MIN_PW))
    pi.set_servo_pulsewidth(SERVO_PIN, pw)

def move_smooth(start_angle, target_angle, duration_sec):
    """Move gripper from start to target using a smooth Cosine S-Curve."""
    steps = int(duration_sec * UPDATE_RATE_HZ)
    dt = 1.0 / UPDATE_RATE_HZ
    
    for step in range(1, steps + 1):
        t0 = time.monotonic()
        
        # S-Curve math (progress goes from 0.0 to 1.0)
        progress = step / steps
        smooth_factor = (1.0 - math.cos(math.pi * progress)) / 2.0
        
        current_angle = start_angle + (target_angle - start_angle) * smooth_factor
        set_angle(current_angle)
        
        # Keep timing exact
        elapsed = time.monotonic() - t0
        if dt > elapsed:
            time.sleep(dt - elapsed)

try:
    print("Opening gripper (0 deg)...")
    set_angle(0)
    time.sleep(0.5)

    print("Smooth close: 0 -> 25  (1.0 second)")
    move_smooth(0, 25, 1.0)
    time.sleep(0.5)

    print("Smooth open: 25 -> 0 (1.0 second)")
    move_smooth(25, 0, 1.0)
    time.sleep(0.5)

    # Detach to eliminate buzzing/jitter
    pi.set_servo_pulsewidth(SERVO_PIN, 0)
    print("Gripper sequence complete.")

except KeyboardInterrupt:
    print("\nInterrupted.")

finally:
    pi.set_servo_pulsewidth(SERVO_PIN, 0)
    pi.stop()
