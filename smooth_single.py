import time
import math
import pigpio

SERVO_PIN = 18        # BCM GPIO18 (Physical Pin 12)
MIN_PW = 500          # 0 degrees
MAX_PW = 2500         # 180 degrees
UPDATE_RATE_HZ = 300   # 50 updates per second (20ms cycle)

# Connect to pigpiod daemon
pi = pigpio.pi()
if not pi.connected:
    raise RuntimeError("Cannot connect to pigpiod. Run 'sudo pigpiod' first.")

def set_angle(angle):
    """Convert 0-180 degrees to pulse width and send to servo."""
    angle = max(0.0, min(180.0, float(angle)))
    pw = int(MIN_PW + (angle / 180.0) * (MAX_PW - MIN_PW))
    pi.set_servo_pulsewidth(SERVO_PIN, pw)

def move_smooth(start_angle, target_angle, duration_sec):
    """Move from start to target using a smooth Cosine S-Curve."""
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
    print("Centering at 90 degrees...")
    set_angle(90)
    time.sleep(1.0)

    print("Smooth sweep: 90 -> 135 (2 seconds)")
    move_smooth(90, 135, 2.0)
    time.sleep(0.5)

    print("Smooth sweep: 135 -> 45 (3 seconds)")
    move_smooth(135, 45, 3.0)
    time.sleep(0.5)

    print("Smooth sweep: 45 -> 90 (1.5 seconds)")
    move_smooth(45, 90, 1.5)
    
    # Wait for mechanical settle, then detach to prevent jitter
    time.sleep(0.5)
    pi.set_servo_pulsewidth(SERVO_PIN, 0)
    print("Sequence complete. Holding position silently.")

except KeyboardInterrupt:
    print("\nInterrupted.")

finally:
    pi.set_servo_pulsewidth(SERVO_PIN, 0)
    pi.stop()
