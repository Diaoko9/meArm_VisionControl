

import time
import math
import pigpio

# BCM GPIO Pin Mapping (Physical Pins 12, 16, 18, 22)
SERVO_PINS = {
    'base': 18,
    'shoulder': 23,
    'elbow': 24,
    'gripper': 25
}

MIN_PW = 500         # 0 degrees
MAX_PW = 2500        # 180 degrees
UPDATE_RATE_HZ = 50  # 50 Hz (20 ms cycle)

pi = pigpio.pi()
if not pi.connected:
    raise RuntimeError("Cannot connect to pigpiod! Run 'sudo pigpiod' first.")

current_pose = {
    'base': 90.0,
    'shoulder': 90.0,
    'elbow': 90.0,
    'gripper': 90.0
}

def angle_to_pw(angle):
    angle = max(0.0, min(180.0, float(angle)))
    return int(MIN_PW + (angle / 180.0) * (MAX_PW - MIN_PW))

def set_joint_angle(joint, angle):
    pi.set_servo_pulsewidth(SERVO_PINS[joint], angle_to_pw(angle))

def detach_non_load_joints():
    """Turn off PWM on base and gripper after settling to prevent hunting noise."""
    pi.set_servo_pulsewidth(SERVO_PINS['base'], 0)
    pi.set_servo_pulsewidth(SERVO_PINS['gripper'], 0)

def move_all_smooth(target_pose, duration_sec):
    global current_pose
    dt = 1.0 / UPDATE_RATE_HZ
    steps = max(1, int(duration_sec * UPDATE_RATE_HZ))
    start_pose = current_pose.copy()

    for step in range(1, steps + 1):
        t0 = time.monotonic()
        
        progress = float(step) / steps
        smooth_factor = (1.0 - math.cos(math.pi * progress)) / 2.0

        for joint in SERVO_PINS:
            if joint in target_pose:
                start_a = start_pose[joint]
                target_a = target_pose[joint]
                interp_angle = start_a + (target_a - start_a) * smooth_factor
                set_joint_angle(joint, interp_angle)
                current_pose[joint] = interp_angle

        elapsed = time.monotonic() - t0
        if dt > elapsed:
            time.sleep(dt - elapsed)

    time.sleep(0.15)
    detach_non_load_joints()

try:
    print("1. Staggered initialization to Home Pose (90 deg) to avoid current spike...")
    for joint, angle in current_pose.items():
        set_joint_angle(joint, angle)
        time.sleep(0.3)  # 300ms delay between each motor start
    time.sleep(1.0)
    detach_non_load_joints()

    # Pose A: Reach forward & open gripper (conservative safe angles)
    pose_a = {'base': 65.0, 'shoulder': 110.0, 'elbow': 75.0, 'gripper': 65.0}
    print(f"2. Moving smoothly to Pose A: {pose_a}")
    move_all_smooth(pose_a, duration_sec=2.0)
    time.sleep(1.0)

    # Pose B: Rotate to other side, lift arm & close gripper
    pose_b = {'base': 115.0, 'shoulder': 80.0, 'elbow': 105.0, 'gripper': 105.0}
    print(f"3. Moving smoothly to Pose B: {pose_b}")
    move_all_smooth(pose_b, duration_sec=2.5)
    time.sleep(1.0)

    # Return to Home Pose
    home_pose = {'base': 90.0, 'shoulder': 90.0, 'elbow': 90.0, 'gripper': 90.0}
    print("4. Returning smoothly to Home Pose...")
    move_all_smooth(home_pose, duration_sec=2.0)

except KeyboardInterrupt:
    print("\nMotion interrupted by user.")

finally:
    print("Releasing all servos...")
    for pin in SERVO_PINS.values():
        pi.set_servo_pulsewidth(pin, 0)
    pi.stop()
    print("Done! Step 1.3 completed.")
