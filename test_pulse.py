import time
import lgpio

SERVO_PIN = 18  # GPIO18 = Physical Pin 12

# Open GPIO chip 0
h = lgpio.gpiochip_open(0)

# CRITICAL: Explicitly claim the pin as an output first
err = lgpio.gpio_claim_output(h, SERVO_PIN)
print(f"Claim output status (0 means OK): {err}")

try:
    print("Moving to 90 deg (1500 us)...")
    res = lgpio.tx_servo(h, SERVO_PIN, 1500, 50)
    print(f"tx_servo return value: {res}")
    time.sleep(2.0)

    print("Moving to 45 deg (1000 us)...")
    lgpio.tx_servo(h, SERVO_PIN, 1000, 50)
    time.sleep(2.0)

    print("Moving to 135 deg (2000 us)...")
    lgpio.tx_servo(h, SERVO_PIN, 2000, 50)
    time.sleep(2.0)

finally:
    lgpio.tx_servo(h, SERVO_PIN, 0, 50)
    lgpio.gpio_free(h, SERVO_PIN)
    lgpio.gpiochip_close(h)
    print("Test finished.")
