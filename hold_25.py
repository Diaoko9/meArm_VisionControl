import time
import lgpio

SERVO_PIN = 25  # BCM GPIO18 (Physical Pin 12)
FREQ_HZ = 50
CENTER_PW = 1500  # 1500 microseconds = 25 degrees

# Open GPIO chip 0 and claim the pin
h = lgpio.gpiochip_open(0)
lgpio.gpio_claim_output(h, SERVO_PIN)

try:
    print("Moving servo to 25 degrees...")
    
    # 1. Send the PWM signal to move the servo
    lgpio.tx_servo(h, SERVO_PIN, CENTER_PW, FREQ_HZ)
    
    # 2. Wait 1 second to give the motor enough time to reach the physical position
    time.sleep(1.0)
    
    print("Position reached. Detaching PWM signal to eliminate jitter...")
    
    # 3. Send a pulse width of 0. This stops the PWM signal. 
    # The servo will stop actively "hunting" and the jitter will disappear.
    lgpio.tx_servo(h, SERVO_PIN, 0, FREQ_HZ)
    
    print("Holding position silently. Press Ctrl+C to exit.")
    
    # Keep the script running so you can observe the quiet hold
    while True:
        time.sleep(1)

except KeyboardInterrupt:
    print("\nTest stopped by user.")

finally:
    # Safely release resources on exit
    lgpio.tx_servo(h, SERVO_PIN, 0, FREQ_HZ)
    lgpio.gpio_free(h, SERVO_PIN)
    lgpio.gpiochip_close(h)
