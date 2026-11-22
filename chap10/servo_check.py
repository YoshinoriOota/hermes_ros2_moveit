from machine import Pin, PWM
import time

def us_to_duty(us):
    return int(us * 65535 / 20000)   # 20000µs: PWM周期（50Hz）

def sweep(servo, from_us, to_us, step=10, delay=0.02):
    us = from_us
    d = step if to_us > from_us else -step
    while abs(us - to_us) > step:
        us += d
        servo.duty_u16(us_to_duty(us))
        time.sleep(delay)
    servo.duty_u16(us_to_duty(to_us))

PINS = {"J1": 2, "J2": 3, "J3": 4, "J4": 5, "J5": 6, "GRIP": 7}
servos = {}
for name, pin in PINS.items():
    s = PWM(Pin(pin))
    s.freq(50)
    s.duty_u16(us_to_duty(1500))
    servos[name] = s

for name, s in servos.items():
    print("testing:", name)
    sweep(s, 1500, 1700)
    sweep(s, 1700, 1300)
    sweep(s, 1300, 1500)
    time.sleep(0.5)
