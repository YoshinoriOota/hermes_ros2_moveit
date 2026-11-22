from machine import Pin, PWM

j1 = PWM(Pin(2))
j1.freq(50)
j1.duty_u16(int(1500 * 65535 / 20000))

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

sweep(j1, 1500, 1800)   # 中心からゆっくり右へ
sweep(j1, 1800, 1500)   # 中心へ戻る
