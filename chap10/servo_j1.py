from machine import Pin, PWM

def us_to_duty(us):
    return int(us * 65535 / 20000)   # 20000µs: PWM周期（50Hz）

j1 = PWM(Pin(2))       # GP2 = J1（ピン・関節対応表参照）
j1.freq(50)            # 50Hz = 周期20ms
j1.duty_u16(us_to_duty(1500))   # 1500µs = 中心（90度）
