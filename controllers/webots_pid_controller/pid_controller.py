prev_e = 0
integral_e = 0

def control(Kp, Kd, Ki, e, dt):
    global prev_e
    global integral_e

    #e = (prev_e + e) / 2

    # Proportional
    P = Kp * e

    # Integral
    integral_e = integral_e + e * dt
    I = Ki * integral_e

    # Derivative
    derivative_e = (e - prev_e) / dt
    prev_e = e
    D = Kd * derivative_e

    return P + I + D
