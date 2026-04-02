prev_e = 0

def control(Kp, Kd, Ki, e, dt):
    global prev_e

    # Proportional
    P = Kp * e

    # Derivative
    derivative_e = (e - prev_e) / dt
    prev_e = e
    D = Kd * derivative_e

    return P + D
