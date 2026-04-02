from controller import Robot

from pid_controller import control

import numpy as np

import math

class MyController(Robot):
    def __init__(self):
        super().__init__()

        self.motor = self.getDevice("rotational motor")
        self.sensor = self.getDevice("position sensor")
        self.indicator = self.getDevice("rotational motor indicator")

        self.sensor.enable(int(self.getBasicTimeStep()))

    def run(self):
        max_torque = self.motor.getMaxTorque()

        target_angle = math.pi / 2
        Kp = 20
        Kd = 2
        Ki = 1

        if self.step(int(self.getBasicTimeStep())) == -1:
            return

        while True:
                t = target_angle
                self.indicator.setPosition(t)

                current_angle = self.sensor.getValue() or 0
                e = t - current_angle

                control_input = max(min(control(Kp, Kd, Ki, e, self.getBasicTimeStep() / 1000), max_torque), -max_torque)
                self.motor.setTorque(control_input)

                if self.step(int(self.getBasicTimeStep())) == -1:
                        return

if __name__ == '__main__':
    controller = MyController()
    controller.run()
