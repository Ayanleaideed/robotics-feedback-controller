from controller import Robot

from pid_controller import control

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.widgets as wid

import math
import multiprocessing as mp

class ProcessPlotter:
    def __init__(self):
        self.prev_t = []
        self.prev_r = []
        self.prev_y = []
        self.t = []
        self.r = []
        self.y = []

    def terminate(self):
        plt.close('all')

    def call_back(self):
        while self.pipe.poll():
            command = self.pipe.recv()
            if command is None:
                self.terminate()
                return False
            elif command == 'reset':
                self.prev_t = self.t
                self.prev_r = self.r
                self.prev_y = self.y
                self.t = []
                self.r = []
                self.y = []
            else: # append
                self.t.append(command[0])
                self.r.append(command[1])
                self.y.append(command[2])

        self.lpr.set_xdata(self.prev_t)
        self.lpr.set_ydata(self.prev_r)
        self.lpy.set_xdata(self.prev_t)
        self.lpy.set_ydata(self.prev_y)
        self.lr.set_xdata(self.t)
        self.lr.set_ydata(self.r)
        self.ly.set_xdata(self.t)
        self.ly.set_ydata(self.y)

        self.fig.canvas.draw()
        return True

    def __call__(self, pipe, xlim, ylim):
        self.pipe = pipe
        self.fig, self.ax = plt.subplots()
        plt.subplots_adjust(bottom=0.3)
        plt.xlim(xlim)
        plt.ylim(ylim)

        self.lpr, = self.ax.plot(self.prev_t, self.prev_r, color='0.5', alpha=0.1)
        self.lpy, = self.ax.plot(self.prev_t, self.prev_y, color='0.5', alpha=0.1)
        self.lr,  = self.ax.plot(self.t, self.r)
        self.ly,  = self.ax.plot(self.t, self.y)

        timer = self.fig.canvas.new_timer(interval=100)
        timer.add_callback(self.call_back)
        timer.start()

        axP = plt.axes([0.1, 0.15, 0.8, 0.03])
        axD = plt.axes([0.1, 0.10, 0.8, 0.03])
        axI = plt.axes([0.1, 0.05, 0.8, 0.03])

        sP  = wid.Slider(axP, 'Kp', 0, 20, valinit=0.1)
        sD  = wid.Slider(axD, 'Kd', 0, 1, valinit=0)
        sI  = wid.Slider(axI, 'Ki', 0, 1, valinit=0)

        def update(val):
            self.pipe.send((sP.val, sD.val, sI.val))
        sP.on_changed(update)
        sD.on_changed(update)
        sI.on_changed(update)

        plt.show()

class MyController(Robot):
    def __init__(self, pipe):
        super().__init__()

        self.motor = self.getDevice("rotational motor")
        self.sensor = self.getDevice("position sensor")
        self.indicator = self.getDevice("rotational motor indicator")

        self.sensor.enable(int(self.getBasicTimeStep()))

        self.pipe = pipe

    def run(self):
        max_torque = self.motor.getMaxTorque()
        plot_duration = 2

        target_angle = [math.pi / 2, 0]
        Kp = 0.1
        Kd = 0
        Ki = 0

        if self.step(int(self.getBasicTimeStep())) == -1:
            return

        while True:
            start_time = self.getTime()

            for i in range(len(target_angle)):
                t = target_angle[i]
                self.indicator.setPosition(t)

                while self.getTime() - start_time < ((i + 1) / 2 * plot_duration):
                    current_angle = self.sensor.getValue() or 0
                    e = t - current_angle

                    self.pipe.send((self.getTime() - start_time, t, current_angle))

                    control_input = max(min(control(Kp, Kd, Ki, e, self.getBasicTimeStep() / 1000), max_torque), -max_torque)
                    self.motor.setTorque(control_input)

                    if self.step(int(self.getBasicTimeStep())) == -1:
                        self.pipe.send(None)
                        return
            # receive & update KP, KD, KI
            while self.pipe.poll():
                command = self.pipe.recv()
                Kp = command[0]
                Kd = command[1]
                Ki = command[2]

            self.pipe.send('reset')

if __name__ == '__main__':
    controller_pipe, plotter_pipe = mp.Pipe()
    plotter_process = mp.Process(target=ProcessPlotter(), args=(plotter_pipe, (0, 2), (-1.5, math.pi / 2 + 1.5)), daemon=True)
    plotter_process.start()

    controller = MyController(controller_pipe)
    controller.run()
