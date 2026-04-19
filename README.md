# ENGR321 Lab 2: On/Off and PID Control in Webots

I built this project in Webots to study feedback control on a single-joint rotational system.
In this lab, I compare bang-bang control against proportional, derivative, and integral feedback under different simulation conditions.

My goal was to understand how controller structure and gain tuning affect:
- rise time
- overshoot
- settling time
- steady-state error

## Project Layout

- `controllers/webots_onoff_controller/`
  - `onoff_controller.py`: on/off (bang-bang) control law
  - `webots_onoff_controller.py`: Webots robot loop + live plot process
- `controllers/webots_pid_controller/`
  - `pid_controller.p.py`: P-only control
  - `pid_controller.pd.py`: PD control
  - `pid_controller.pid.py`: PID control
  - `pid_controller.py`: active PID control law used by default
  - `webots_pid_controller.py`: Webots robot loop + live plot + gain sliders
- `controllers/webots_pid_controller_windup/`
  - `pid_controller.py`: PID with integral accumulation
  - `webots_pid_controller_windup.py`: fixed high-gain PID setup to expose windup behavior
- `worlds/`
  - `1.onoff_controller.horizontal.wbt`
  - `2.pid_controller.horizontal.wbt`
  - `3.pid_controller.vertical.wbt`
  - `4.pid_controller.noise.wbt`
  - `5.pid_controller.vertical.windup.wbt`

## How I Implemented the Controllers

### 1) On/Off Controller (Sublab 1)

Control law in `onoff_controller.py`:

- if error > 0: command +1
- else: command -1

In `webots_onoff_controller.py`, I scale that command by max motor torque and apply it directly.
I switch the joint between two targets (`pi/2` and `0`) every cycle.

What I observed:
- very aggressive motion
- short rise time
- persistent oscillation around the target
- limited ability to settle near the final angle

This is the typical bang-bang tradeoff: fast response, but weak smoothness near the setpoint.

### 2) PID Controller with Interactive Tuning (Sublab 2)

In `webots_pid_controller.py`, motor torque is computed from:

\[
u(t) = K_p e(t) + K_i \int e(t)\,dt + K_d \frac{de(t)}{dt}
\]

where error is target angle minus measured angle.

The Matplotlib slider UI lets me tune `Kp`, `Kd`, and `Ki` while the simulation runs.
I clamp torque to motor limits so commands stay physically valid.

How I interpreted tuning:
- Increase `Kp` to reduce rise time, but watch for overshoot.
- Increase `Kd` to damp motion and reduce oscillation.
- Increase `Ki` to remove steady-state error, but use caution because integral accumulation can destabilize transient behavior.

### 3) Windup Demonstration

`webots_pid_controller_windup.py` uses fixed gains (`Kp=20`, `Kd=2`, `Ki=1`) and persistent integral accumulation.
In the vertical/windup world, this setup made it easier for me to see integral windup effects:
- controller output stays saturated
- integral term keeps accumulating during saturation
- once error changes sign, the stored integral drives overshoot and slower recovery

## How I Ran the Lab in Webots

1. Open Webots.
2. Load a world from the `worlds/` folder.
3. Run the simulation.
4. For on/off and PID worlds, observe the live response plot.
5. In PID mode, I used sliders to tune gains and compare trajectories.

Tip: I got the clearest results by repeating the same target move and changing only one gain at a time.

## My Experiment Workflow

1. Start with P-only behavior.
2. Add derivative gain to reduce overshoot.
3. Add small integral gain to reduce residual steady-state error.
4. Validate in noisy and vertical worlds.
5. Finish with the windup world to document integral-side effects.

For each run, I recorded:
- rise time
- percent overshoot
- settling time (with tolerance band)
- steady-state error
- any oscillation or saturation events

## Notes on the Codebase

- PID state (`prev_e`, `integral_e`) is stored as module-level variables in the PID files.
- The PID and on/off controllers both send telemetry to plotting routines so I can visually compare target and measured trajectories.
- The alternate files `pid_controller.p.py`, `pid_controller.pd.py`, and `pid_controller.pid.py` are useful reference versions for comparing control structures.

## Academic Integrity Statement

This repository is for ENGR321 lab documentation and learning.
Do not copy this work and submit it as your own.
Use it only as a reference, and complete your own analysis, implementation, and report in line with your course integrity policy.

---

Prepared by Ayanle Aideed for ENGR321 Spring 2026 Lab 2 control-system analysis in Webots.
