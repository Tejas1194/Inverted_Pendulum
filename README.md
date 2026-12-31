# Propeller-driven inverted pendulum

A rod that balances upright using two small propellers that push in opposite directions. An Arduino reads the tilt, runs a PID controller and sets the motor speeds.

It was my second B.Tech project at IIT Bombay (ME 496, 2026), guided by Prof. Vivek Sangwan.

## Result on hardware

- Balances in real time after being placed near upright.
- Recovers from pushes of about 15-20°. Beyond that, the motors cannot overcome gravity.
- Cuts the motors automatically if it tilts more than 45° from the target.

It took four hardware versions to get there. `docs/report.pdf` explains what failed in each one.

## How it works

- **Sensing:** a complementary filter combines the accelerometer and gyroscope to estimate tilt.
- **Control:** PID with a limit on the integral term, using the gyroscope rate directly for damping.
- **Motors:** the two propellers sit at different distances from the pivot, so the design accounts for their different leverage.

## Run it

- **Simulation:** open `simulation/sim_inverted_pendulum.m` in MATLAB and run it. It applies a random push every 5 seconds and plots the angle, controller output and motor torques.
- **Hardware:** upload `arduino/inverted_pendulum/inverted_pendulum.ino` to an Arduino Uno with an MPU6050-compatible IMU at address 0x68 and an L298N motor driver.

## Files

| File | What it is |
|---|---|
| `arduino/` | Controller that runs on the hardware |
| `simulation/` | MATLAB simulation |
| `cad/` | SolidWorks parts, assembly and drawing |
| `docs/report.pdf` | Full write-up |
| `early_version/` | Swing-up model from my [quadcopter-pendulum project](https://github.com/Tejas1194/Drone_Pendulum); not used by the simulation above |
