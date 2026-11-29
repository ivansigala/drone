# Modelling and Control Design

This document summarises the design work behind the flight controller: how the motors and the airframe were modelled, how the controller was designed and simulated, and what the sensor measurements showed. It comes from the report of the Automatic Control course at ITESO, written by Diego Iván Sigala Sánchez and Andres Padilla Camarena.

The project's goal was a quadcopter that follows a list of GPS coordinates over the university's car park while a camera sends video to a ground station, where the free spaces are found from the images. The firmware in this repository is the flight controller of that drone.

![Prototype](prototype_v1.jpg)

*The first prototype on the bench.*

## Hardware

| Part | Choice |
|------|--------|
| Frame | Carbon-fibre racing frame, "squashed X": 107.7° between the front arms, 72.3° between the side arms, motors 161 mm from the centre |
| Battery | 6-cell lithium pack, 22.2 V nominal |
| ESC | T-Motor F60A Mini, 4-in-1, AM32 firmware with UART telemetry (motor speed and ESC temperature) |
| Flight controller | NXP FRDM-MCXN947 |
| Sensors | BNO085 IMU, BME280 barometer, GPS module |
| Video link | Digital air and ground units with an IMX415 camera |

## Motor Model from Measurements

The motor and ESC were not modelled from first principles. Each motor was driven with a DShot throttle ramp from 100 to 300, with the propeller on, while its speed was recorded from the ESC telemetry. The System Identification Toolbox of MATLAB then fitted a second-order state-space model to each data set.

![Throttle ramp and measured speed](motor_identification_ramp.jpg)

*Top: measured speed in rpm. Bottom: throttle command.*

The four models respond alike. Their step responses settle in 61 to 69 ms and their gains agree within about 2 %, at roughly 140 rpm per throttle unit.

![Step responses of the four motor models](motor_step_responses.jpg)

| Motor | Settling time (2 %) |
|-------|---------------------|
| 1 | 61.0 ms |
| 2 | 67.4 ms |
| 3 | 69.0 ms |
| 4 | 64.5 ms |

Each motor gets its own speed loop, a PID acting on the error between the commanded speed and the speed reported by the ESC, because the identified states have no physical meaning that a state-feedback law could use.

## Airframe Model

The equations of motion were written for a frame whose arms are not at 90°, using the measured geometry above.

| Parameter | Value |
|-----------|-------|
| Mass | 0.600 kg |
| Motor position from the geometric centre | x = 0.1265 m, y = 0.0931 m |
| Inertia tensor (diagonal) | 0.0038, 0.0056, 0.0055 kg·m² |
| Inertia tensor (xy term) | 0.0001 kg·m² |

Assumptions: no aerodynamic drag in the base model, a rigid X-type frame, and a centre of mass that may differ from the geometric centre.

The model maps the four squared motor speeds to total thrust and three torques through a 4 × 4 matrix. With the parameters of this frame the matrix has rank 4, so the controller's thrust and torque demands can always be turned back into four motor speeds.

## Sliding-Mode Controller

The airframe is unstable and nonlinear, so the outer loops use sliding-mode control. For each controlled variable, with error `e = r - x`:

```
s  = de/dt + λ·e                      sliding surface
ẍ  = r̈ + λ·de/dt + K·sat(s / ε)       commanded acceleration
```

The saturation function replaces the sign function inside a band of width `ε`, which removes most of the chattering.

The position controllers for X and Y produce the roll and pitch references; Z, roll, pitch and yaw produce the thrust and the three torques. Those are converted to motor speeds with the inverse of the matrix above and handed to the four motor speed loops.

Gains of the first design:

| Loop | λ | K | ε |
|------|---|---|---|
| X | 1.5 | 0.5 | 0.3 |
| Y | 1.5 | 0.5 | 0.3 |
| Z | 3 | 1 | 0.1 |
| Roll | 5 | 3 | 0.1 |
| Pitch | 5 | 3 | 0.1 |
| Yaw | 5 | 3 | 0.1 |

## Simulation

The controller was simulated in Simulink on the airframe model together with the four identified motor models and their speed loops.

**Constant references** (X = 5 m, Y = 4 m, Z = 3 m). Left column: position; right column: velocity.

![Position response to constant references](smc_constant_refs_position.jpg)

![Attitude during the same manoeuvre](smc_constant_refs_attitude.jpg)

**Time-varying references.** Climb to 5 m, then from t = 20 s follow `X = sin(0.4 t)`, `Y = cos(0.4 t)`: a circle of 1 m radius.

![Position response to the circular reference](smc_circle_position.jpg)

![Simulated path](smc_circle_trajectory.png)

The controller followed both sets of references in simulation. This is the continuous-time design; it had not yet been discretised for a fixed sampling period when the report was written.

## Sensor Noise and the Altitude Filter

Altitude is estimated with a Kalman filter whose state is altitude and vertical speed. The vertical acceleration drives the prediction and an altitude measurement corrects it. Its two noise covariances were taken from recordings with the drone at rest.

**Accelerometer**, 100 Hz for 60 s:

![Accelerometer at rest](accel_static_noise.jpg)

![Histograms of the three axes](accel_noise_histograms.jpg)

| Axis | Standard deviation |
|------|--------------------|
| x | 0.0126 m/s² |
| y | 0.0114 m/s² |
| z | 0.0197 m/s² |

**Barometer** (BME280), 100 Hz for 120 s:

![Barometer at rest](baro_static_noise.jpg)

![Histograms of pressure and altitude](baro_noise_histograms.jpg)

| Quantity | Standard deviation |
|----------|--------------------|
| Pressure | 3.93 Pa |
| Altitude from the pressure | 0.41 m |

Both sensors give close to normal distributions, which is what the filter assumes. The barometer's altitude, however, wanders between about -1.5 m and +1.5 m at rest, too much to hold a height near the ground. The firmware in this branch takes its altitude measurement from a downward range sensor instead (see the main README).

## Not Covered Here

- Position estimation in X and Y, and GPS navigation.
- Tuning of the four motor speed loops on the real motors.
- Flight tests.
