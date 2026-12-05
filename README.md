# 2D Quadcopter Simulation & Attitude Control

## Overview

A Python-based 2D quadcopter simulation developed to explore fundamental Guidance, Navigation, and Control (GNC) concepts.

The project focuses on modeling vehicle dynamics, simulating sensor measurements, estimating pitch using sensor fusion, and implementing a PID controller for attitude stabilization.

**Current capabilities:**
- 2D translational and rotational dynamics
- Simulated gyroscope and accelerometer measurements
- Complementary and Kalman filters for pitch estimation
- PID attitude control
- Constant external disturbance torque and disturbance rejection

## System Model

The quadcopter is modeled as a rigid body with two independently controlled rotors.

| Parameter | Value | Units |
|---|---:|---|
| Mass | 1.0 | kg |
| Gravity | 9.81 | m/s² |
| Moment of inertia | 0.02 | kg·m² |
| Rotor arm length | 0.2 | m |
| Simulation timestep | 0.01 | s |
| Initial pitch | 15 | degrees |

The simulation tracks position, velocity, pitch, and angular velocity.

### Equations of Motion

Translational acceleration:

$$a_x = \frac{-(F_L+F_R)\sin(\phi)}{m}$$

$$a_y = \frac{(F_L+F_R)\cos(\phi)-mg}{m}$$

Angular acceleration:

$$\alpha = \frac{L(F_L-F_R)+\tau_d}{I}$$

The equations are numerically integrated using a fixed timestep of 0.01 seconds.

## Sensor Modeling

**Gyroscope**

Measures angular velocity with simulated bias and noise:

$$\omega_{gyro}=\omega+b_g+n_g$$

**Accelerometer**

Currently uses a gravity-only measurement model with simulated noise:

$$a_{x,acc}=g\sin(\phi)+n_x$$

$$a_{y,acc}=g\cos(\phi)+n_y$$

Pitch is calculated from the acceleration measurements:

$$\phi_{acc}=\tan^{-1}\left(\frac{a_{x,acc}}{a_{y,acc}}\right)$$

## Attitude Estimation

Two sensor fusion approaches have been implemented.

**Complementary Filter**

Combines gyroscope integration with accelerometer measurements:

$$\phi_{est}=\alpha(\phi_{est,prev}+\omega_{gyro}\Delta t)+(1-\alpha)\phi_{acc}$$

**Kalman Filter**

A two-state Kalman filter estimates pitch and gyroscope bias:

$$
\hat{x} =
\begin{bmatrix}
\phi \\
b
\end{bmatrix}
$$

The filter predicts the system state using gyroscope measurements and corrects the estimate using accelerometer-derived pitch.

## PID Controller

A PID controller stabilizes the quadcopter at a target pitch of 0 degrees.

$$u=K_pe+K_i\int e\,dt+K_d\frac{de}{dt}$$

The controller uses the Kalman-filtered pitch estimate and bias-corrected gyroscope measurement.

Current gains:

| Gain | Value |
|---|---:|
| $K_p$ | 1.0 |
| $K_i$ | 0.1 |
| $K_d$ | 1.0 |

Differential thrust allocation:

$$F_L=F_{hover}+u$$

$$F_R=F_{hover}-u$$

The controller adjusts rotor thrust to generate corrective torque while maintaining nominal total thrust.

## Current Results

The simulation demonstrates:
- Stabilization from an initial pitch of 15 degrees.
- Gyroscope drift due to sensor bias.
- Pitch estimation using complementary and Kalman filters.
- Gyroscope bias estimation using the Kalman filter.
- PID stabilization under a constant disturbance torque of 0.01 Nm.
- Elimination of steady-state pitch error using integral control.

## Technologies

- Python
- NumPy
- Pandas
- Matplotlib

## Future Development

1. Incorporate translational acceleration into the accelerometer model.
2. Improve Kalman filtering during vehicle acceleration.
3. Introduce realistic motor thrust limits.
4. Extend the controller to position and trajectory tracking.
5. Evaluate robustness under varying disturbances and sensor noise.
