# Inverted Pendulum on a Cart — LQR Control in MATLAB

A MATLAB, Simulink and Simscape Multibody project that models and stabilises an inverted pendulum on a cart using full-state Linear Quadratic Regulator (LQR) feedback.

The upright pendulum is naturally unstable: a small tilt grows under gravity unless the cart moves quickly underneath it. This project derives the mathematical model, proves the open-loop instability and controllability, designs an optimal LQR controller, and validates balancing and disturbance rejection on a nonlinear 3D physical model.


## Highlights

- Linearised fourth-order state-space model of the cart–pendulum system
- Open-loop instability verified with the Routh–Hurwitz criterion
- Complete controllability verified with Kalman's rank test
- LQR controller designed by solving the continuous algebraic Riccati equation
- Closed-loop stability, damping and settling-time analysis
- Simulink/Simscape Multibody validation from a 10° initial tilt
- Live disturbance-rejection test using a 15 N horizontal shove
- LQR weighting sensitivity study across three control-effort penalties
- Hardware blueprint for translating the simulation to an embedded prototype

## System parameters

| Parameter | Symbol | Value |
|---|---:|---:|
| Cart mass | \(M\) | 1.0 kg |
| Pendulum mass | \(m\) | 0.2 kg |
| Rod length | \(L\) | 0.6 m |
| Pivot-to-centre-of-mass distance | \(l\) | 0.3 m |
| Rod moment of inertia about its centre of mass | \(I\) | 0.006 kg·m² |
| Gravity | \(g\) | 9.81 m/s² |

The state vector is

\[
\mathbf{x} = [x,\ \dot{x},\ \phi,\ \dot{\phi}]^T
\]

where \(x\) is cart position and \(\phi\) is pendulum angle from upright. The single control input is the horizontal cart force \(u(t)=F(t)\).

## Control design

The LQR weighting matrices are

\[
Q = \operatorname{diag}(10,\ 1,\ 100,\ 10), \qquad R = 0.1
\]

The pendulum angle receives the largest penalty because keeping the rod upright is the primary objective, while \(R\) limits excessive motor force. Solving the Riccati equation gives

\[
K = [-10.00,\ -12.30,\ -81.06,\ -17.82]
\]

and the full-state feedback law is

\[
u(t) = -K\mathbf{x}(t)
     = 10.00x + 12.30\dot{x} + 81.06\phi + 17.82\dot{\phi}.
\]


## Key results

| Result | Value |
|---|---:|
| Unstable open-loop pole | \(+5.29\) rad/s |
| Controllability rank | 4 of 4 |
| Closed-loop poles | \(-1.27 \pm 1.13j,\ -3.24,\ -24.92\) |
| Dominant damping ratio | 0.75 |
| Dominant natural frequency | 1.70 rad/s |
| Settling time from 10° tilt | 3.39 s |
| Maximum cart excursion | 0.213 m |
| Peak control force | 14.15 N |
| Steady-state error | 0 |
| Disturbance test | Recovery from a 15 N, 0.2 s shove |


## Analysis

### Open-loop instability

Without feedback, a 1° tilt diverges exponentially and the pendulum falls past horizontal in under one second.


### Pole movement

LQR feedback moves every closed-loop pole into the left-half plane, changing the naturally unstable plant into an asymptotically stable system.


### Weighting sensitivity

Three values of \(R\) were compared with \(Q\) fixed. \(R=0.1\) was selected because it provides nearly the settling speed of the aggressive design without more than doubling the peak motor force.

| \(R\) | Settling time | Peak force | Maximum cart travel |
|---:|---:|---:|---:|
| 0.01 | 3.27 s | 37.46 N | 0.190 m |
| **0.10** | **3.39 s** | **14.15 N** | **0.213 m** |
| 1.00 | 3.95 s | 7.23 N | 0.277 m |


## Simulink and Simscape model

The controller was validated on a nonlinear 3D rigid-body model containing the track, cart, prismatic joint, revolute joint and pendulum rod. Joint sensors provide cart position/velocity and pendulum angle/angular velocity to the LQR gain block.



## Run the MATLAB design script

Open MATLAB in this repository and run:

```matlab
run('src/controlca.m')
```

The script defines the physical parameters, builds the state-space model, solves the Riccati equation and displays the LQR gain matrix \(K\).

## Repository contents

```text
.
├── README.md
└── src/
    └── controlca.m
```

## Hardware direction

The simulation architecture maps naturally to a physical prototype using a linear rail, DC motor and belt drive, pendulum angle encoder, cart position encoder and an ESP32/STM32 microcontroller running the discrete LQR law at 200–500 Hz.


## Future work

- Energy-based swing-up control from the hanging position
- Luenberger observer or Kalman filter for noisy velocity estimation
- Discrete-time LQR implementation on an embedded controller
- Physical prototype construction and experimental validation

## Project context

This was an ECE305 Control Systems project at Lovely Professional University, completed by Suddula Lokesh Kumar Yadav and Ankita Kumari under the guidance of Dr. Anuj Jain.
