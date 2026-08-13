# PID-Based DC Motor Speed Control

A closed-loop DC motor speed control project implemented using MATLAB and C. The project demonstrates PID control, discrete-time feedback, PWM-style control saturation, motor modeling, and verification of the C implementation against MATLAB.

## Project Overview

The project simulates a DC motor whose speed is controlled using a PID controller.

The control loop follows:

Desired Speed → Error Calculation → PID Controller → Motor Model → Feedback

The controller continuously compares the desired motor speed with the actual motor speed and adjusts the control input to minimize the error.

The PID controller is implemented in both MATLAB and C, and the two implementations are compared to verify the C algorithm.

## Control System

The control error is calculated as:

e[k] = r[k] - y[k]

The discrete PID controller is:

u[k] = Kp × e[k] + Ki × Σe[k]Ts + Kd × (e[k] - e[k-1])/Ts

where:

- e[k] = control error
- r[k] = desired speed
- y[k] = measured motor speed
- Kp = proportional gain
- Ki = integral gain
- Kd = derivative gain
- Ts = sampling time
- u[k] = control input

## System Parameters

| Parameter | Value |
|---|---:|
| Sampling Time | 0.01 s |
| Simulation Time | 10 s |
| Desired Speed | 100 |
| Proportional Gain (Kp) | 2 |
| Integral Gain (Ki) | 1 |
| Derivative Gain (Kd) | 0.05 |
| Motor Gain | 1 |
| Motor Time Constant | 0.5 s |
| Control Range | 0–255 |

## Motor Model

A first-order motor model is used:

dy/dt = (K × u - y) / τ

where:

- K = motor gain
- τ = motor time constant
- u = control input
- y = motor speed

The model is discretized using the sampling time for simulation.

## PID Controller

### Proportional Term

The proportional term responds to the current error:

P = Kp × e[k]

### Integral Term

The integral term accumulates past errors and helps reduce steady-state error:

I = Ki × Σe[k]Ts

### Derivative Term

The derivative term responds to the rate of change of error:

D = Kd × (e[k] - e[k-1])/Ts

The three terms are combined to generate the control signal.

## Embedded Systems Concept

The controller operates at a fixed sampling interval of 10 ms.

The control output is limited to:

0 ≤ u[k] ≤ 255

This represents an 8-bit PWM-style control range commonly used in embedded motor-control applications.

## C and MATLAB Verification

The PID controller and motor model were implemented independently in C and MATLAB using the same parameters.

The C-generated motor speed and control signal closely overlap with the MATLAB results, verifying the C implementation.

## Results

### Motor Speed — C vs MATLAB

![PID Speed Comparison](Results/pid_speed_comparison.png)

The motor speed tracks the desired speed and approaches the reference value over time.

### PID Control Output — C vs MATLAB

![PID Control Comparison](Results/pid_control_comparison.png)

The control signal initially increases to accelerate the motor and gradually settles as the motor approaches the desired speed.

## Project Structure

```text
PID-DC-Motor-Control/
│
├── C/
│   └── pid_controller.c
│
├── MATLAB/
│   ├── pid_motor_control.m
│   └── compare_c_matlab.m
│
├── Results/
│   ├── pid_results.csv
│   ├── pid_speed_comparison.png
│   └── pid_control_comparison.png
│
└── README.md
