# Design notes

## Architecture

The proposed robot has two legs with actuated hips, knees, and ankles. A body-mounted motor bank transmits torque through cable routes to the joints. This repository implements **one rotational joint only**; it does not implement that complete architecture. The transmission model represents a simplified opposed pair of spans, not a fully specified cable routing, spool, or pretension mechanism.

## Transmission model

Let drive radius be `r_d`, joint radius `r_j`, efficiency `eta`, motor torque `tau_m`, pretension `T0`, friction coefficient `mu`, and wrap angle `theta`. Ideal kinematics give the speed reduction `N = r_j / r_d`; the model approximates delivered joint torque as `eta * N * tau_m` before applying the cable limit. This efficiency is a constant scalar, and is not a detailed loss model.

For a simplified opposed pair, assume tensions `T0 + dT` and `T0 - dT`. The capstan inequality gives `(T0 + dT) / (T0 - dT) <= exp(mu * theta)`. A chosen per-span tension limit also bounds the tight side. The resulting limit is `2 * r_j * min(T0 * (R - 1)/(R + 1), T_limit - T0)`, with `R = exp(mu * theta)`. This is an idealized engineering bound, not a prediction of real slip or a safety factor. It assumes constant pretension, equal moment arms, and positive tensions. Real cable routing and multiple contact surfaces would need their own analysis.

Default drive and joint radii are 12 and 60 mm, giving a 5:1 reduction. The other defaults are assumed values, with no experimentally identified parameters.

## Dynamics and control

`I * q_ddot = tau - b * q_dot - g * sin(q)`

`tau_request = Kp * (q_target - q) - Kd * q_dot`

`tau` is clipped symmetrically to the smaller of the cable limit and the efficiency-adjusted motor limit. `g` is a lumped gravitational torque coefficient, not gravitational acceleration. The controller uses zero desired velocity, even when the reference moves. No integral term or gravity compensation is included.

The simulation samples at fixed intervals and advances velocity before position. It records the initial state and each full time step up to the requested duration; when duration is not divisible by the time step, the final sample is earlier than the requested duration. Smaller time steps should be compared when studying numerical sensitivity; this model makes no general stability guarantee.

## What it would take to advance

A credible system model would include geometry, compliant cable dynamics, joint limits, motor current and temperature, sensor noise, and contact. It would require parameter identification and comparison with measurements, then robust controls and safety review. A stable trajectory in this single-joint model says nothing about whether a biped can stand or walk.

## Analysis and reproducibility

The command-line tool exports a CSV trace and an optional versioned JSON report containing model parameters and metrics. Frequency sweeps repeat the same simulation independently at each frequency, starting from rest. RMS and saturation are computed across all samples; peak values are sampled maxima. Absolute mechanical work uses trapezoidal integration of `abs(torque * velocity)` and is not electrical energy consumption. Compare results across time steps before drawing conclusions.
