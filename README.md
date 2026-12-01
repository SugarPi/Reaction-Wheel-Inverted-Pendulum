
# 1-DOF Inverted Pendulum

A self-balancing inverted pendulum using an MPU6050 IMU, reaction wheel, complementary filter, and PID-based feedback control.

<p align="center">
  <img src="imagesAndVideoDemo/pendulum-front.jpeg" width="400" alt="Front view of inverted pendulum">
</p>

## Overview

Inspired by self-balancing cubes and reaction-wheel stabilization systems, this project explores the control of an inherently unstable mechanical system.

The objective was to design and build a single-degree-of-freedom (1-DOF) inverted pendulum capable of balancing upright without external support.

The system continuously measures its orientation using an MPU6050, estimates its tilt angle through sensor fusion, and adjusts the speed of a motor-driven reaction wheel to generate corrective torque.

This project combines mechanical design, embedded programming, sensor fusion, and feedback control.

## System Architecture

The system consists of four primary subsystems:

1. **Orientation Sensing:** An MPU6050 measures acceleration and angular velocity.
2. **Sensor Fusion:** A complementary filter combines accelerometer and gyroscope measurements to estimate the pendulum's angle.
3. **Feedback Control:** A PID controller calculates the required motor response based on angular error, angular velocity, and accumulated error.
4. **Reaction Wheel:** A motor adjusts the reaction wheel's angular velocity to generate corrective torque.

## How It Works

### 1. IMU Measurements

The MPU6050 communicates with the Arduino Uno through I2C.

The accelerometer and gyroscope are configured with the following measurement ranges:

- Accelerometer: ±2g
- Gyroscope: ±250°/s

The accelerometer estimates the pendulum's orientation relative to gravity, while the gyroscope measures angular velocity.

### 2. Complementary Filter

Accelerometer measurements are susceptible to vibration and noise, while gyroscope measurements accumulate integration drift over time.

To combine their advantages, a complementary filter estimates the pendulum's orientation.

The implementation uses a 2% accelerometer contribution and a 98% gyroscope contribution:

$$
\theta_{gyro} = \theta_{previous} + \omega dt
$$

$$
\theta_{filtered} = 0.02\theta_{acc} + 0.98\theta_{gyro}
$$

Where:

- $\theta_{acc}$: Angle estimated from accelerometer measurements.
- $\omega$: Angular velocity measured by the gyroscope.
- $dt$: Time elapsed between measurements.
- $\theta_{filtered}$: Final estimated angle.

### 3. PID-Based Feedback Control

The estimated angle is compared against the target angle to determine the corrective motor response.

The controller incorporates proportional, integral, and angular-velocity feedback, along with an additional reaction-wheel speed damping term.

The implemented control equation is:

$$
u = K_p e - K_d\omega - K_w RPM + K_i\int e\,dt
$$

Where:

- $e$: Angular error.
- $\omega$: Angular velocity.
- $RPM$: Reaction-wheel rotational speed.
- $K_p$: Proportional gain.
- $K_d$: Angular-velocity feedback gain.
- $K_i$: Integral gain.
- $K_w$: Wheel-speed damping gain.

The integral term is constrained to limit accumulated error.

The current controller gains are:

| Parameter | Value |
|---|---:|
| $K_p$ | 60 |
| $K_d$ | 2.2 |
| $K_i$ | 0.1 |
| $K_w$ | 0.3 |

### 4. Encoder Feedback and Motor Control

An encoder provides feedback on the reaction wheel's rotational speed.

Encoder pulses are counted using an external interrupt on Arduino pin 2. The second encoder channel is used to determine rotational direction.

The controller calculates wheel RPM approximately every 100 ms.

Motor control is implemented using:

- Direction control on pin 11.
- Brake control on pin 8.
- PWM output on pin 9.

The PWM signal is generated using the Arduino Uno's Timer1 hardware registers rather than the standard `analogWrite()` function.

Timer1 is configured in Fast PWM mode 14 with a prescaler of 1 and a TOP value of 639, producing a 25 kHz PWM frequency.

The controller converts its output into a motor command, which determines the PWM duty cycle and motor direction.

## Hardware

| Component | Description |
|---|---|
| Microcontroller | Arduino Uno R3 |
| IMU | MPU6050 |
| Motor | 24H Nidec Motor |
| Encoder | Motor-mounted encoder |
| Power Supply | 12V 1200mAh rechargeable Li-ion battery |
| Prototyping | Breadboard |
| Shaft | 6mm flange shaft |
| Shaft | 5mm × 50mm shaft |
| Fasteners | M3/M8 screws and nuts |
| Other | M3 brass inserts and 5mm bore screw collars |

## Mechanical Design

The mechanical assembly consists of a supporting frame, motor, and reaction wheel.

The motor drives the reaction wheel, allowing changes in angular momentum to generate corrective torque on the pendulum.

The frame and shaft assembly support the rotating components while allowing the pendulum to rotate around its single degree of freedom.

## Future Improvements

- **Improved Sensor Fusion:** Explore a Kalman filter for potentially more accurate orientation estimation.
- **Custom PCB:** Replace breadboard wiring with a custom PCB to improve reliability and reduce wiring complexity.
- **Mechanical Optimization:** Reduce unnecessary mass and improve structural rigidity.
- **Multi-Axis Stabilization:** Expand the project into a self-balancing cube using multiple reaction wheels.
