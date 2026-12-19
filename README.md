# STM32 MEMS Inertial Sensor Real-Time Attitude EKF & Telemetry System

![MEMS inertial sensor](https://img.shields.io/badge/MCU-STM32F446RE-03234B?style=for-the-badge&logo=stmicroelectronics)
![Language](https://img.shields.io/badge/Firmware-C%2B%2B14%20%2F%20C-00599C?style=for-the-badge&logo=cplusplus)
![Sensor](https://img.shields.io/badge/IMU-ICM--20948%20(I2C)-1E88E5?style=for-the-badge)
![Visualization](https://img.shields.io/badge/Telemetry-MATLAB%20Live%20Plot-ED6C02?style=for-the-badge)
![Status](https://img.shields.io/badge/Status-Active%20Development-2E7D32?style=for-the-badge)

A real-time embedded sensor fusion system implementing a **2-State Extended Kalman Filter (EKF)** in C++ on an **STM32 Nucleo-F446RE** microcontroller. The firmware interfaces with a **TDK InvenSense ICM-20948** 9-DoF MEMS IMU over `I2C1`, fuses raw gyroscope and accelerometer measurements into drift-free **Roll** and **Pitch** estimates, and streams live telemetry over `USART2` to MATLAB for real-time visualization and validation.

---
## Live Demo: Real-Time Roll & Pitch Telemetry

> **Real-time MATLAB line chart** tracking live Roll and Pitch attitude estimates streamed from the STM32 Nucleo-F446RE over UART (`115200` baud, 8N1) during physical tilt testing.

<!-- ⬇️ DRAG AND DROP YOUR .mp4 / .mov VIDEO DIRECTLY ON THE LINE BELOW IN GITHUB'S WEB EDITOR ⬇️ -->

<!-- ⬆️ REPLACE THIS LINE WITH THE GITHUB VIDEO LINK ⬆️ -->

---

## Bench Setup

<div align="center">

| Hardware Bench Setup |
| :---: |
| <img src="visuals/bench_setup_1.jpg" alt="Bench Setup 1" width="420"/> <img src="visuals/bench_setup_2.jpg" alt="Bench Setup 2" width="420"/> |

</div>

### Bill of Materials & Pinout

| Component | Specification / Role |
| :--- | :--- |
| **Microcontroller** | STMicroelectronics Nucleo-F446RE (ARM Cortex-M4F @ 180 MHz, hardware FPU) |
| **IMU Sensor** | TDK InvenSense ICM-20948 Breakout (I2C 7-bit address `0x69`) |
| **Debug / Telemetry** | On-board ST-LINK/V2-1 (SWD flashing + Virtual COM Port over `USART2`) |

| ICM-20948 Pin | Nucleo-F446RE Pin | Arduino Header | Function |
| :--- | :--- | :--- | :--- |
| `VIN` / `3V3` | `3V3` | `CN6` | 3.3 V Power Supply |
| `GND` | `GND` | `CN6` | Common Ground |
| `SCL` | `PB8` | `D15` | `I2C1_SCL` (100 kHz Standard Mode) |
| `SDA` | `PB9` | `D14` | `I2C1_SDA` (100 kHz Standard Mode) |

---

## System Architecture

```mermaid
flowchart LR
    A[ICM-20948 IMU<br/>Accel + Gyro] -->|I2C1 PB8/PB9<br/>12-Byte Burst| B[ICM20948 Driver<br/>imu.cpp]
    B -->|SI Units<br/>m/s² & rad/s| C[Attitude EKF<br/>ekf.cpp]
    C -->|Roll & Pitch<br/>Degrees| D[Application Loop<br/>app.cpp]
    D -->|USART2 115200 8N1<br/>ST-LINK VCP| E[MATLAB<br/>Live Plot & Analysis]
```

### Modular 6-File C++ Firmware Design

To keep STM32CubeMX hardware generation cleanly separated from C++ application logic, `main.c` only initializes HAL peripherals (`GPIO`, `USART2`, `I2C1`) and hands execution to C++ via an `extern "C"` bridge:

```text
Core/
├── Inc/
│   ├── app.hpp          # C-to-C++ bridge declaring extern "C" void app_run(void)
│   ├── imu.hpp          # ImuData struct & ICM20948 driver class declaration
│   └── ekf.hpp          # EulerAngles struct & AttitudeEKF class declaration
└── Src/
    ├── main.c           # CubeMX peripheral init -> calls app_run()
    ├── app.cpp          # Main control loop, gyro bias removal, EKF execution, UART telemetry
    ├── imu.cpp          # Bank switching, WHO_AM_I (0xEA) check, 12-byte burst I2C reads
    └── ekf.cpp          # Nonlinear prediction, Jacobian linearization, and Kalman update
```

---

## Mathematical Formulation (2-State EKF)

The filter estimates the attitude state vector $\mathbf{x} = [\phi, \theta]^T$ (**Roll** and **Pitch** in radians):

### 1. Prediction Step (Gyroscope Kinematics)
Using bias-compensated body-frame angular rates $\boldsymbol{\omega} = [p, q, r]^T$ from the gyroscope over time step $\Delta t$:

$$\dot{\phi} = p + (q \sin\phi + r \cos\phi)\tan\theta$$

$$\dot{\theta} = q \cos\phi - r \sin\phi$$

The error covariance $\mathbf{P}$ is propagated using the linearized Jacobian $\mathbf{F} = \mathbf{I} + \frac{\partial f}{\partial \mathbf{x}}\Delta t$:

$$\mathbf{P}_{k\vert{}k-1} = \mathbf{F}_k \mathbf{P}_{k-1\vert{}k-1} \mathbf{F}_k^T + \mathbf{Q}$$

### 2. Update Step (Accelerometer Gravity Reference)
Tilt angles are measured directly from the gravity vector $\mathbf{a} = [a_x, a_y, a_z]^T$:

$$z_\phi = \operatorname{atan2}(a_y, a_z), \qquad z_\theta = \operatorname{atan2}\left(-a_x, \sqrt{a_y^2 + a_z^2}\right)$$

With measurement matrix $\mathbf{H} = \mathbf{I}_2$, the innovation $\mathbf{y}_k = \mathbf{z}_k - \mathbf{x}_{k\vert{}k-1}$, innovation covariance $\mathbf{S}_k = \mathbf{P}_{k\vert{}k-1} + \mathbf{R}$, and Kalman gain $\mathbf{K}_k = \mathbf{P}_{k\vert{}k-1}\mathbf{S}_k^{-1}$ update the state and covariance:

$$\mathbf{x}_{k\vert{}k} = \mathbf{x}_{k\vert{}k-1} + \mathbf{K}_k \mathbf{y}_k, \qquad \mathbf{P}_{k\vert{}k} = (\mathbf{I} - \mathbf{K}_k)\mathbf{P}_{k\vert{}k-1}$$

---

## Sensor Calibration, Bias Compensation & Validation

Static noise characterization was performed on **1,500 stationary samples** (`100 Hz` nominal) to replace placeholder tuning matrices with measured sensor parameters:

* **Gyroscope Zero-Rate Bias ($\text{rad/s}$):** $b_{g_x} = +0.005390$, $b_{g_y} = +0.014160$, $b_{g_z} = -0.003831$
* **Measurement Noise $\mathbf{R}$ ($\text{rad}^2$):** $R_{00} = 9.009 \times 10^{-6}$ (Roll, $\sigma \approx 0.17^\circ$), $R_{11} = 8.914 \times 10^{-6}$ (Pitch, $\sigma \approx 0.17^\circ$)
* **Process Noise $\mathbf{Q}$ ($\text{rad}^2$ at $\Delta t = 0.01\text{ s}$):** $Q_{00} = 7.074 \times 10^{-10}$ (Roll), $Q_{11} = 6.142 \times 10^{-10}$ (Pitch)

### Before vs. After Gyro Bias Compensation

| Metric | Before Bias Removal | After Bias Removal | Difference / Impact |
| :--- | :--- | :--- | :--- |
| **Roll Gyro Zero-Rate Bias** | $+0.005390\text{ rad/s}$ ($+0.31^\circ/\text{s}$) | $\approx 0.00\text{ rad/s}$ | Eliminated **$0.31^\circ/\text{s}$** ($\approx 18.5^\circ/\text{min}$) open-loop drift |
| **Pitch Gyro Zero-Rate Bias** | $+0.014160\text{ rad/s}$ ($+0.81^\circ/\text{s}$) | $\approx 0.00\text{ rad/s}$ | Eliminated **$0.81^\circ/\text{s}$** ($\approx 48.7^\circ/\text{min}$) open-loop drift |
| **Yaw Gyro Zero-Rate Bias** | $-0.003831\text{ rad/s}$ ($-0.22^\circ/\text{s}$) | $\approx 0.00\text{ rad/s}$ | Eliminated **$0.22^\circ/\text{s}$** cross-coupled rate offset |
| **Closed-Loop Bias-Induced EKF Offset** | $+0.35^\circ$ Roll / $+0.98^\circ$ Pitch | $\approx 0.00^\circ$ (drift-free) | Removed steady-state tilt bias inside the fused output |

### Settling Behavior & Numerical Stability Notes
* **Settling Time (Before & After Bias Correction):** Both before and after bias subtraction, the calibrated EKF takes a brief period (**time constant $\tau \approx 1.1\text{–}1.2\text{ s}$**, reaching ~95% convergence in **~3–4 s**) to finish settling onto the exact tilt angle after fast manual rotations. This response is determined by the small empirical $\mathbf{Q}/\mathbf{R}$ ratio (steady-state Kalman gain $K \approx 0.0083\text{–}0.0088$) combined with `HAL_Delay(10)` loop-time overhead relative to the fixed `dt = 0.01f` prediction step—not by bias removal. Moving to a deterministic hardware timer in the next milestone eliminates the `dt` undershoot during fast motion.
* **Matrix Inversion Guard Fix:** With empirical $\mathbf{R} \approx 9 \times 10^{-6}\text{ rad}^2$, the $2 \times 2$ innovation determinant $\det(\mathbf{S})$ drops to $\approx 8.2 \times 10^{-11}$ in steady state. Lowering the singularity guard in `ekf.cpp` from `1e-9f` to `1e-18f` prevented `update()` from aborting prematurely and restored drift-free accelerometer correction.
* **Bench Tilt Verification:** At a physical $90^\circ$ Roll reference, the calibrated EKF converged to **$88.34^\circ\text{–}89.00^\circ$** (within $1.0^\circ\text{–}1.7^\circ$ of reference, consistent with the $\approx 0.79^\circ$ static desk/mounting offset observed on the flat baseline).

### Validation Bench Setup

<div align="center">

| Sensor Validation Bench Setup |
| :---: |
| <img src="visuals/validation_setup_1.jpg" alt="Validation Setup Top View" width="420"/> <img src="visuals/validation_setup_2.jpg" alt="Validation Setup Side View" width="420"/> |

</div>

---

## Getting Started

### 1. Build & Flash Firmware (STM32CubeIDE)
1. Clone this repository and import the project into **STM32CubeIDE**.
2. Verify `I2C1` is mapped to `PB8` (`SCL`) and `PB9` (`SDA`) at `100 kHz`, and `USART2` is configured for `115200` baud, `8N1`.
3. Build the project (`Ctrl + B`) and flash the Nucleo-F446RE via **Run**.
4. Verify the startup banner (`ICM-20948 OK!`) and live telemetry in any serial terminal at `115200` baud.

### 2. Run Live MATLAB Visualization
1. Close any open serial monitor (PuTTY / CubeIDE Console) to free the COM port.
2. Open the MATLAB plotting script in `matlab/`, set `PORT_NAME` to your Nucleo's ST-LINK Virtual COM Port (e.g., `"COM3"` or `"COM4"`), and click **Run**.

---

## Development Roadmap

- [x] **Hardware Bring-Up:** C/C++ mixed build pipeline on STM32F446RE + `USART2` telemetry
- [x] **IMU Driver:** ICM-20948 `I2C1` driver with register bank switching and 12-byte Accel/Gyro burst reads
- [x] **Core EKF:** Real-time 2-state Roll/Pitch EKF running on Cortex-M4F hardware FPU
- [x] **Live Visualization:** Real-time MATLAB serial plotting
- [x] **Sensor Calibration:** Static gyro zero-rate bias removal, empirical $Q$/$R$ noise variance characterization, and tilt validation
- [ ] **Deterministic Timing:** Replace `HAL_Delay` with a hardware timer interrupt (`TIM2`/`TIM6`) locked to an exact `100.0 Hz` ($\Delta t = 10.00\text{ ms}$)
- [ ] **9-DoF Heading:** Integrate internal `AK09916` magnetometer for full Roll, Pitch, and Yaw estimation
- [ ] **Automotive Telemetry:** Transmit fused attitude frames over `CAN1` (`PA11`/`PA12`)

---

## Author

**Joel Joy** — M.Sc. Information and Communication, TU Chemnitz
