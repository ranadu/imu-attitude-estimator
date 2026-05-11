# IMU Attitude Estimator — Kalman Filter on Embedded Hardware

Real-time roll/pitch estimation using a discrete 2-state Kalman filter, fusing MPU-6050 accelerometer and gyroscope data. Implemented in embedded C for Arduino and STM32, validated in Python simulation.

## What it does

The MPU-6050 gives two complementary but flawed signals:
- **Accelerometer** — accurate long-term angle, but noisy (vibration, linear acceleration)
- **Gyroscope** — smooth and fast, but drifts due to constant bias

This project fuses them with a Kalman filter that simultaneously estimates **attitude** and **gyroscope bias** in real time — no factory calibration required.

## Simulation results

| Method | RMS Error |
|---|---|
| Accelerometer only | 2.01 ° |
| Gyroscope integration | 13.6 ° |
| Complementary filter | 0.36 ° |
| **Kalman filter** | **0.30 °** |

Kalman filter converges on the true gyro bias (0.6 °/s) within ~5 seconds.

![Simulation results](simulation/attitude_estimation_results.png)

## Project structure

```
firmware/
  mpu6050.h / .c          MPU-6050 I2C driver (register-level, no external library)
  kalman.h / .c           2-state discrete Kalman filter
  attitude_estimator.ino  Arduino main sketch (also compatible with STM32duino)
simulation/
  attitude_sim.py         Full Python validation simulation
  attitude_estimation_results.png
```

## Hardware

- Arduino Uno / Nano **or** STM32F103 (Bluepill) via STM32duino
- MPU-6050 IMU breakout board (GY-521 or equivalent)

**Wiring (Arduino):**

| MPU-6050 | Arduino |
|---|---|
| VCC | 3.3 V |
| GND | GND |
| SDA | A4 |
| SCL | A5 |
| AD0 | GND (address 0x68) |

## Running the simulation

```bash
pip install numpy matplotlib
python simulation/attitude_sim.py
```

## Flashing the firmware

Open `firmware/attitude_estimator.ino` in Arduino IDE. Select your board (Uno / Nano / STM32), compile, and flash. Open Serial Monitor at 115200 baud or use the Serial Plotter to see live attitude estimates vs raw accelerometer angle.

## Kalman filter state model

```
State:       x = [roll_angle (°), gyro_bias (°/s)]
Measurement: z = accelerometer-derived angle
Input:       u = gyroscope rate

Predict:  x_k|k-1 = F * x_k-1     F = [[1, -dt], [0, 1]]
Update:   K = P * H^T * (H*P*H^T + R)^-1
          x = x_pred + K * (z - H * x_pred)
```

Tuning parameters in `kalman.h`:
- `Q_angle` — process noise on angle (default 0.001)
- `Q_bias` — process noise on gyro bias (default 0.003)
- `R_measure` — measurement noise from accelerometer (default 0.03)
