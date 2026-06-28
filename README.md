# 🤖 2-Wheel Self-Balancing Robot 
## Video Demo: [Here](asset/video.mp4)
> A self-balancing two-wheeled robot built on STM32F401 + MPU6050, controlled by a Cascade PID (dual-loop PID) algorithm.

---

## 📸 Photos

<!-- Add your robot photos here -->

| Front | Side | Back |
|:-:|:-:|:-:|
| ![Overview](asset/front.jpg) | ![Front](asset/side.jpg) | ![Back](asset/back.jpg) |

<!-- Place your images in the images/ folder and rename them to match the filenames above -->

---

## 🧠 System Overview

The robot operates on a **Cascade PID** principle (two control loops):
### Schematics:
![Schematics](asset/schematic.png)
```
[ Outer Loop - Speed PID ]
    Read encoders → compute RPM → Speed PID → output angle bias

[ Inner Loop - Angle PID ]
    Read MPU6050 → filter angle (Complementary Filter) → Angle PID → drive motor PWM
```

---

## 🛠️ Hardware

| Component | Description |
|---|---|
| **STM32F401CCU6** | Main microcontroller (Black Pill) |
| **MPU6050** | IMU sensor (Accelerometer + Gyroscope) via I2C |
| **DC Motor + Encoder** | 2 DC motors with encoders (45:1 gear ratio, 11 ticks/rev → 1980 ticks/rev) |
| **Motor Driver** | Direction + speed control via GPIO + PWM |

---

## ⚙️ Software

### Platform

- **STM32 HAL** + **FreeRTOS** (CMSIS-OS v1)
- Peripheral configuration via **STM32CubeMX** (`.ioc` file)

### Project Structure

```
2_wheel_robot/
├── Core/
│   ├── Inc/
│   │   ├── main.h
│   │   ├── FreeRTOSConfig.h
│   │   └── stm32f4xx_hal_conf.h
│   └── Src/
│       ├── main.c          # Entry point, initialization, FreeRTOS tasks
│       ├── PID.c / PID.h   # PID controllers (angle + speed)
│       ├── DCmotor.c / .h  # DC motor driver + encoder reading
│       ├── mpu6050.c / .h  # MPU6050 driver (read data, calibration)
│       └── freertos.c      # FreeRTOS configuration
├── Drivers/                # STM32 HAL Drivers
├── Middlewares/            # FreeRTOS middleware
└── 2_wheel_robot.ioc       # STM32CubeMX configuration file
```

### FreeRTOS Tasks

| Task | Priority | Period | Responsibility |
|---|---|---|---|
| `MPUTask` | Realtime | 1 ms (1 kHz) | Read IMU, filter angle, run Angle PID, output PWM |
| `OutterLoopTask` | High | 5 ms (200 Hz) | Read encoders, compute RPM, run Speed PID |
| `DefaultTask` | Normal | — | Start TIM2 interrupt timer |

> **TIM2** runs at 1 kHz and uses its ISR to notify tasks at their respective rates.

---

## 🔧 Control Algorithm

### Complementary Filter

Fuses accelerometer and gyroscope data to estimate the tilt angle:

```
angle = α × (angle + gyro × dt) + (1 - α) × accel_angle
```

With `α = 0.998` — trusts the gyroscope at high frequency, corrects drift with the accelerometer at low frequency.

### Cascade PID

**Inner Loop — Angle PID** (runs at 1 kHz):
- Setpoint: desired balance angle (default `2.8°`)
- Feedback: current angle from Complementary Filter
- Derivative term uses filtered gyroscope data directly → reduces noise

**Outer Loop — Speed PID** (runs at 200 Hz):
- Setpoint: target wheel speed (RPM)
- Feedback: average speed of both wheels (low-pass filtered, `α = 0.15`)
- Output: angle bias injected into the inner loop (clamped to ±15°)

### Default PID Parameters

| Controller | Kp | Ki | Kd |
|---|---|---|---|
| Angle PID | 13.823 | 0.005 | 0.50005 |
| Speed PID | 0.13 | 0.04 | 0.0 |

---

## 🚀 Build & Flash

### Requirements

- **STM32CubeIDE** (or ARM GCC toolchain + OpenOCD)
- **ST-Link V2** programmer

### Steps

```bash
# 1. Clone the repository
git clone https://github.com/Haeako/2WheelRobot.git

# 2. Open STM32CubeIDE
#    File → Import → Existing Projects into Workspace
#    Select the 2_wheel_robot/ folder

# 3. Build: Ctrl + B

# 4. Flash: Run → Debug (F11) or Run (Ctrl + F11)
```

### Important Note

> The robot must be **standing upright and completely still** during startup — the blue LED turns on during MPU6050 calibration and turns off when it is done.

---

## 📌 Peripheral Configuration

| Peripheral | Function |
|---|---|
| **TIM1 CH1/CH2** | PWM output for motor 1 & motor 2 |
| **TIM3** | Encoder timer for motor 1 |
| **TIM4** | Encoder timer for motor 2 |
| **TIM2** | 1 kHz interrupt timer (triggers control tasks) |
| **I2C1** | MPU6050 communication (400 kHz Fast Mode) |
| **USART6** | UART (reserved for debug / remote control) |

---

## 📝 Author

**Haeako** — [github.com/Haeako](https://github.com/Haeako)
