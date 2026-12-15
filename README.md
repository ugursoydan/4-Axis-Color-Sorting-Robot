# 4-Axis Color Sorting Robot Arm (STM32F407)

<img src="Robot_Design.jpeg" width="600" alt="Robot Arm Design">

An automated 4-DOF color-sorting robotic arm powered by an **STM32F407** microcontroller, combining inverse kinematics, closed-loop encoder-based PID motor control, and I2C color sensing.

## Key Features
- **Microcontroller:** STM32F407VGTx (STM32CubeIDE, HAL & bare-metal register access)
- **Actuation & Feedback:** 4 DC geared motors with quadrature encoders (`TIM` encoder & dual-channel PWM modes) + continuous-rotation servo gripper (`MG90S`)
- **Control Architecture:** Joint-level `RobotEklemi` control struct with `Kp/Ki/Kd` PID loop, deadband compensation, and synchronized multi-axis trajectory stepping (`IK_ile_Yavas_Git`)
- **Kinematics:** Analytical 4-DOF inverse kinematics (`D1 = 43.0 mm`, `A2 = 155.2 mm`, `A3 = 128.2 mm`, `A4 = 193.4 mm`)
- **Sensing:** `TCS34725` RGB color sensor interfaced over `I2C1` (custom register-level initialization and RGB/Clear channel readout)
- **Mechanical Design:** Full 3D assembly and gripper mechanism modeled in SolidWorks (`Solid/`)

## Repository Structure
- `STM/Tez11/` — STM32CubeIDE project and embedded C firmware (`Core/Src/main.c`)
- `Solid/` — SolidWorks part (`.SLDPRT`) and assembly (`.SLDASM`) CAD files
- `Robot_Design.jpeg` — Mechanical design render
