# CONNECTIONS.md — Complete Hardware Wiring Guide

Hardware connections for the **4-Servo Robotic Arm + IR Obstacle Avoidance + Buzzer + Flash Power-Cut Recovery** on **NUCLEO-F446RE / NUCLEO-F401RE (MB1136)**.

---

## 1. Servo, Sensor, Buzzer & UART Pin Mapping

| Component / Joint | Nucleo Board Pin | STM32 Pin | Timer / Peripheral | Physical Working Range | Signal Wire |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Base** *(Left / Right)* | **`D6`** | **`PB10`** | **`TIM2_CH3`** (`AF1`) | `0°` (Right) · `70°` (Center) · `170°` (Left) | Servo Orange → **`D6`** |
| **Shoulder** *(Up / Down)* | **`D5`** | **`PB4`** | **`TIM3_CH1`** (`AF2`) | `90°` (Up) · `100°` (Return) · `150°` (Down) | Servo Orange → **`D5`** |
| **Elbow** *(Up / Straight)* | **`D9`** | **`PC7`** | **`TIM3_CH2`** (`AF2`) | `120°` (Up) · `130°` (Return) · `170°` (Straight) | Servo Orange → **`D9`** |
| **Claw / Jaw** *(Open / Close)* | **`D10`** | **`PB6`** | **`TIM4_CH1`** (`AF2`) | 360° Timed (`135` Open / `45` Close / `90` Stop) *(or 180° Hold via `JM1`)* | Servo Orange → **`D10`** |
| **IR Sensor Left** | **`A0`** | **`PA0`** | `GPIO Input` (`GPIO_PULLUP`) | Active-LOW (`0 V` = obstacle detected) | IR `OUT` → **`A0`** |
| **IR Sensor Right** | **`A1`** | **`PA1`** | `GPIO Input` (`GPIO_PULLUP`) | Active-LOW (`0 V` = obstacle detected) | IR `OUT` → **`A1`** |
| **Buzzer** | **`D7`** | **`PA8`** | `GPIO Output` | Beeps (`150 ms` on/off) while obstacle detected | Buzzer `+` → **`D7`** |
| **USB UART** | *(ST-LINK VCP)* | **`PA2` / `PA3`** | **`USART2`** (`115200 8N1`) | Onboard USB Virtual COM Port | Routed onboard |
| **ESP32 Wireless UART** | **`D8` / `D2`** | **`PA9` / `PA10`** | **`USART1`** (`115200 8N1`) | `D8` (`PA9` TX) ↔ ESP32 `GPIO16` (`RX2`), `D2` (`PA10` RX) ↔ ESP32 `GPIO17` (`TX2`) | Cross TX ↔ RX + common `GND` |

---

## 2. Power Wiring

- **Servo Red (`+V`)**: Connect to an external **5 V 2 A** supply (recommended for simultaneous multi-servo moves) **or** Nucleo `5V` (`CN6 pin 5`) when running in **1-by-1 Slow Safe Mode** in the dashboard.
- **Servo Brown (`GND`)**: Connect to supply `GND` **and** a Nucleo `GND` pin (`CN6 pin 6` or `7`) so PWM signals share a common ground reference.
- Add a **470 µF electrolytic capacitor** across `+5V` and `GND` near the servo headers to smooth current transients.
- **IR Sensors (`A0`, `A1`)**: Internal pull-ups (`GPIO_PULLUP`) are enabled on `PA0` and `PA1`, so the arm runs cleanly even when IR sensors are unplugged without false obstacle lockups.

---

## 3. ESP32 Wireless Bridge Connections (`USART1`)

| ESP32 Pin | Direction | Nucleo Board Pin | STM32 Pin / Function |
| :--- | :---: | :--- | :--- |
| **`GPIO17` (`TX2`)** | `───►` | **`D2`** | `PA10` (`USART1_RX`, `115200 8N1`) |
| **`GPIO16` (`RX2`)** | `◄───` | **`D8`** | `PA9` (`USART1_TX`, `115200 8N1`) |
| **`GND`** | `────` | **`GND`** | Common ground |
