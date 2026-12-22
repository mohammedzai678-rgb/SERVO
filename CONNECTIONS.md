# CONNECTIONS.md — Complete Hardware Wiring Guide (Direct STM32 5V Safe Mode)

Hardware connections for the **SG90 Robotic Arm** on **NUCLEO-F446RE / NUCLEO-F401RE (MB1136)** powered **directly from the STM32 Nucleo `5V` pin**, with strict **one-motor-at-a-time motion** and **non-extreme safe angle limits**.

---

## 1. Servo & UART Pin Mapping

| Joint / Signal | Nucleo Board Pin | STM32 Pin | Timer / Peripheral | Safe Angle Range | SG90 Orange (Signal) | SG90 Red (+V) | SG90 Brown (GND) |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Base** | **`D12`** | **`PA6`** | **`TIM3_CH1`** | `30° – 150°` *(Home `90°`)* | Nucleo **`D12`** | Nucleo **`5V`** | Nucleo **`GND`** |
| **Shoulder** | **`D11`** | **`PA7`** | **`TIM3_CH2`** | `35° – 145°` *(Home `90°`)* | Nucleo **`D11`** | Nucleo **`5V`** | Nucleo **`GND`** |
| **Elbow** | **`D10`** | **`PB6`** | **`TIM4_CH1`** | `35° – 145°` *(Home `90°`)* | Nucleo **`D10`** | Nucleo **`5V`** | Nucleo **`GND`** |
| **Claw** | **`D6`** | **`PB10`** | **`TIM2_CH3`** | `45° – 125°` *(Open `125°`)* | Nucleo **`D6`** | Nucleo **`5V`** | Nucleo **`GND`** |
| **UART TX** | *(ST-LINK VCP)* | **`PA2`** | **`USART2_TX`** | `115200 8N1` | Routed onboard to USB | — | — |
| **UART RX** | *(ST-LINK VCP)* | **`PA3`** | **`USART2_RX`** | `115200 8N1` | Routed onboard to USB | — | — |

---

## 2. Direct STM32 `5V` Power Wiring (Why It Works Safely Now)

Yes — powering SG90 servos from the Nucleo **`5V` (`CN6 pin 5`)** and **`GND` (`CN6 pin 6` or `7`)** pins via breadboard rails **works reliably** because three hardware-safe protections are built into the firmware and dashboard:

1. **Strict One-Motor-At-A-Time Motion (`SERVO_SINGLE_MOTOR_AT_A_TIME = 1`)**:
   - One moving SG90 draws only **~150–250 mA**, while idle servos draw **~10 mA** each — keeping total current comfortably under the **500 mA USB `5V` budget**.
   - Single-joint commands preempt other joints immediately; multi-joint commands (`H`, `A...`, Pick-and-Place Demo, and Brain/CSV/File playback) step **one motor after another** with zero overlap.
2. **Non-Extreme Safe Angle Clamping**:
   - Every joint is clamped well away from `0°` and `180°` mechanical hard stops (`30°–150°` Base, `35°–145°` Shoulder/Elbow, `45°–125°` Claw), preventing the ~700 mA stall spikes that trip USB over-current protection.
3. **450 ms Staggered PWM Startup (`SERVO_STARTUP_STAGGER_MS = 450`)**:
   - On reset, PWM channels switch on one by one (`0 ms`, `450 ms`, `900 ms`, `1350 ms`) so startup current spikes never stack up.

```text
  STM32 Nucleo CN6 Power Header
   5V  o----+--------+--------+--------+--------+---- (Optional 470 uF capacitor
            |        |        |        |        |      across breadboard +5V/GND
           Red      Red      Red      Red      [+]     helps smooth USB voltage)
          [Base]  [Shldr]  [Elbow]  [Claw]    470uF
           Brn      Brn      Brn      Brn      [-]
            |        |        |        |        |
   GND o----+--------+--------+--------+--------+
```

> **Tip**: Plug the Nucleo USB cable directly into a laptop/PC USB 3.0 port (or powered USB hub), and avoid physically forcing or blocking a moving arm joint by hand. If you later upgrade to an external **5 V 2 A** supply for simultaneous 4-motor movement, simply set `SERVO_SINGLE_MOTOR_AT_A_TIME` to `0` in `Core/Inc/servo.h` and uncheck **1-Motor 5V Safe** in the dashboard.

---

## 3. Optional ESP32 Wireless Bridge Connections (`USART1`)

Both STM32 and ESP32 use **3.3 V logic** (direct wire, cross TX ↔ RX, zero conflict with `D12`, `D11`, `D10`, `D6`, or `PA2`/`PA3`):

| ESP32 Pin | Direction | Nucleo Board Pin | STM32 Pin / Function |
| :--- | :---: | :--- | :--- |
| **`GPIO17` (`TX2`)** | `───►` | **`D2`** | `PA10` (`USART1_RX`, `115200 8N1`) |
| **`GPIO16` (`RX2`)** | `◄───` | **`D8`** | `PA9` (`USART1_TX`, `115200 8N1`) |
| **`GND`** | `────` | **`GND`** | Common ground *(power ESP32 from its own USB cable when servos use Nucleo 5V)* |

---

## 4. Onboard Nucleo Controls

| Control | STM32 Pin | Function |
| :--- | :--- | :--- |
| **Blue Button (`B1`)** | `PC13` | Starts / stops the sequential 1-motor-at-a-time **Pick-and-Place Demo** |
| **Black Button (`NRST`)** | `NRST` | Resets MCU (staggers PWM turn-on and homes one motor at a time) |
