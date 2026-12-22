# STM32FLASH.md — Build & Flash Guide (NUCLEO-F446RE / NUCLEO-F401RE)

The firmware in `Core/` is pre-configured for **direct STM32 `5V` power** (one-motor-at-a-time motion + non-extreme safe angle limits) on:
- **Base**: `D12` (`PA6`, `TIM3_CH1`)
- **Shoulder**: `D11` (`PA7`, `TIM3_CH2`)
- **Elbow**: `D10` (`PB6`, `TIM4_CH1`)
- **Claw**: `D6` (`PB10`, `TIM2_CH3`)
- **UART**: `PA2` TX / `PA3` RX (`USART2`, `115200 8N1`) + optional ESP32 `D8`/`D2` (`USART1`)

---

## 1. Fastest One-Command Build & Flash (PowerShell)

Plug in the Nucleo USB cable (`CN1` ST-LINK port) and run from `c:\Users\moham\Desktop\servo`:

### Build
```powershell
& "C:\ST\STM32CubeIDE_2.2.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.make.win32_2.2.200.202604021615\tools\bin\make.exe" -j8
```

### Flash & Reset
```powershell
& "C:\ST\STM32CubeIDE_2.2.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32_2.2.500.202603051304\tools\bin\STM32_Programmer_CLI.exe" -c port=SWD mode=UR -w "build\servo_arm.elf" -v -rst
```

---

## 2. Drag-and-Drop Flash (No CLI Needed)

1. Open File Explorer and locate the **`NODE_F446RE`** (or `NODE_F401RE`) USB drive.
2. Drag **`build\servo_arm.bin`** onto the drive.
3. Wait ~2 seconds for `LD1` to finish flashing; the board resets, enables PWM one motor every `450 ms`, and homes sequentially (`90°, 90°, 90°, 125°`).

---

## 3. STM32CubeMX / STM32CubeIDE Settings Reference

If configuring a `.ioc` in CubeMX:
- **TIM3** (`Internal Clock`, `ARR = 19999`, `Pulse = 1500`):
  - `Channel1` → **PWM Generation CH1** on **`PA6` (`D12`)** *(Base)*
  - `Channel2` → **PWM Generation CH2** on **`PA7` (`D11`)** *(Shoulder)*
- **TIM4** (`Internal Clock`, `ARR = 19999`, `Pulse = 1500`):
  - `Channel1` → **PWM Generation CH1** on **`PB6` (`D10`)** *(Elbow)*
- **TIM2** (`Internal Clock`, `ARR = 19999`, `Pulse = 1500`):
  - `Channel3` → **PWM Generation CH3** on **`PB10` (`D6`)** *(Claw)*
- **USART2** (`Asynchronous`, `115200 8N1`, `PA2` TX / `PA3` RX):
  - **NVIC**: `USART2 global interrupt` → **Enabled**
- **USART1** *(optional ESP32 bridge, `115200 8N1`, `PA9` TX / `PA10` RX)*:
  - **NVIC**: `USART1 global interrupt` → **Enabled**

---

## 4. Key Safety Knobs in `Core/Inc/servo.h`

```c
/* Non-extreme safe mechanical limits (prevents stall current on STM32 5V) */
#define SERVO_BASE_MIN_DEG      30.0f
#define SERVO_BASE_MAX_DEG      150.0f
#define SERVO_SHOULDER_MIN_DEG  35.0f
#define SERVO_SHOULDER_MAX_DEG  145.0f
#define SERVO_ELBOW_MIN_DEG     35.0f
#define SERVO_ELBOW_MAX_DEG     145.0f
#define SERVO_CLAW_CLOSED_DEG   45.0f
#define SERVO_CLAW_OPEN_DEG     125.0f

/* 1 = Strictly move ONLY ONE motor at a time (default for STM32 5V power) */
#define SERVO_SINGLE_MOTOR_AT_A_TIME 1
```
