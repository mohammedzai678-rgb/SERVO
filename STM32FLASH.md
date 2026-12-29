# STM32FLASH.md — Build & Flash Guide (NUCLEO-F446RE / NUCLEO-F401RE)

Self-contained STM32 HAL firmware in `Core/Src/main.c` featuring:
- **Base**: `D6` (`PB10`, `TIM2_CH3`) — `0°..170°` (`70°` Center)
- **Shoulder**: `D5` (`PB4`, `TIM3_CH1`) — `90°..150°` (`100°` Return)
- **Elbow**: `D9` (`PC7`, `TIM3_CH2`) — `120°..170°` (`130°` Return)
- **Claw / Jaw**: `D10` (`PB6`, `TIM4_CH1`) — full `500–2500 µs` torque 360° timed Open (`O`/`C1`/`JO`) & Close (`K`/`C0`/`JC`) + `180°` positional option (`JM1`)
- **IR Obstacle Avoidance + Buzzer**: `A0` (`PA0`), `A1` (`PA1`), `D7` (`PA8`)
- **Wear-Leveled Flash Power-Cut Recovery**: `FLASH_SECTOR_7` (`0x08060000`, saved at rest so UART streaming never stalls)
- **Dual UART (`115200 8N1`)**: `USART2` (`PA2`/`PA3` USB ST-LINK) + `USART1` (`D8`/`D2` ESP32 Wireless Bridge)

---

## 1. Fastest One-Command Build & Flash (PowerShell)

Plug in the Nucleo USB cable (`CN1` ST-LINK port) and run from `c:\Users\moham\Desktop\servo`:

### Build
```powershell
$gcc = "C:\ST\STM32CubeIDE_2.2.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.win32_1.0.100.202602081740\tools\bin"
$env:PATH = "$gcc;$env:PATH"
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
3. Wait ~2 seconds for `LD1` to finish blinking; the board restores its last saved pose without jumping and smoothly glides to the Return Position (`Base=70°, Shoulder=100°, Elbow=130°, Claw Closed`).
