# NEURO-ARM // 4-DOF STM32 + ESP32 Wireless Robotic Arm & Slow Brain-Signal Dashboard

Integrated **STM32F4xxRE HAL firmware (`Core/Src/main.c`)**, **ESP32 Wi-Fi/Bluetooth wireless bridge**, and **Python Beast Dashboard** with:
- **Pin Mapping**: Base `D6` (`PB10`), Shoulder `D5` (`PB4`), Elbow `D9` (`PC7`), Claw/Jaw `D10` (`PB6`), IR Obstacle Sensors `A0`/`A1` (`PA0`/`PA1`), Buzzer `D7` (`PA8`), Flash Power-Cut Recovery (`Sector 7`), USB `USART2` (`PA2`/`PA3`), and ESP32 Wireless `USART1` (`D8`/`D2`).
- **Reliable Claw Open & Close**: Full `500–2500 µs` torque drive (`O`/`C1`/`JO` Open, `K`/`C0`/`JC` Close), anti-sag stagger, Stop Trim (`90`), and `360° Timed` / `180° Hold` mode switch.
- **Slow, Full-Direction Brain Signal & Universal File Engine**: Smooth-first normalization + wait-until-reached slow waypoint pacing (`V30`, `0.5x`) drives Base Left/Center/Right, Shoulder Up/Down, Elbow Up/Straight, and Claw Open/Close without serial data flooding.

## Quick Links

- **[CONNECTIONS.md](CONNECTIONS.md)** — Complete pinout for Servos (`D6`, `D5`, `D9`, `D10`), IR Sensors (`A0`, `A1`), Buzzer (`D7`), power, and ESP32 UART (`D8`, `D2`).
- **[STM32FLASH.md](STM32FLASH.md)** — 1-command build & flash instructions (`build/servo_arm.elf` & `build/servo_arm.bin` included).
- **[ESP 32 SETUP.md](ESP%2032%20SETUP.md)** — Wireless Wi-Fi (`192.168.4.1:9000`) & Bluetooth (`SERVO-ARM-BT`) setup.
- **[USE.md](USE.md)** — Launch the dashboard, control every joint & claw, and upload Brain EEG CSVs or any file.

## 30-Second Start

```powershell
pip install -r dashboard\requirements.txt
python dashboard\app.py
```
