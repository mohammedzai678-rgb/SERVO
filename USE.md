# USE.md — Quick-Start & Operations Manual

Control all 4 robotic arm joints + Claw live over **USB** or **ESP32 Wireless Wi-Fi / Bluetooth**, and drive the arm **slowly and smoothly across all directions** from **Brain EEG CSVs, EDFs, images, text, PDFs, audio, or any file**.

---

## 1. Launch the Python Beast Dashboard

```powershell
cd c:\Users\moham\Desktop\servo
pip install -r dashboard\requirements.txt
python dashboard\app.py
```

- **Main Brain / File & Motor Console**: `http://127.0.0.1:5000/`
- **Directional & Interactive Drag Controller**: `http://127.0.0.1:5000/control`

---

## 2. Claw & Manual Arm Controls

- **Claw Open (`O` / `C1` / `JO`) & Claw Close (`K` / `C0` / `JC`)**:
  - Dedicated **◀▶ Claw Open (O)** and **▶◀ Claw Close (K)** buttons always force-drive the claw with full `500–2500 µs` torque (`480 ms` pulse, staggered automatically during multi-joint moves so 5V never sags).
  - Using a 180° positional servo on `D10` instead of a 360° continuous jaw? Switch **Claw Type** to **`180° Positional Servo (Hold)`** (`JM1`) in one click.
  - If a 360° jaw creeps slightly at rest, adjust **Claw Stop Trim** (`90` default, `-` / `+`).
- **Preset Poses**:
  - **Return Pose** (`Base=70°, Shoulder=100°, Elbow=130°, Claw Close`)
  - **Home (`X`)** (`Base=70°, Shoulder=150°, Elbow=170°, Claw Close`)
  - **Arm Up (`W`)** (`Shoulder=90°, Elbow=120°, Claw Close`)
  - **Arm Down (`S`)** (`Shoulder=150°, Elbow=170°, Claw Open`)
  - **STOP / E-STOP (`!`)** (freezes all joints in place immediately)

---

## 3. Slow, Full-Direction Brain Signal & Any-File Playback

Drop **any file** (Brain EEG CSV/TSV/OpenBCI, EDF/BDF, Excel, JSON, NumPy, MATLAB, PNG/JPG, TXT/PDF/DOCX, WAV audio, or binary) onto the dropzone:

1. **Full Multi-Directional Motion**:
   - Features (`alpha`, `beta`, `theta`, `focus`, `envelope`, `raw`, etc.) are zero-phase smoothed *before* percentile normalization so the smoothed curves span **100% of every joint's working travel**:
     - **Base (`D6`)**: `5°` (Right) ↔ `70°` (Center) ↔ `165°` (Left)
     - **Shoulder (`D5`)**: `90°` (Up) ↔ `150°` (Down)
     - **Elbow (`D9`)**: `120°` (Up) ↔ `170°` (Straight / Down)
     - **Claw (`D10`)**: Debounced Open (`135°`) ↔ Close (`45°`)
2. **Slow, Unhurried Waypoint Pacing (Zero Data-Flooding Confusion)**:
   - Defaults to **`Brain/File Speed = 30%` (`V30`, ~15 °/s arm / ~30 °/s base)** and **`0.5x` timeline speed**.
   - Sends **one target at a time** and waits until the physical servo finishes gliding + settles (`0.65 s` pause) before sending the next brain-signal target — so the arm never gets flooded or reverses mid-swing.

---

## 4. Serial / Wireless Protocol (`115200 8N1` or ESP32 TCP `9000`)

Works in both interactive serial terminals (single keys) and line-based tools:

| Command | Description |
| :--- | :--- |
| `A` / `D` / `C` | Base Left (`170°`) / Base Right (`0°`) / Base Center (`70°`) |
| `W` / `S` | Arm Up (`S=90°, E=120°, Claw Close`) / Arm Down (`S=150°, E=170°, Claw Open`) |
| `O` / `K` *(or `C1` / `C0`, `JO` / `JC`)* | Force **Claw Open** / Force **Claw Close** |
| `X` / `R` | Home (`70°, 150°, 170°`) / Return Pose (`70°, 100°, 130°`) |
| `+` / `-` | Nudge Elbow `+5°` / `-5°` |
| `B<0-170>` / `U<80-160>` / `E<95-175>` / `G<0-180>` | Smooth target angle for Base / Shoulder / Elbow / Claw |
| `P<b>,<s>,<e>,<j>` | Atomic 4-axis pose target |
| `V<10-250>` | Movement speed percentage (`30` = slow brain mode, `100` = normal) |
| `JM0` / `JM1` / `N<75-110>` | `360°` timed claw (default) / `180°` hold claw / 360° stop trim (`90`) |
| `D1` / `D0` | Start / stop Pick-and-Place Demo (also toggled by Nucleo `B1` button) |
| `I1` / `I0` | Enable / disable IR obstacle avoidance (`A0` / `A1`) |
| `!` or `STOP` | Instant freeze all joints & stop claw |
| `?` | Query live angles → `P<base>,<shoulder>,<elbow>,<claw>\r\nOK\r\n` |
