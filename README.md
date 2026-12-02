# QDevice Microgate OptoJump Next

[![Technosport amU](https://img.shields.io/badge/Technosport-amU%20%7C%20ISM-002D62?style=flat-square)](https://github.com/Technosport)
[![QDevice](https://img.shields.io/badge/QTM-QDevice%200.10-009EE2?style=flat-square)](../../releases)
[![Windows](https://img.shields.io/badge/Windows-x64%20USB-26A699?style=flat-square)](#)

> **Qualisys Track Manager (QTM) integration plugin for Microgate OptoJump Next bars (1 or 2 bars in series, 96 LEDs/m, 1000 Hz native).**  
> *Developed at **Technosport / ISM** (UMR 7287 CNRS — Aix-Marseille Université) • [**Releases**](../../releases)*

Every USB protocol rule, LED pitch constant (`LedsStep = 10.42 mm` for `RES_96`), RLE decoding formula, and spatio-temporal running metric matches Microgate OptoJump Next (`OptojumpNext.exe`, `Microgate.UsbLibrary.dll`, `Microgate.Opto.API.Entities.dll`, and User Manual v1.13).

---

## 🚀 Getting Started

1. Close **Qualisys Track Manager (QTM)**.
2. Download and run **`QDevice-Microgate-Optojump-Setup-v1.0.0.exe`** from **[Releases](../../releases)** (or copy `qdevice_optojump.dll` and `qdevice_optojump.png` into `C:\Program Files\Qualisys\Qualisys Track Manager\Input_Devices`).
3. Connect the **OptoJump Next** RX/TX USB bar(s) to the PC (no Microgate software needs to be open).
4. Open **QTM → Project Options → Input Devices → Add Device...** and enable **Microgate OptoJump Next**.
5. Go to **Generics → Microgate OptoJump Next**, click **Locate Devices**, configure your mode/speed (`Treadmill` or `Overground`), and click **OK**.

---

## 🛠️ Channels (`1000 Hz` native)

Spatial channels use **`mm`** (native QTM spatial unit) and follow `Metric (unit)` naming. Three channel profiles are available (`Full (Raw + Run + Diag)` — 34 ch, `Running Essentials` — 24 ch, `Raw Only` — 21 ch):

### Raw Optical & Sync Channels (`1000 Hz`)
| Channel | Unit | Description |
|---|---|---|
| **`Contact Active`** | `0 / 1` | Raw optical beam interruption state (`1` = at least 1 unmasked LED blocked) |
| **`Blocked Leds Count`** | `count` | Number of currently interrupted LEDs |
| **`First Blocked Led`** | `index` | First interrupted LED index (`0..191`, or `-1` when clear) |
| **`Last Blocked Led`** | `index` | Last interrupted LED index (`0..191`, or `-1` when clear) |
| **`Footprint Length`** | `mm` | Instantaneous footprint span `(Last - First + 1) × 10.42 mm` |
| **`Midpoint Pos`** | `mm` | Instantaneous footprint center `0.5 × (First + Last) × 10.42 mm` |
| **`Heel Pos`** / **`Toe Pos`** | `mm` | Direction-aware rear (heel) and front (toe) edge positions |
| **`Blocked Span Leds`** | `count` | Total span `Last - First + 1` in LEDs |
| **`Contact Area Leds`** | `count` | Sum of active interrupted LEDs |
| **`Led Mask B0` .. `B7`** | `24-bit int` | Lossless bitmask packing of all 192 LEDs (`24 bits/ch` for float32-exact offline reprocessing) |
| **`Sync Edge`** | `0 / 1` | Hardware trigger edge (`Jack Green NO` / `Jack Blue NC`) or USB software sync |
| **`Sync SubMs Offset Us`** | `µs` | Sub-millisecond trigger offset (`62.5 µs` ticks) |

### Running & Spatio-Temporal Metrics (`1000 Hz`, sample-and-hold per step)
| Channel | Unit | Description |
|---|---|---|
| **`Step Index`** | `count` | Sequential detected step counter (`1, 2, 3, ...`) |
| **`Step Contact Time`** | `ms` | Ground contact duration `T_c` |
| **`Step Flight Time`** | `ms` | Preceding flight duration `T_f` |
| **`Step Stride Time`** | `ms` | `T_c + T_f` (step cycle time) |
| **`Step Contact Phase`** | `ms` | Initial heel-strike sub-phase before full-foot contact |
| **`Step Foot Flat`** | `ms` | Full-foot support sub-phase |
| **`Step Propulsive Phase`** | `ms` | Terminal toe-off sub-phase |
| **`Step Length`** | `mm` | `Tip-to-Tip`, `Heel-to-Heel`, `Tip-to-Heel`, or `Heel-to-Tip` (belt-compensated in Treadmill mode) |
| **`Step Stride Length`** | `mm` | Distance between two consecutive ipsilateral footfalls (`StepLength[i] + StepLength[i-1]`) |
| **`Step Instant Pace`** | `km/h` | Instantaneous running speed (`StepLength / (T_c + T_f)`) |
| **`Step Cadence`** | `spm` | Instantaneous step cadence (`60000 / (T_c + T_f)`) |

---

## ⚙️ QTM Configuration Options

| Option | Default | Description (OptoJump Next Manual v1.13) |
|---|---|---|
| **`Mode`** | `Treadmill` | `Treadmill` (belt-compensated position) or `Overground` (p. 72) |
| **`Direction`** | `Opposite Side` | `Opposite Side` (running away from USB drum) or `Interface Side` (p. 72) |
| **`Step Length Calculation`** | `Tip-to-Tip` | `Tip-to-Tip`, `Heel-to-Heel`, `Tip-to-Heel`, `Heel-to-Tip` (p. 117) |
| **`Treadmill Speed Kmh`** | `10.00` | Treadmill belt speed in km/h (p. 72) |
| **`Min Contact Time Ms`** | `20` | Minimum valid contact time in ms (p. 72) |
| **`Min Flight Time Ms`** | `20` | Minimum valid flight time in ms (p. 72) |
| **`Max Flight Time Ms`** | `2000` | Maximum valid flight time in ms (p. 72) |
| **`Min Foot Length Cm`** | `0.00` | Minimum footprint length in cm (`0` = disabled, p. 117) |
| **`Filter GaitR In Leds`** | `0` | Require `> N` consecutive interrupted LEDs to enter contact (p. 156) |
| **`Filter GaitR Out Leds`** | `0` | End contact when `<= N` consecutive interrupted LEDs remain (p. 156) |
| **`Foot Flat Tol Leds`** | `1` | LED length tolerance for `Contact Phase` / `Foot Flat` / `Propulsive Phase` |
| **`Sync Mode`** | `USB Software` | `USB Software`, `Jack Green NO`, or `Jack Blue NC` (`62.5 µs` hardware trigger) |
| **`Channel Profile`** | `Full (Raw + Run + Diag)` | `Full (Raw + Run + Diag)` (34 ch), `Running Essentials` (24 ch), or `Raw Only` (21 ch) |
| **`Masked Led Ranges`** | `""` | Comma-separated dead/obstructed LED indices/ranges (e.g. `66-68, 142`) or **Auto-Mask Blocked LEDs** |
| **`Step Export Mode`** | `Auto (QTM Data Dir)` | `Auto (QTM Data Dir)` (saves `.tsv` directly in QTM's active `Data` folder), `Custom Dir`, or `Disabled` |
| **`Step Export Dir`** | `""` | Custom folder path when `Step Export Mode = Custom Dir` |

---

## 📊 Step-by-Step Export (Live & Offline)

### 1. Automatic Step Table in QTM
With `Step Export Mode = Auto (QTM Data Dir)` (default), at the end of every QTM capture (`Stop`) the plugin automatically writes:
```text
optojump_steps_<Serial>_YYYYMMDD_HHMMSS.tsv
```
into QTM's active `Measurement files` / `Data` folder (1 row = 1 detected step, with metadata header, timestamps, contact/flight/phase durations, and step/stride lengths in `mm`).

### 2. Offline Reprocessing of Any QTM `.tsv` Export
Drag and drop any QTM `.tsv` export onto `tools\Export_TSV_To_Steps.bat`, or run:
```powershell
.\build\Release\optojump_reprocess.exe "Measurement_a.tsv" --mode treadmill --speed 12.0 --step-mode tip2tip
```
Uses the exact same `RunningMetricsEngine` as `qdevice_optojump.dll` so live QTM and offline reprocessing match 1:1.

---

## ⚡ Hardware Trigger Sync (Qualisys BNC → OptoJump Jack)

The RX drum **Green (NO)** and **Blue (NC)** jacks expect a **dry contact** to Black (GND). Do **not** feed raw 5 V TTL directly into the jack: isolate the Qualisys BNC sync output with an optocoupler (e.g. PC817 + 330 Ω on BNC side) or an NPN open-collector transistor (2N2222 / BC547, 4.7 kΩ on base, collector to Green, emitter to Black/BNC GND). Set `Sync Mode = Jack Green NO` to capture triggers with **62.5 µs** sub-ms precision (`Sync Edge` + `Sync SubMs Offset Us`).

---

## 🔨 Building from Source

Requires **Visual Studio 2022 (MSVC x64)**, **CMake >= 3.20**, and the **Qualisys QDevice SDK** (`QDEVICE_SDK_DIR`):

```powershell
# Configure, build (plugin + tools + unit tests), and run ctest
.\build_windows.ps1

# Deploy qdevice_optojump.dll to QTM Input_Devices (prompts UAC)
.\deploy_qtm.ps1
```
