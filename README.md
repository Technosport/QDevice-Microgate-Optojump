# QDevice Microgate OptoJump Next

[![Technosport amU](https://img.shields.io/badge/Technosport-amU%20%7C%20ISM-002D62?style=flat-square)](https://github.com/Technosport)
[![QDevice](https://img.shields.io/badge/QTM-QDevice%200.10-009EE2?style=flat-square)](../../releases)
[![Windows](https://img.shields.io/badge/Windows-x64%20USB-26A699?style=flat-square)](#)

> **Qualisys Track Manager (QTM) integration plugin for Microgate OptoJump Next bars (96 LEDs/m, 1000 Hz native).**  
> *Developed at **Technosport / ISM** (UMR 7287 CNRS — Aix-Marseille Université) • [**Releases**](../../releases)*

Spatio-temporal metrics and filtering match the Microgate OptoJump Next specification (User Manual v1.13, `10.42 mm` LED pitch).

---

## 🚀 Getting Started

1. Close **Qualisys Track Manager (QTM)**.
2. Download and run **`QDevice-Microgate-Optojump-Setup-v1.0.1.exe`** from **[Releases](../../releases)**.
3. Connect the **OptoJump Next** USB bar(s) to the PC (no Microgate software needs to be open).
4. Open **QTM → Project Options → Input Devices → Add Device...** and enable **Microgate OptoJump Next**.
5. Go to **Generics → Microgate OptoJump Next**, click **Locate Devices**, configure your mode/speed (`Treadmill` or `Overground`), and click **OK**.

---

## 🛠️ Channels (`1000 Hz` native)

Three channel profiles are available: `Full (Raw + Run + Diag)` (34 ch), `Running Essentials` (24 ch), and `Raw Only` (21 ch).

### Raw Optical & Sync Channels
| Channel | Unit | Description |
|---|---|---|
| **`Contact Active`** | `0 / 1` | Optical beam interruption state (`1` = at least one unmasked LED blocked) |
| **`Blocked Leds Count`** | `count` | Number of currently interrupted LEDs |
| **`First Blocked Led`** | `index` | First interrupted LED index (`-1` when clear) |
| **`Last Blocked Led`** | `index` | Last interrupted LED index (`-1` when clear) |
| **`Footprint Length`** | `mm` | Instantaneous footprint span `(Last - First + 1) × 10.42 mm` |
| **`Midpoint Pos`** | `mm` | Instantaneous footprint center `0.5 × (First + Last) × 10.42 mm` |
| **`Heel Pos`** / **`Toe Pos`** | `mm` | Direction-aware rear (heel) and front (toe) edge positions |
| **`Blocked Span Leds`** | `count` | Total span `Last - First + 1` in LEDs |
| **`Contact Area Leds`** | `count` | Sum of active interrupted LEDs |
| **`Led Mask B0` .. `B7`** | `24-bit int` | Lossless LED bitmask packing for offline reprocessing |
| **`Sync Edge`** | `0 / 1` | Hardware trigger edge (`Jack Green NO` / `Jack Blue NC`) or USB software sync |
| **`Sync SubMs Offset Us`** | `µs` | Sub-millisecond trigger offset (`62.5 µs` ticks) |

### Running & Spatio-Temporal Metrics (sample-and-hold per step)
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

| Option | Default | Description |
|---|---|---|
| **`Mode`** | `Treadmill` | `Treadmill` (belt-compensated position) or `Overground` |
| **`Direction`** | `Opposite Side` | `Opposite Side` (running away from USB drum) or `Interface Side` |
| **`Step Length Calculation`** | `Tip-to-Tip` | `Tip-to-Tip`, `Heel-to-Heel`, `Tip-to-Heel`, `Heel-to-Tip` |
| **`Treadmill Speed Kmh`** | `10.00` | Treadmill belt speed in km/h |
| **`Min Contact Time Ms`** | `20` | Minimum valid contact time in ms |
| **`Min Flight Time Ms`** | `20` | Minimum valid flight time in ms |
| **`Max Flight Time Ms`** | `2000` | Maximum valid flight time in ms |
| **`Min Foot Length Cm`** | `0.00` | Minimum footprint length in cm (`0` = disabled) |
| **`Filter GaitR In Leds`** | `0` | Require `> N` consecutive interrupted LEDs to enter contact |
| **`Filter GaitR Out Leds`** | `0` | End contact when `<= N` consecutive interrupted LEDs remain |
| **`Foot Flat Tol Leds`** | `1` | LED length tolerance for `Contact Phase` / `Foot Flat` / `Propulsive Phase` |
| **`Reject IR Strobe Glitches`** | `true` | Rejects isolated 1–3 ms IR camera strobe saturation frames (`> 150` LEDs or `≥ 6` segments) via last-valid-sample hold while preserving raw `Raw Led Mask 0..5` |
| **`Sync Mode`** | `USB Software` | `USB Software`, `Jack Green NO`, or `Jack Blue NC` (`62.5 µs` hardware trigger) |
| **`Channel Profile`** | `Full (Raw + Run + Diag)` | `Full (Raw + Run + Diag)` (34 ch), `Running Essentials` (24 ch), or `Raw Only` (21 ch) |
| **`Masked Led Ranges`** | `""` | Dead/obstructed LED indices or ranges (e.g. `66-68, 142`) or **Auto-Mask Blocked LEDs** |
| **`Step Export Mode`** | `Auto (QTM Data Dir)` | `Auto (QTM Data Dir)` (saves `.tsv` in QTM's active `Data` folder), `Custom Dir`, or `Disabled` |
| **`Step Export Dir`** | `""` | Custom folder path when `Step Export Mode = Custom Dir` |

---

## 📊 Step-by-Step Export (Live & Offline)

### 1. Automatic Step Table in QTM
With `Step Export Mode = Auto (QTM Data Dir)` (default), at the end of every QTM capture (`Stop`) the plugin writes `optojump_steps_<Serial>_YYYYMMDD_HHMMSS.tsv` into QTM's active `Data` folder (one row per detected step).

### 2. Offline Reprocessing of Any QTM `.tsv` Export
Drag and drop any QTM `.tsv` export onto `tools\Export_TSV_To_Steps.bat`, or run:
```powershell
.\build\Release\optojump_reprocess.exe "Measurement.tsv" --mode treadmill --speed 12.0 --step-mode tip2tip
```
Uses the exact same step-detection engine as the live QTM plugin.

---

## ⚡ Hardware Trigger Sync (Qualisys BNC → OptoJump Jack)

The RX drum **Green (NO)** and **Blue (NC)** jacks expect a **dry contact** to Black (GND). Do **not** feed raw 5 V TTL directly into the jack: isolate the Qualisys BNC sync output with an optocoupler (e.g. PC817 + 330 Ω on BNC side) or an NPN open-collector transistor (2N2222 / BC547, 4.7 kΩ on base, collector to Green, emitter to Black/BNC GND). Set `Sync Mode = Jack Green NO` for **62.5 µs** sub-ms trigger alignment.

---

## 🔨 Building from Source

Requires **Visual Studio 2022 (MSVC x64)**, **CMake >= 3.20**, and the **Qualisys QDevice SDK** (`QDEVICE_SDK_DIR`):

```powershell
.\build_windows.ps1
.\deploy_qtm.ps1
```
