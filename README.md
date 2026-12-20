# Ryobi 40V BMS Hardware Notes (`OP40605` V1.4)

Hardware reverse-engineering documentation for the **Ryobi 40V `OP40605`** battery management system (PCB rev **V1.4**, TTI P/N `281337002-01`), based on the **NXP `LPC824M201JHI33`** microcontroller and **TI `BQ7693003`** 10-series analog front-end (AFE).

> **Documentation only — no proprietary firmware or binaries are hosted in this repository.** All measurements, pinouts, and circuit traces below were verified directly on bench hardware in preparation for clean-room open-source firmware.

---

## Hardware Overview

| Component | Part / Verified Details |
| --- | --- |
| **Target PCB** | Ryobi 40V `OP40605`, PCB rev `V1.4` (TTI P/N `281337002-01`) |
| **MCU (`U1`)** | NXP `LPC824M201JHI33` (HVQFN33, Part ID `0x8241`, Bootloader `13.1`) |
| **Donor MCU Compatibility** | The Ryobi `OP40601` BMS uses the same `LPC824` controller and can serve as a direct donor MCU |
| **AFE (`U6`)** | TI `BQ7693003` (30-TSSOP, 10S cell monitor / protector, I2C address `0x08`) |
| **3.3 V Regulator (`U4`)** | `HT7533` LDO (SOT-89); middle pin (`VIN` / tab) measures `~11.6–11.85 V` and stays powered during MCU `RESET` |
| **Discharge MOSFETs** | `Q14–Q16`, driven from `TP21` (`~9.8–10 V` when ON) through `33 Ω` gate resistors (`R60–R62`) |
| **Charge Gate Path** | `BQ76930` Pin 2 (`CHG`) → `TP19` → `Q11` → `D11` |

---

## Verified `LPC824M201JHI33` (HVQFN33) Pinout

| Physical Pin | Signal | Board Function | Verified Notes |
| --- | --- | --- | --- |
| **Pin 2** | `PIO0_12` | `ISP` (active LOW) | Pull LOW during reset/power-up to enter UART ISP bootloader |
| **Pin 3** | `PIO0_5` | `RESET` (active LOW) | Exposed on `SWD2` pin 3 |
| **Pin 4** | `PIO0_4` | `U0_TXD` | Exposed on `SWD2` TX (`115200` baud ISP / telemetry) |
| **Pin 6** | `PIO0_3` | `SWCLK` | Exposed on `SWD2` header |
| **Pin 7** | `PIO0_2` | `SWDIO` | Exposed on `SWD2` header |
| **Pin 15** | `PIO0_15` | **`Q12` `DSG`-kill clamp gate** | **HIGH (`3.3 V`) clamps `BQ76930` Pin 1 (`DSG`) hard to `0 V`; LOW (`0 V`) releases `DSG`** |
| **Pin 19 / 20 / 33** | `VDD` / `VREFN` / `VSS` | Power & Ground | `3.3 V` supply, analog reference ground, and thermal pad ground |
| **Pin 24** | `PIO0_0` | `U0_RXD` | Exposed on `SWD2` RX (`115200` baud ISP) |
| **Pin 25** | `PIO0_14` | `ADC2` (`RT1` NTC) | On-board MOSFET / connector-side NTC (`~24–25 °C` ambient) |
| **Pin 26** | `PIO0_23` | `ADC3` (`RT3` NTC) | Pack-bottom cell glass-bead NTC via `R18` |
| **LEDs** | `PIO0_22`, `21`, `20`, `7` | Fuel-gauge LEDs 1–4 | Active LOW |
| **Sense Inputs** | `PIO0_25`, `PIO0_8`, `PIO0_1` | Load / Charger / Interlock | Terminal & state-machine sense inputs |

---

## Key Hardware Findings

### 1. Real Thermistors Are on the `LPC824` ADC, Not the `BQ76930`

On `OP40605` V1.4, the `BQ76930` `TS1` and `TS2` thermistor inputs are populated with **fixed `10.0 kΩ` resistors** (marked `01C`), so they report a constant `~25–26 °C` regardless of actual pack temperature.

Actual temperature sensing is wired to the `LPC824` ADC:
- **`RT3` (cell temperature):** glass-bead NTC mounted in a heat-transfer pad at the bottom center of the 10S cell stack, wired through `R18` to **`LPC824` Pin 26 (`PIO0_23` / `ADC3`)**.
- **`RT1` (MOSFET / connector temperature):** on-board NTC near the discharge MOSFETs and pack terminals, wired to **`LPC824` Pin 25 (`PIO0_14` / `ADC2`)**.

Any open firmware targeting `OP40605` V1.4 must read `ADC3` and `ADC2` for charge/discharge thermal protection rather than relying on `BQ76930` `TS1`/`TS2` registers.

---

### 2. Independent `Q12` Discharge-Clamp Interlock (`PIO0_15`)

Even when `BQ76930` `SYS_STAT` (`0x00`) is `0x00` (zero faults) and `SYS_CTRL2` (`0x05`) has `DSG_ON` set (`0x43`), `BQ76930` Pin 1 (`DSG`) and `TP21` will read `0.00 V` if `Q12` is turned on.

Verified discharge gate-drive chain:

```text
BQ76930 Pin 1 (DSG)
   │  (0 Ω direct)
   ├──► Q12 Drain (Source = GND, Gate = LPC824 Pin 15 / PIO0_15)
   │      • PIO0_15 = HIGH (3.3 V) → Q12 ON  → DSG clamped hard to 0.00 V
   │      • PIO0_15 = LOW  (0.0 V) → Q12 OFF → DSG drives gate stage
   │
   └──► Q13 / R51 (2.2 kΩ) / R52 (13.3 kΩ) / R49 (100 kΩ) / C34
          │
          ▼
        Q10 Pull-up (fed from U4 HT7533 VIN ~11.85 V via D9 / C29)
          │
          ▼
        TP21 (~9.8–10 V when ON; D12 Zener clamp to GND)
          │
          ▼
        R60–R62 (33 Ω) ──► Q14–Q16 Discharge MOSFET Gates
```

**Fail-safe property:** Because `LPC824` GPIO pins default to inputs with weak internal pull-ups on hardware reset, holding the MCU in reset or experiencing an MCU crash naturally pulls `PIO0_15` HIGH, turning `Q12` ON and clamping discharge OFF independently of the `BQ76930`. Open firmware should explicitly drive `PIO0_15 = 1` in all fault/off/sleep states and drive `PIO0_15 = 0` only when discharge is intentionally enabled.

---

### 3. Bench Testing & Programming Notes

- **Simulated 10S cell stack:** A `10 × 220 Ω` resistor ladder across the cell-sense taps powered from a `32 V` bench supply (`100–200 mA` current limit) produces `3.186–3.219 V` per cell (`32.00 V` total) with zero `BQ76930` UV/OV faults, allowing safe gate-drive and I2C bring-up off the live lithium pack.
- **UART ISP flashing:** Pull `LPC824` Pin 2 (`PIO0_12` / `ISP`) LOW during reset and communicate over `SWD2` `TX`/`RX`/`GND` at `115200` baud with a `3.3 V` TTL USB-UART adapter (leaving the adapter's `3.3 V` rail disconnected when powering the board from an external `3.25 V` supply or the pack).
- **Keeping SWD enabled:** Leaving `SWCLK` (`PIO0_3`) and `SWDIO` (`PIO0_2`) enabled in `SWM PINENABLE0` with CRP unlocked (`0xFFFFFFFF`) incurs zero CPU overhead and effectively zero standby battery drain while `SWD2` is open-circuit.

---

## Planned Clean-Room Open Firmware Goals

- **Thermal safety:** Enforce charge and discharge cutoffs using real `RT3` (`ADC3`) and `RT1` (`ADC2`) readings.
- **Dual-layer discharge safety:** Control `BQ76930` `DSG_ON` / `CHG_ON` over I2C and drive `PIO0_15` (`Q12` clamp) HIGH on every fault, off, and sleep transition.
- **Aggressive passive cell balancing:** Drive `BQ76930` `CELLBAL1`/`CELLBAL2` with non-adjacent odd/even time-slicing earlier during charging (e.g., `>3.85 V` when cell spread exceeds `15–20 mV`) and during a bounded post-charge rest window (above a safe floor such as `3.95 V`, gated on normal `RT3`/`RT1` temperatures) while never bleeding during discharge load.
- **2-pin tool compatibility:** Retain stock high-impedance `P+`/`P-` auto-wake behavior for power-only (2-pin) Ryobi 40V tools, with an optional button-wake build variant.
- **Safe button-hold fault reset:** Support a deliberate long press (e.g., 5–10 s hold) on the fuel-gauge button to clear latched faults only after live verification passes on all 10 cell voltages, cell balance, both thermistors (`RT3`/`RT1`), and `BQ76930` `SYS_STAT`.
- **Current-sense calibration:** Verify and calibrate `BQ76930` coulomb-counter / shunt scaling under real inverter load.
- **Developer-friendly debug:** Keep SWD enabled and CRP unlocked.

---

## Safety Disclaimer

Lithium-ion 10S (`40 V` nominal / `42 V` max) battery packs can deliver lethal short-circuit currents and cause fire if mishandled. All hardware documentation here is provided strictly for educational and research purposes; verify every measurement on your own board revision before reconnecting live cells.
