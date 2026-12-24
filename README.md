# Ryobi 40V Open BMS Firmware (`OP40605` V1.4)

Clean-room, source-available bare-metal C11 firmware (**v0.8**) for the **Ryobi 40V `OP40605`** battery management system (PCB rev **V1.4**, TTI P/N `281337002-01`), built for the **NXP `LPC824M201JHI33`** microcontroller and **TI `BQ7693003`** 10S analog front-end (AFE).

The firmware was written from scratch using the NXP `LPC82x` User Manual (UM10800), the TI `BQ76930` datasheet, and hardware measurements taken on the bench. The repository contains no proprietary firmware or binaries.

**v0.8 status (current release):** built (`13,484 bytes`, 14 sectors `0..13`, SHA-256 `9fed10adf38dcf0fb64f05e475d26b4793bd74f284262f219201a4948e09269f`, `CRP = 0xFFFFFFFF`, `31/31` unit tests passing, `0` warnings). A full erase/flash/verify/auto-boot was verified live on a real `OP40605` V1.4 10S pack with `scripts/isp_flash.py` (`14/14` sectors, `0` byte differences). v0.8 adds two changes:

- **`CC_EN` self-heal:** the `BQ76930` continuous coulomb counter is reliably re-enabled after every Power-Down wake, and the main loop re-enables it if `SYS_CTRL2` is ever read back with `CC_EN = 0` (see [Low-power Power-Down sleep](#low-power-power-down-sleep)).
- **Triple-press travel/storage sleep:** three short presses of the fuel-gauge button turn `CHG` and `DSG` off (`0 V` at the blades) and put the pack to sleep, so a connected tool or inverter cannot draw standby current (see [Triple-press travel/storage sleep](#triple-press-travelstorage-sleep-v08)).

**v0.8 live verification (2026-12-24):** after flashing, live telemetry showed `SYS_CTRL2 = 0x43` (`CC_EN = 1`, `CHG = 1`, `DSG = 1`), current updating, and idle balancing active. A triple-press entered travel sleep: the 4-LED confirmation, `CHG = 0`, `DSG = 0`, `Q12 = 1`, `BAL = 000`, then `# SLEEP`. On the `30 s` `# WAKE WKT` check, `SYS_CTRL2` came back as `0x40` (`CC_EN = 1`, `CHG = 0`, `DSG = 0`) and the pack went straight back to `# SLEEP`; a single button press then woke `DSG`/`CHG` normally. With the pack on a Ryobi 40V inverter charging an iPhone, telemetry read `0.36 A` at `39.8 V` (`~14.3 W`); with the inverter switched off, the reading fell to `±8 mA`, the `±1 LSB` noise floor of the coulomb counter (`1 LSB = 8.44 mA` on the `1 mΩ` shunt).

**Real-tool testing (v0.7):** verified. The `OP40605` V1.4 pack running v0.7 (the base for v0.8) was tested on all of Jeffery Hogan's Ryobi 40V tools, including the high-draw lawnmower, trimmer and blower, and worked on every one. This records a functional pass only: no current, inrush or temperature measurements were logged during the tool test, so current-sense calibration under load and MOSFET thermal behavior under high-draw loads are not claimed as measured.

---

## Safety Warning

- A 10S Li-ion pack (`40 V` nominal, `42 V` max) stores a lot of energy and can deliver very high short-circuit currents. A short can weld tools, burn wires, and start a fire.
- The `HT7533` 3.3 V regulator (`U4`) is **not short-circuit protected**. Its input (middle pin/tab) sits at about `11.6–11.85 V` and stays powered while the MCU is held in reset.
- **Never connect the USB-UART adapter's `3.3 V` (or `5 V`) pin to the board.** Wire only `TXD`, `RXD` and `GND`. The adapters used here are 3.3 V TTL only, not RS-232.
- Keep probes and jumper wires from touching the pack `+` terminal or cell tabs. Use insulated clips, and disconnect the pack or isolate the board carefully when reworking it.
- This firmware controls safety-critical charge and discharge paths. Use it at your own risk and verify behavior on your own board before relying on it.

---

## Verified Hardware (`OP40605` V1.4)

| Component | Part / Verified Details |
| --- | --- |
| **Target PCB** | Ryobi 40V `OP40605`, PCB rev `V1.4` (TTI P/N `281337002-01`) |
| **MCU (`U1`)** | NXP `LPC824M201JHI33` (HVQFN33, 32 KB flash, 8 KB SRAM, Part ID `0x8241` / `33345`) |
| **Donor MCU** | The Ryobi `OP40601` BMS uses the same `LPC824` and can serve as a donor MCU |
| **AFE (`U6`)** | TI `BQ7693003` (30-TSSOP, 10S, I2C address `0x08`, CRC-8 enabled) |
| **Current shunt (`RS1`)** | Marked `R001 3%` = `1.0 mΩ` (`1000 µΩ`) |
| **3.3 V regulator (`U4`)** | `HT7533` LDO (SOT-89), **not short-circuit protected**; `VIN` ≈ `11.6–11.85 V` |
| **Discharge MOSFETs** | `Q14–Q16`, driven from `TP21` (`~9.8–10 V` when ON) through `33 Ω` gate resistors (`R60–R62`) |
| **DSG-kill clamp** | `Q12` clamps `BQ76930` Pin 1 (`DSG`) to `0 V` when `PIO0_15` is HIGH |

### `LPC824M201JHI33` (HVQFN33) Pinout

Physical layout: HVQFN33 has 8 pins per side, numbered counterclockwise from the Pin 1 index dot (top view): Side 1 = Pins 1–8, Side 2 = Pins 9–16, Side 3 = Pins 17–24, Side 4 = Pins 25–32. Pin 33 is the center exposed thermal pad (`VSS`). Pin numbers below are from NXP LPC82x Product Data Sheet Rev. 1.5, Fig. 5 and Table 3, and match the 16 `U1` pins verified by continuity on `OP40605` V1.4.

| `U1` Pin | `LPC824` Signal | Direction / Role | `OP40605` V1.4 Function & Notes |
| --- | --- | --- | --- |
| 1 | `PIO0_13` / `ADC_10` | Input | Fuel-gauge button, active LOW (external pull-up); wake source. A 5 s hold clears a latched fault when safe |
| 2 | `PIO0_12` | Input (`ISP`, active LOW) | Hold LOW during reset/power-up to enter the UART ISP bootloader |
| 3 | `RESET` / `PIO0_5` | Input (`RESETN`, active LOW) | Exposed on `SWD2` pin 3; kept enabled |
| 4 | `PIO0_4` / `ADC_11` / `TRSTN` | Output | `U0_TXD` (`SWD2` TX); 115200 baud telemetry and ISP |
| 5 | `PIO0_28` / `WKTCLKIN` | — | Unused by firmware (the WKT uses the internal 10 kHz low-power oscillator). Trace runs left off `U1` into the gap between `C13` and `R35` (`01C` = `10 kΩ`) |
| 6 | `SWCLK` / `PIO0_3` / `TCK` | Input | `SWCLK` (`SWD2`); kept enabled |
| 7 | `SWDIO` / `PIO0_2` / `TMS` | In/Out | `SWDIO` (`SWD2`); kept enabled |
| 8 | `PIO0_11` / `I2C0_SDA` | Open-drain In/Out | `I2C0_SDA` to `BQ76930` |
| 9 | `PIO0_10` / `I2C0_SCL` | Open-drain In/Out | `I2C0_SCL` to `BQ76930` |
| 10 | `PIO0_16` | Output | `BQ76930` `TS1` wake pulse: HIGH 60 ms at boot, then LOW |
| 11 | `PIO0_27` | — | Unused by firmware. Routes down past `TP24`/`R70`/`C40` with Pin 12 into a 3-trace back-side bus (see Pin 12) |
| 12 | `PIO0_26` | — | Unused by firmware. `TP28` on this pin connects to unpopulated `C6`. With Pin 11, routes down past `TP24`/`R70`/`C40` into a 3-trace back-side bus that ends along the auxiliary discrete transistor strip beside `RS1` (`R16`/`C2`/`Q3`/`TP2`, `Q26`/`Q27`, `R76`/`R77`/`Q25`, unpopulated `C5` and `D15`) |
| 13 | `PIO0_25` | Input | Load/tool sense, **active HIGH** (idles LOW on `OP40605` V1.4); wake source (`PININT2`, rising edge) |
| 14 | `PIO0_24` | Output | Power/enable output, driven HIGH at boot and held HIGH in sleep |
| 15 | `PIO0_15` | Output | `Q12` DSG-kill clamp gate: HIGH clamps `BQ76930` `DSG` to `0 V`; LOW releases |
| 16 | `PIO0_1` / `ACMP_I2` / `CLKIN` | Input | Tool / interlock sense, **active HIGH** (idles LOW on `OP40605` V1.4) |
| 17 | `PIO0_9` / `XTALOUT` | Output | Charger comms TX: single-wire pulse output to the charger, idle LOW; transmits only while a charger is present on `PIO0_8` |
| 18 | `PIO0_8` / `XTALIN` | Input | Charger presence, active LOW; wake source |
| 19 | `VDD` | Power | 3.3 V supply from `HT7533` (`U4`) |
| 20 | `VREFN` | ADC negative reference | Analog ground (`GND`) |
| 21 | `VREFP` | ADC positive reference | ADC positive reference (must be ≤ `VDD`); board connection not separately documented |
| 22 | `PIO0_7` / `ADC_0` | Output | `LED4` (top bar), active LOW |
| 23 | `PIO0_6` / `ADC_1` / `VDDCMP` | Output | NTC bias rail for `RT1` & `RT3`, driven HIGH when awake |
| 24 | `PIO0_0` / `ACMP_I1` / `TDO` | Input | `U0_RXD` (`SWD2` RX); also a Power-Down wake source |
| 25 | `PIO0_14` / `ACMP_I3` / `ADC_2` | Analog input | `ADC_2` (`RT1`), MOSFET/connector-side NTC |
| 26 | `PIO0_23` / `ADC_3` / `ACMP_I4` | Analog input | `ADC_3` (`RT3`), pack-bottom cell NTC via `R18` |
| 27 | `PIO0_22` / `ADC_4` | Output | `LED1` (bottom bar), active LOW |
| 28 | `PIO0_21` / `ADC_5` | Output | `LED2`, active LOW |
| 29 | `PIO0_20` / `ADC_6` | Output | `LED3`, active LOW |
| 30 | `PIO0_19` / `ADC_7` | Input | `BQ76930` `ALERT`, active HIGH; wake source |
| 31 | `PIO0_18` / `ADC_8` | — | Unused by firmware. Standalone top-side pogo test point `TP27` over solid ground plane; reads `3.3 V` because of the `LPC824` reset-default `IOCON.MODE = 0b10` (~`50 kΩ` internal pull-up) |
| 32 | `PIO0_17` / `ADC_9` | — | Unused by firmware. Standalone top-side pogo test point `TP4` over solid ground plane; reads `3.3 V` because of the `LPC824` reset-default `IOCON.MODE = 0b10` (~`50 kΩ` internal pull-up) |
| 33 | `VSS` (exposed thermal pad) | Ground | Center pad, `GND` |

On `OP40605` V1.4 the `BQ76930` `TS1`/`TS2` inputs are tied to fixed `10 kΩ` resistors, so real temperatures come from the LPC824 ADC: `RT3` (cells, `ADC3`) and `RT1` (MOSFETs, `ADC2`). v0.5 bench checks confirmed these two are not swapped.

---

## Firmware Features (v0.8)

### Charger interface
- Single-wire pulse protocol on `PIO0_9`, timed by hardware `MRT` channel 0 at `100 µs` ticks; charger presence sensed on `PIO0_8` (active LOW).
- **Charge complete at `4.138 V`/cell** during an active charge: the pack reports state `0x78` and requests `0 A`.
- **Re-charge hysteresis at `4.050 V`/cell**: when a charge is not already in progress, charging is refused while the highest cell is at or above `4.050 V`.
- Cool-band reduced current request (`1 A`) below `10 °C`; charge temperature status reported to the charger.

### Passive cell balancing
- Starts bleeding a cell `15 mV` above the lowest cell and stops at `10 mV` above it.
- Runs while charging and at idle whenever the lowest cell is at least `3.40 V`.
- Paused under discharge load (`< -500 mA`), above `50 °C` cell temperature, or above `60 °C` MOSFET temperature.
- Bleeds up to 6 non-adjacent cells at once; adjacent eligible cells alternate every `10 s`.
- **4-hour idle balancing cap (v0.6):** while a charger is present (or charging current is detected), balancing is not time-limited. At idle (neither charging nor discharging), balancing may run for at most **4 hours** (`14,400,000 ms`, `BMS_IDLE_BAL_MAX_MS`). After 4 hours, `CELLBAL1`/`CELLBAL2` are cleared and idle balancing stays off, so a pack with a large spread still enters Power-Down (`PMU->PCON = 2`) after the normal `60 s` idle timer instead of staying awake indefinitely. The window starts when idle balancing actually begins.
  - Hardware note: on `OP40605` V1.4 the cell-tap resistors `Rc0–Rc10` (shared by cell sensing and the `BQ76930` internal balance path) are marked `01B` = `1.0 kΩ`, so internal balancing bleeds only about `2 mA` peak (`~1 mA` average with alternating duty). Idle balancing cannot close a large spread on a `6 Ah` pack quickly anyway, so capping it avoids days of awake idle current.
  - Periodic `WKT` wakeups (every `30 s`), button presses and UART pings do **not** restart the 4-hour timer or clear the cap.
  - Connecting a charger (charger presence on `PIO0_8` or charging current) or a real discharge (`> 50 mA`) resets the cap, so the next idle period gets a fresh 4-hour window. Balancing while charging is never capped.
  - If balancing finishes naturally (spread `≤ 10 mV`) before 4 hours, the window ends without expiring and the pack sleeps normally.

### Protection thresholds

| Protection | Trip | Recover | Type |
| --- | --- | --- | --- |
| Cell over-voltage | `4.220 V` | `4.150 V` | Recoverable (BQ hardware OV `4.250 V`) |
| Cell under-voltage | `2.750 V` | `3.000 V` | Recoverable (BQ hardware UV `2.500 V`) |
| MOSFET over-temperature (`RT1`, discharge) | `95.0 °C` | `80.0 °C` | Recoverable, never latched |
| Cell over-temperature (`RT3`, discharge) | `60.0 °C` | `50.0 °C` | Recoverable |
| Cell over-temperature (charge) | `45.0 °C` | `40.0 °C` | Recoverable (charge inhibited) |
| Cell under-temperature (charge) | `0.0 °C` | `3.0 °C` | Recoverable (charge inhibited) |
| Cell under-temperature (discharge) | `-15.0 °C` | `-10.0 °C` | Recoverable |
| Severe imbalance | `≥ 500 mV` spread | — | **Latched** |
| BQ hardware SCD / OCD / XREADY | BQ76930 limits | — | **Latched** |
| Software over-current | `> +10 A` charge / `< -55 A` discharge | — | Recoverable |

Software-detected faults must persist `3 s` to trip and `1 s` healthy to recover. Over-temperature cuts the affected path only until the pack cools below the recovery point.

### Discharge safety
- `PIO0_15` drives the `Q12` clamp HIGH on boot, fault, and off states, and releases it only when discharge is intentionally enabled.
- Discharge is enabled only when every cell is at least `3.200 V`.
- By default (`CONFIG_REQUIRE_BUTTON_WAKE=0`) the pack auto-arms so 2-pin tools and inverters work without a button press. Build with `CONFIG_REQUIRE_BUTTON_WAKE=1` to require a button press.

### 4-LED fault flash codes

A fault code blinks its LED pattern against all-OFF. A **fast** blink (`200 ms` on/off) means a **latched** fault; a **slow** blink (`500 ms` on/off) means a **recoverable** fault. The code is shown for `10 s` after the fault starts or after a button press, then the LEDs turn off so the pack can sleep. If several faults are set, the highest-priority row is shown.

| Priority | Fault | LEDs lit | Mask |
| --- | --- | --- | --- |
| 1 | AFE / I2C comm loss, AFE hardware (incl. BQ `SCD`/`OCD`/`XREADY`) | LED1+2+3+4 | `0x0F` |
| 2 | NTC open/short (`RT3` or `RT1`) | LED2+LED3 | `0x06` |
| 3 | Severe cell imbalance (`≥ 500 mV`) | LED1+LED4 | `0x09` |
| 4 | Software over-current | LED1+LED2 | `0x03` |
| 5 | Over-temperature | LED3 | `0x04` |
| 6 | Under-temperature | LED2 | `0x02` |
| 7 | Over-voltage | LED4 | `0x08` |
| 8 | Under-voltage | LED1 | `0x01` |

Charge-only faults (`OT_CHG`, `UT_CHG`, `OC_CHG`) inhibit charging but leave the BMS active, so they do not drive the fault display.

Normal display: solid state-of-charge bars for `2 s` at boot or `4 s` after a button press; the top bar blinks (`500 ms`) while charging; otherwise off.

### Clearing a latched fault
Hold the fuel-gauge button (`PIO0_13`) continuously for **5 seconds**. The latch (and its saved copy in flash Sector 31) is cleared only if the pack is currently safe:
- every cell between `3.00 V` and `4.18 V`,
- cell spread `≤ 300 mV`,
- both thermistors healthy and between `5 °C` and `45 °C`,
- `BQ76930` communicating with no active fault still present.

### Low-power Power-Down sleep
- After `60 s` without activity the `LPC824` enters **Power-Down** (`PMU->PCON = 2`), the lowest-draw sleep mode that keeps SRAM, GPIO state and wake logic.
- It stays awake while balancing is active, while charging or discharging (`|I| > 50 mA`), while the charger, a tool or the button is active, while LEDs are lit, or for `< 60 s` after boot, activity or a UART byte. The charger sense `PIO0_8` is active LOW. **v0.7:** the tool/load sense inputs `PIO0_25` (`U1` Pin 13) and `PIO0_1` (`U1` Pin 16) are **active HIGH**; on `OP40605` V1.4 both idle LOW (telemetry `SENSE=2` at rest, bit1 = `PIO0_8` HIGH). Earlier versions treated them as active LOW, so the firmware always saw a tool as present and never reached Power-Down. Because balancing keeps it awake, the pack finishes balancing (spread `≤ 10 mV`) before sleeping.
- Before sleep the `BQ76930` coulomb counter (`CC_EN`) is turned off and `CC_READY` cleared so `ALERT` does not fire every 250 ms. **v0.7 `CC_EN` drain:** a 250 ms coulomb-counter conversion already in flight when `CC_EN` is cleared still completes and sets `CC_READY`, which raises `ALERT` and woke the MCU about `0.15–0.20 s` after every `# SLEEP`. After clearing `CC_EN`, v0.7 now polls `SYS_STAT` for up to `270 ms` for that final conversion, then clears `CC_READY` and checks that `ALERT` (`PIO0_19`) is LOW before entering Power-Down (`PMU->PCON = 2`). If the I2C read fails, a BQ fault flag (`SCD`/`OCD`/`OV`/`UV`/`DEVICE_XREADY`) is set, or `ALERT` stays HIGH, sleep is aborted, continuous `CC_EN` is re-enabled and the pack stays awake. `CHG`/`DSG` stay in their commanded state and `PIO0_24` stays HIGH, so 2-pin tools still get power instantly, and the BQ hardware protections stay active.
- **v0.8 `CC_EN` self-heal:** on v0.7, the `CC_EN` restore right after a Power-Down wake was a single best-effort I2C read/write. If that transaction failed even once, `CC_EN` stayed `0`, `CC_READY` never fired, and nothing re-enabled it, so current telemetry froze (for example at `-8 mA` while a load was switched on and off) and, because sleep waits for a fresh coulomb-counter sample, the MCU could no longer enter Power-Down. In v0.8 the post-wake restore (`restore_cc_en()`) retries once after an I2C bus recovery, and every main-loop pass checks the sampled `SYS_CTRL2`: if `CC_EN` is clear while the MCU is awake, it rewrites `SYS_CTRL2` with `CC_EN` set, keeping the current `CHG_ON`/`DSG_ON` bits.
- Wake sources: `PIN_INT0..4` on the button (`PIO0_13`, falling), charger (`PIO0_8`, falling), tool sense (`PIO0_25`, rising since v0.7), `BQ76930` `ALERT` (`PIO0_19`, rising) and UART RX (`PIO0_0`, falling), plus the wake timer (`WKT`) every `30 s` to check for steady 2-pin loads.
- **v0.7 live verification** on a real `OP40605` V1.4 10S pack (`40.813 V`, cells `4077–4086 mV`, `BAL=000`, no faults): `# SLEEP` about `62 s` after boot, then `33.25 s` of complete silence with `0` spurious `ALERT` wakes, then `# WAKE WKT`, one telemetry frame, and `# SLEEP` again about `0.9 s` later. The `33 s` interval instead of `30 s` is within the tolerance of the LPC824 internal 10 kHz low-power oscillator.
- The first UART byte sent to a sleeping pack only wakes it; the flashing script accounts for this.

### Triple-press travel/storage sleep (v0.8)
- **Enter:** press the fuel-gauge button (`PIO0_13`) **3 times**, with each press starting no more than `800 ms` after the previous one (`BMS_TRAVEL_PRESS_WINDOW_MS`) and each press held for less than `800 ms` (`BMS_TRAVEL_MAX_PRESS_MS`). The pack must be healthy (no active or latched fault, state `ACTIVE` or `IDLE`) and no charger present.
- **Pacing:** the control loop runs every `50 ms` and the button debounce is `50 ms`, so each press and each release must last roughly `100 ms` to register. Very fast clicks can be missed; deliberate clicks about `1/3` to `1/2` second apart work reliably.
- **Confirmation:** all 4 LEDs flash twice (`150 ms` on, `150 ms` off, twice; `600 ms` total), then turn off.
- **Effect:** `CHG` and `DSG` are turned off and the `Q12` clamp is engaged, so the pack output blades are at `0 V`. Balancing is disabled. Tool/load sense inputs are ignored, so a connected tool or inverter cannot keep the pack awake, and the pack skips the normal `60 s` idle delay and enters Power-Down. The `30 s` `WKT` checks keep `CHG`/`DSG` off and return to sleep.
- **Exit:** a single new button press (after the third entry press has been released) leaves travel sleep and shows the normal state-of-charge bars. Plugging in a charger also exits. If a fault appears, travel sleep ends so the normal fault LED codes are shown.
- **Unchanged:** normal 2-pin tool use and the `5 s` fault-clear hold are unaffected; a press held `800 ms` or longer is never counted as part of a triple-press.

### Debug
`SWCLK`, `SWDIO` and `RESET` stay enabled, and the CRP word at `0x02FC` is `0xFFFFFFFF` (unlocked). The firmware is kept below `0x7C00` so Sector 31 (`0x7C00–0x7FFF`) stays reserved for the persistent fault log.

---

## Repository Layout

```
Makefile                  Build rules
src/                      Firmware sources (C11)
linker/lpc824.ld          LPC824 linker script (keeps Sector 31 free)
tools/patch_checksum.py   Post-build NXP vector checksum + CRP/size checks
tests/test_bms.c          Host unit tests
scripts/isp_flash.py      Safe UART ISP flasher (stdlib only)
scripts/uart_monitor.py   UART telemetry monitor/decoder (stdlib only)
LICENSE                   PolyForm Perimeter 1.0.1
```

## Building and Testing

Requirements: `arm-none-eabi-gcc`, `gcc`, `make`, Python 3.

```bash
make clean && make test     # host unit tests (expect 31/31)
make all                    # build build/ryobi_40v_open_bms.bin (+ checksum patch) and run tests
make clean && make firmware CONFIG_REQUIRE_BUTTON_WAKE=1   # button-gated wake variant
```

The expected v0.8 release binary is `13,484` bytes (14 sectors, `0..13`) with SHA-256 `9fed10adf38dcf0fb64f05e475d26b4793bd74f284262f219201a4948e09269f`. Different compiler versions may produce a different hash.

---

## Safe Installation and Flashing

Wiring (3.3 V TTL USB-UART, e.g. CP2102):

| Adapter | Board (`SWD2`) |
| --- | --- |
| `TXD` | RX (`U1` Pin 24, `PIO0_0`) |
| `RXD` | TX (`U1` Pin 4, `PIO0_4`) |
| `GND` | GND |
| `3.3 V` / `5 V` | **Do not connect** |

The board is powered by the pack (or a current-limited bench supply).

### First-time installation (hardware ISP entry)
A board still running its original firmware does not understand the `!ISP` command, so the first flash uses the ROM bootloader pins:
1. Build the firmware (`make all`).
2. Connect a jumper from **`U1` Pin 2 (`ISP`)** to GND.
3. Briefly short **`U1` Pin 3 (`RESETN`)** to GND and release it, then remove the Pin 2 jumper. The MCU is now in the ROM ISP bootloader.
4. Flash:
   ```bash
   python3 scripts/isp_flash.py --port /dev/cu.usbserial-0001 --enter-isp hardware
   ```
   (Linux ports are usually `/dev/ttyUSB0`.)

### Later updates (hands-free)
Once the open firmware is running, it accepts `!ISP` over UART and re-enters the ROM bootloader itself, even from Power-Down sleep:
```bash
python3 scripts/isp_flash.py --port /dev/cu.usbserial-0001
```

### What `scripts/isp_flash.py` checks and does
- Refuses images larger than `31,744` bytes, so Sector 31 (fault log) is never written.
- Refuses an image whose CRP word at `0x02FC` is not `0xFFFFFFFF`.
- Refuses an image whose NXP vector checksum is invalid.
- Checks the optional `--expected-sha256`.
- Checks the target Part ID is an LPC824 (`33345`) before unlocking or erasing.
- Clears the CP2102 FIFO on open, wakes a sleeping MCU, sends paced `!ISP` when needed, flashes only the sectors the image uses, reads every sector back (must be `diff=0`), and boots the new firmware with a small SRAM reset stub.

| Option | Meaning |
| --- | --- |
| `--port PORT` | Serial port (required) |
| `--bin FILE` | Image (default `build/ryobi_40v_open_bms.bin`) |
| `--baud N` | Default `115200` |
| `--enter-isp auto|uart|hardware` | `auto` (default) detects a running or sleeping app; `uart` always sends `!ISP`; `hardware` never sends it (board already in ROM ISP) |
| `--verify-only` | Read and compare flash without erasing or writing, then auto-boot the application so the MCU leaves ROM ISP (skip with `--no-boot`) |
| `--no-boot` | Do not auto-boot; briefly short `U1` Pin 3 (`RESETN`) to GND afterwards |
| `--expected-sha256 HEX` | Abort unless the image hash matches |

### Telemetry monitor
```bash
python3 scripts/uart_monitor.py --port /dev/cu.usbserial-0001 --wake --log run.csv
```
`--raw` prints the raw lines; `--wake` sends a newline first to wake a sleeping pack. Stop any monitor before flashing, because only one program can own the serial port.

---

## Telemetry Format

At boot the firmware prints:
```
# RYOBI-40V-OPEN-BMS v0.8 (OP40605 V1.4 clean-room)
# ms,ST,FLT,LATCH,CHG,DSG,Q12,I_mA,Vpack_mV,C1,C2,C3,C4,C5,C6,C7,C8,C9,C10,RT3_dC,RT1_dC,BAL,S0,C2,A3,A2,SENSE,PKT
```

| Field | Meaning |
| --- | --- |
| `ms` | Uptime in ms |
| `ST` | State: 0 INIT, 1 IDLE, 2 ACTIVE, 3 FAULT_RECOVERABLE, 4 FAULT_LATCHED |
| `FLT` / `LATCH` | Active / latched fault bitmasks (hex) |
| `CHG`, `DSG` | Charge / discharge FET commanded on (1) |
| `Q12` | 1 = `Q12` clamp active (discharge blocked) |
| `I_mA` | Current, positive = charge, negative = discharge |
| `Vpack_mV`, `C1..C10` | Pack and cell voltages in mV |
| `RT3_dC`, `RT1_dC` | Cell / MOSFET temperature in 0.1 °C |
| `BAL` | Balancing mask, bit 0 = cell 1 (hex) |
| `S0`, `C2` | `BQ76930` `SYS_STAT` and `SYS_CTRL2` |
| `A3`, `A2` | Raw ADC counts for `RT3` / `RT1` |
| `SENSE` | bit0 `PIO0_1`, bit1 `PIO0_8`, bit2 `PIO0_25`, bit3 `PIO0_19` |
| `PKT` | Last charger packet bytes 0–3 (`00000000` when silent) |

Fault bits: 0 OV, 1 UV, 2 OT_DSG, 3 OT_CHG, 4 UT_CHG, 5 UT_DSG, 6 IMBALANCE, 7 NTC_CELL, 8 NTC_FET, 9 AFE_COMM, 10 AFE_HW, 11 OC_CHG, 12 OC_DSG.

Sleep log lines:
- `# SLEEP`: the MCU is entering Power-Down.
- `# WAKE [BTN] [CHG] [TOOL] [ALERT] [UART] [WKT]`: woke up, followed by the wake source(s): button, charger, tool sense, BQ `ALERT`, UART RX, or the 30 s wake timer.

---

## Release History

- **v0.8 (2026-12-24):** `CC_EN` self-heal after Power-Down wakes and in the main loop; triple-press travel/storage sleep; `U1` unused-pin trace notes. `31/31` unit tests.
- **v0.7 (2026-12-21):** Power-Down sleep fix (tool/load sense `PIO0_25`/`PIO0_1` treated as active HIGH) and `BQ76930` `CC_EN` in-flight conversion drain before sleep; verified on real Ryobi 40V tools.
- **v0.6:** 4-hour idle balancing cap.
- **v0.5:** 4-LED fault flash codes; verified on a full charger cycle.

---

## License

Licensed under the **PolyForm Perimeter License 1.0.1** (`PolyForm-Perimeter-1.0.1`), Copyright 2026 Jeffery Hogan. The software is free to use, modify, and share, including for personal and internal business use; you may not use it to sell or offer a competing product or service whose value comes from this software (such as selling pre-flashed boards or paid flashing services) without written permission from Jeffery Hogan. See [LICENSE](LICENSE) and <https://polyformproject.org/licenses/perimeter/1.0.1>.

This is an independent project and is not affiliated with or endorsed by Ryobi or TTI.
