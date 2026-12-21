#ifndef BOARD_OP40605_V14_H
#define BOARD_OP40605_V14_H

/*
 * Hardware definitions for Ryobi 40V OP40605 BMS (PCB rev V1.4, TTI P/N 281337002-01)
 * MCU: NXP LPC824M201JHI33 (HVQFN33, 32 KB Flash, 8 KB SRAM, 12 MHz IRC)
 *
 * "U1 Pin N" in the comments is the physical HVQFN33 pin (1..32 around the
 * package, counterclockwise from the Pin 1 dot; 33 = center VSS pad), per
 * NXP LPC82x datasheet Rev. 1.5 Table 3. Unused by firmware: Pin 5 (PIO0_28),
 * Pin 11 (PIO0_27), Pin 12 (PIO0_26), Pin 31 (PIO0_18), Pin 32 (PIO0_17).
 * AFE: TI BQ7693003 (10S cell monitor/protector, I2C addr 0x08, CRC-8 enabled)
 *
 * Clean-room hardware pinout documented from bench verification.
 * Any pin marked TODO(hw-verify) should be continuity-checked on the PCB
 * before relying on that peripheral during a live pack test.
 */

/* ---------------- Compile-Time Behavior Options ---------------- */

/* 0 = Stock-compatible auto-wake so 2-pin tools/inverters work without pressing button.
 * 1 = Require fuel-gauge button press to enter ACTIVE discharge state.
 */
#ifndef CONFIG_REQUIRE_BUTTON_WAKE
#define CONFIG_REQUIRE_BUTTON_WAKE      0
#endif

/* ---------------- Verified LPC824 GPIO Assignments ---------------- */

#define PIN_UART0_RXD                   0U   /* U1 Pin 24: SWD2 RX (115200 8N1) */
#define PIN_SWDIO                       2U   /* U1 Pin 7:  SWD2 SWDIO (keep enabled!) */
#define PIN_SWCLK                       3U   /* U1 Pin 6:  SWD2 SWCLK (keep enabled!) */
#define PIN_UART0_TXD                   4U   /* U1 Pin 4:  SWD2 TX (115200 8N1) */
#define PIN_RESET                       5U   /* U1 Pin 3:  PIO0_5 / RESETN (keep enabled!) */
#define PIN_ISP                         12U  /* U1 Pin 2:  UART ISP entry active-LOW */

/* Independent hardware DSG-kill clamp (Q12 gate):
 *   HIGH (1) -> Q12 ON  -> BQ76930 Pin 1 (DSG) clamped to 0 V (discharge OFF)
 *   LOW  (0) -> Q12 OFF -> BQ76930 Pin 1 (DSG) drives Q13/Q10 -> TP21 (~10 V) -> Q14-Q16
 */
#define PIN_Q12_DSG_CLAMP               15U  /* U1 Pin 15: PIO0_15 */

/* Real board thermistors on LPC824 ADC (BQ76930 TS1/TS2 are fixed 10 kOhm resistors!) */
#define PIN_ADC2_RT1_MOSFET             14U  /* U1 Pin 25: PIO0_14 / ADC_2 (on-board MOSFET NTC) */
#define PIN_ADC3_RT3_CELL               23U  /* U1 Pin 26: PIO0_23 / ADC_3 (pack-bottom cell NTC via R18) */
#define ADC_CH_RT1_MOSFET               2U
#define ADC_CH_RT3_CELL                 3U

/* TODO(hw-verify): Confirm PIO0_6 active-HIGH polarity and whether RT3 shares this bias rail. */
#define PIN_NTC_BIAS_EN                 6U   /* U1 Pin 23: PIO0_6 NTC bias rail for RT1 & RT3 */

/* Verified active-LOW fuel-gauge LEDs (1 = bottom bar, 4 = top bar) */
#define PIN_LED1                        22U  /* U1 Pin 27: PIO0_22, active LOW */
#define PIN_LED2                        21U  /* U1 Pin 28: PIO0_21, active LOW */
#define PIN_LED3                        20U  /* U1 Pin 29: PIO0_20, active LOW */
#define PIN_LED4                        7U   /* U1 Pin 22: PIO0_7,  active LOW */

/* Verified sense input pins (exact function per pin needs bench confirmation) */
/* TODO(hw-verify): Confirm exact assignment & polarity of PIO0_25, PIO0_8, PIO0_1 */
#define PIN_SENSE_LOAD                  25U  /* U1 Pin 13: PIO0_25, active-HIGH (idles LOW on OP40605 V1.4) */
#define PIN_SENSE_CHARGER               8U   /* U1 Pin 18: PIO0_8  */
#define PIN_SENSE_INTERLOCK             1U   /* U1 Pin 16: PIO0_1,  active-HIGH (idles LOW on OP40605 V1.4) */

/* ---------------- Pins Requiring Quick PCB Continuity Verification ---------------- */

/* LPC824 fixed-function open-drain I2C0 -> BQ76930 (U6, 30-TSSOP) Pin 5 (SCL) & Pin 4 (SDA) */
#define PIN_I2C0_SCL                    10U  /* U1 Pin 9:  LPC824 true open-drain I2C0_SCL */
#define PIN_I2C0_SDA                    11U  /* U1 Pin 8:  LPC824 true open-drain I2C0_SDA */

/* Fuel-gauge button: PIO0_13, active-LOW (external pull-up; IOCON mode = inactive) */
#define PIN_BUTTON                      13U  /* U1 Pin 1:  PIO0_13, active LOW */
#define BUTTON_ACTIVE_LOW               1U

/* Ryobi single-wire charger/tool pulse comms TX: output, held LOW until protocol implemented */
#define PIN_COMMS_TX                    9U   /* U1 Pin 17: PIO0_9 */

/* BQ76930 TS1 wake pulse: output, HIGH 60 ms then LOW at boot (wakes AFE from SHIP) */
#define PIN_AFE_WAKE                    16U  /* U1 Pin 10: PIO0_16 */
#define AFE_WAKE_PULSE_MS               60UL

/* Power/enable output: driven HIGH at boot */
#define PIN_PWR_EN                      24U  /* U1 Pin 14: PIO0_24 */

/* BQ76930 ALERT: input, active-HIGH */
#define PIN_AFE_ALERT                   19U  /* U1 Pin 30: PIO0_19 */

/* ---------------- AFE & Analog Calibration Parameters ---------------- */

#define BQ76930_I2C_ADDR                0x08U /* BQ7693003: 3.3 V REGOUT, CRC-8 enabled */
#define BQ76930_CRC_ENABLED             1U
#define BQ76930_CELL_COUNT              10U

/* Verified on OP40605 V1.4 PCB: RS1 marked "R001 3%" = 1.0 mOhm (1000 uOhm;
 * matches 8.44 mA/LSB Coulomb Counter step observed on live inverter load).
 */
#define BOARD_SHUNT_UOHM                1000

/* Persistent fault log storage in Flash Sector 31 (0x00007C00 - 0x00007FFF) */
#define FLASH_LOG_SECTOR                31U
#define FLASH_LOG_ADDR                  0x00007C00UL
#define FLASH_LOG_MAGIC                 0x52594F31UL /* "RYO1" */

/* System clock */
#define SYSCLK_HZ                       12000000UL
#define UART0_BAUD                      115200UL

#endif /* BOARD_OP40605_V14_H */
