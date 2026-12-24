#ifndef BMS_CORE_H
#define BMS_CORE_H

#include <stdbool.h>
#include <stdint.h>
#include "ntc.h"
#include "balancer.h"

/*
 * Pure, hardware-independent BMS state machine & safety supervisor.
 * Designed for deterministic behavior on LPC824 and 100% host-side unit testing.
 */

/* Safety thresholds (mV and deci-Celsius) */
#define BMS_OV_SOFT_MV              4220U
#define BMS_OV_RECOVER_MV           4150U
#define BMS_OV_HW_MV                4250U

#define BMS_UV_SOFT_MV              2750U
#define BMS_UV_RECOVER_MV           3000U
#define BMS_UV_HW_MV                2500U

#define BMS_FET_ENABLE_MIN_MV       3200U   /* Minimum cell voltage to enter ACTIVE */
#define BMS_IMBALANCE_FAULT_MV      500U    /* Severe imbalance -> latched fault */

#define BMS_OT_DSG_CELL_DC          600     /* 60.0 C */
#define BMS_OT_DSG_CELL_REC_DC      500     /* 50.0 C */
#define BMS_OT_DSG_FET_DC           950     /* 95.0 C (MOSFET over-temp, recoverable) */
#define BMS_OT_DSG_FET_REC_DC       800     /* 80.0 C recovery hysteresis */

#define BMS_OT_CHG_CELL_DC          450     /* 45.0 C */
#define BMS_OT_CHG_CELL_REC_DC      400     /* 40.0 C */

#define BMS_UT_CHG_CELL_DC          0       /* 0.0 C */
#define BMS_UT_CHG_CELL_REC_DC      30      /* 3.0 C */
#define BMS_UT_DSG_CELL_DC          (-150)  /* -15.0 C */
#define BMS_UT_DSG_CELL_REC_DC      (-100)  /* -10.0 C */

/* Deliberate button-hold fault reset requirements */
#define BMS_RESET_HOLD_MS           5000UL  /* Continuous hold time */
#define BMS_BTN_DEBOUNCE_MS         50UL
#define BMS_RESET_MIN_CELL_MV       3000U
#define BMS_RESET_MAX_CELL_MV       4180U
#define BMS_RESET_MAX_SPREAD_MV     300U
#define BMS_RESET_MIN_TEMP_DC       50      /* 5.0 C */
#define BMS_RESET_MAX_TEMP_DC       450     /* 45.0 C */

/* Fault qualification (debounce) for software-detected faults.
 * Hardware BQ76930 SYS_STAT faults (SCD/OCD -> AFE_HW, OV, UV) act immediately. */
#define BMS_FAULT_QUAL_TRIP_MS      3000UL  /* condition must persist this long to trip */
#define BMS_FAULT_QUAL_RECOVER_MS   1000UL  /* healthy condition must persist to recover */

/* Software over-current limits.
 * Sign convention: TI native CC sign, positive = charge, negative = discharge.
 * TODO(hw-verify): confirm sign on this board with the inverter load test. The
 * limits are deliberately far apart (+10 A vs -55 A) so that a moderate load or
 * charger current cannot trip the opposite-direction limit even if the sign is
 * inverted; only a >55 A charge or >10 A discharge would then be misclassified.
 */
#define BMS_OC_CHG_MA               10000   /* charge current > +10 A */
#define BMS_OC_DSG_MA               (-55000)/* discharge current < -55 A */
#define BMS_CHG_DETECT_MA           300     /* current > +300 mA => charging (LED animation) */

/* LED display timing */
#define BMS_BOOT_LED_MS             2000UL  /* solid SoC bars after boot */
#define BMS_BTN_LED_MS              4000UL  /* solid SoC bars after button press */
#define BMS_CHG_LED_BLINK_MS        500UL   /* top-bar blink half-period while charging */
#define BMS_FAULT_LED_FAST_MS       200UL   /* latched fault code blink half-period */
#define BMS_FAULT_LED_SLOW_MS       500UL   /* recoverable fault code blink half-period */
#define BMS_FAULT_LED_SHOW_MS       10000UL /* fault code shown this long after fault entry / button press */

/* Idle passive-balancing cap (v0.6): while neither charging nor discharging,
 * passive balancing may run for at most 4 h. After that it stays off (so the
 * pack can Power-Down) until a charger or real charge/discharge current is seen. */
#define BMS_IDLE_BAL_MAX_MS         (4UL * 60UL * 60UL * 1000UL) /* 14400000 ms = 4 h */

/* Triple-press travel/storage sleep (v0.8): 3 short presses of the fuel-gauge
 * button (PIO0_13), each consecutive press edge within BMS_TRAVEL_PRESS_WINDOW_MS
 * of the previous press edge, while the pack is healthy, turns DSG and CHG OFF and
 * clamps Q12 (0 V at the blades). A single later press (after the 3rd press was
 * released) or plugging in the charger exits. */
#define BMS_TRAVEL_PRESS_WINDOW_MS  800UL  /* max press-edge to press-edge interval */
#define BMS_TRAVEL_PRESS_COUNT      3U     /* presses needed to enter travel sleep */
#define BMS_TRAVEL_MAX_PRESS_MS     800UL  /* a press held this long is not a "short" press */
#define BMS_TRAVEL_LED_STEP_MS      150UL  /* confirmation: all-on/off/all-on/off, 150 ms each */
#define BMS_TRAVEL_LED_CONFIRM_MS   (4UL * BMS_TRAVEL_LED_STEP_MS) /* 600 ms */

/* Deep-Sleep policy */
#define BMS_SLEEP_IDLE_MS           60000UL /* stay awake this long after boot / activity / UART RX */
#define BMS_SLEEP_CURRENT_MA        50      /* |I| above this = active charge/discharge */

/*
 * 4-LED fault flash codes (v0.5). LED1 = bit 0 = bottom bar, LED4 = bit 3 = top bar.
 * The pattern blinks against all-OFF: FAST (200 ms on / 200 ms off) when the fault
 * is LATCHED, SLOW (500 ms on / 500 ms off) when it is recoverable.
 * When several faults are set, the highest-priority row wins:
 *
 *   Priority  Fault(s)                                          LEDs lit        Mask
 *   --------  ------------------------------------------------  --------------  ----
 *   1         AFE_COMM, AFE_HW (BQ SCD/OCD/DEVICE_XREADY)        LED1+2+3+4      0x0F
 *   2         NTC_CELL, NTC_FET (thermistor open/short)          LED2+LED3       0x06
 *   3         IMBALANCE (severe cell spread)                    LED1+LED4       0x09
 *   4         OC_DSG, OC_CHG (software over-current)            LED1+LED2       0x03
 *   5         OT_DSG, OT_CHG (over-temperature)                 LED3            0x04
 *   6         UT_CHG, UT_DSG (under-temperature)                LED2            0x02
 *   7         OV (over-voltage)                                 LED4            0x08
 *   8         UV (under-voltage)                                LED1            0x01
 *   -         any unknown non-zero fault bit                    LED1+2+3+4      0x0F
 *   -         no fault                                          none            0x00
 *
 * Note: BQ76930 hardware short-circuit (SCD) and discharge over-current (OCD) are
 * recorded as BMS_FAULT_AFE_HW, so they display as the AFE/hardware code 0x0F
 * (fast blink, because AFE_HW is latched), not as 0x03.
 */

/* Fault bitmask */
#define BMS_FAULT_NONE              0x00000000UL
#define BMS_FAULT_OV                (1UL << 0)
#define BMS_FAULT_UV                (1UL << 1)
#define BMS_FAULT_OT_DSG            (1UL << 2)
#define BMS_FAULT_OT_CHG            (1UL << 3)
#define BMS_FAULT_UT_CHG            (1UL << 4)
#define BMS_FAULT_UT_DSG            (1UL << 5)
#define BMS_FAULT_IMBALANCE         (1UL << 6)
#define BMS_FAULT_NTC_CELL          (1UL << 7)
#define BMS_FAULT_NTC_FET           (1UL << 8)
#define BMS_FAULT_AFE_COMM          (1UL << 9)
#define BMS_FAULT_AFE_HW            (1UL << 10) /* SCD / OCD / DEVICE_XREADY */
#define BMS_FAULT_OC_CHG            (1UL << 11) /* software charge over-current */
#define BMS_FAULT_OC_DSG            (1UL << 12) /* software discharge over-current */

typedef enum {
    BMS_STATE_INIT = 0,
    BMS_STATE_IDLE = 1,
    BMS_STATE_ACTIVE = 2,
    BMS_STATE_FAULT_RECOVERABLE = 3,
    BMS_STATE_FAULT_LATCHED = 4
} bms_state_t;

typedef struct {
    uint32_t now_ms;
    bool     afe_comm_ok;
    uint8_t  afe_sys_stat;
    uint16_t cell_mv[10];
    int32_t  current_ma;
    ntc_status_t cell_ntc_status;
    int16_t  cell_temp_dc;
    ntc_status_t fet_ntc_status;
    int16_t  fet_temp_dc;
    bool     button_pressed;
    bool     charger_present;   /* debounced PIO0_8 charger presence */
} bms_inputs_t;

typedef struct {
    bms_state_t state;
    uint32_t active_faults;
    uint32_t latched_faults;
    bool     chg_on;
    bool     dsg_on;
    bool     q12_clamp_active;  /* true = PIO0_15 HIGH (DSG clamped OFF); false = released */
    uint8_t  cellbal1;
    uint8_t  cellbal2;
    uint8_t  led_mask;          /* 4-bit fuel gauge / fault display */
    bool     persist_latch_req; /* One-shot: save latched_faults to Sector 31 */
    bool     persist_clear_req; /* One-shot: clear Sector 31 after verified reset */
    bool     clear_afe_stat_req;/* One-shot: clear BQ76930 SYS_STAT after verified reset */
    bool     travel_sleep;      /* v0.8: triple-press travel/storage sleep active */
} bms_outputs_t;

typedef struct {
    bool     active;
    bool     trip_timing;
    bool     clear_timing;
    uint32_t trip_since_ms;
    uint32_t clear_since_ms;
} bms_qual_t;

typedef enum {
    BMS_Q_OV = 0,
    BMS_Q_UV,
    BMS_Q_OT_DSG,
    BMS_Q_OT_CHG,
    BMS_Q_UT_CHG,
    BMS_Q_UT_DSG,
    BMS_Q_IMBALANCE,
    BMS_Q_NTC_CELL,
    BMS_Q_NTC_FET,
    BMS_Q_OC_CHG,
    BMS_Q_OC_DSG,
    BMS_Q_COUNT
} bms_qual_id_t;

typedef struct {
    bms_state_t state;
    bool     require_button_wake;
    bool     wake_latched;
    uint32_t active_faults;
    uint32_t latched_faults;
    uint8_t  comm_fail_streak;
    bool     btn_debounced;
    bool     btn_raw_last;
    uint32_t btn_change_ms;
    uint32_t btn_hold_start_ms;
    bool     btn_reset_armed;
    bms_qual_t qual[BMS_Q_COUNT];
    bool     led_time_init;
    uint32_t led_boot_ms;
    bool     led_btn_active;
    uint32_t led_btn_start_ms;
    bool     fault_led_prev;
    uint32_t fault_led_start_ms;
    balancer_t balancer;
    bool     idle_bal_running;  /* idle balancing window timer running */
    bool     idle_bal_expired;  /* idle balancing cap reached; idle balancing held off */
    uint32_t idle_bal_start_ms; /* start of the current idle balancing window */
    /* v0.8 triple-press travel/storage sleep */
    bool     travel_sleep;
    bool     travel_exit_armed;   /* 3rd entry press has been released; a new press may exit */
    uint8_t  travel_press_count;  /* short presses counted in the current sequence */
    uint32_t travel_last_press_ms;/* debounced press edge time of the last counted press */
    uint32_t travel_press_down_ms;/* debounced press edge time of the current press */
    bool     travel_press_long;   /* current/last press was held >= BMS_TRAVEL_MAX_PRESS_MS */
    uint32_t travel_led_start_ms; /* start of the entry LED confirmation */
} bms_core_t;

void bms_core_init(bms_core_t *bms, bool require_button_wake, uint32_t boot_latched_faults);
void bms_core_step(bms_core_t *bms, const bms_inputs_t *in, bms_outputs_t *out);
bool bms_core_live_health_ok(const bms_inputs_t *in);

/* Map a BMS_FAULT_* bitmask to its 4-LED fault code (see table above). */
uint8_t bms_fault_led_pattern(uint32_t fault_mask);

/*
 * Deep-Sleep eligibility inputs (pure policy; evaluated by main loop).
 * Time values are in hal_millis() ticks (frozen while asleep, which is fine
 * because every real wake source counts as activity).
 */
typedef struct {
    uint32_t    now_ms;
    uint32_t    last_activity_ms;   /* boot, |I|>50, charger/tool/button, UART RX, balancing */
    uint32_t    wake_ms;            /* time of the last wake from Deep-Sleep */
    bool        woke_from_sleep;    /* a wake happened and its CC settle window may still apply */
    int32_t     current_ma;
    bool        charger_present;    /* PIO0_8 LOW */
    bool        tool_sense_active;  /* PIO0_25 HIGH or PIO0_1 HIGH (active-HIGH on OP40605 V1.4) */
    bool        button_pressed;     /* PIO0_13 LOW */
    uint8_t     led_mask;
    uint8_t     cellbal1;
    uint8_t     cellbal2;
    bms_state_t state;
    bool        afe_ready;
    bool        travel_sleep;       /* v0.8: travel sleep active -> skip the idle delay */
} bms_sleep_inputs_t;

#define BMS_SLEEP_WAKE_SETTLE_MS    350UL /* stay awake after a wake for a fresh CC (250 ms) sample */

bool bms_can_enter_sleep(const bms_sleep_inputs_t *s);

#endif /* BMS_CORE_H */
