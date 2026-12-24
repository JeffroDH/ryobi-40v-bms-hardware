/*
 * Clean-room BMS state machine & safety supervisor.
 */

#include <string.h>

#include "bms_core.h"
#include "bq76930.h"

#define BMS_COMM_FAIL_LIMIT 3U

/* Faults that inhibit ALL FETs (both DSG and CHG) */
#define BMS_CRITICAL_FAULTS (BMS_FAULT_OV | BMS_FAULT_UV | BMS_FAULT_OT_DSG |                              BMS_FAULT_UT_DSG | BMS_FAULT_IMBALANCE |                              BMS_FAULT_NTC_CELL | BMS_FAULT_NTC_FET |                              BMS_FAULT_AFE_COMM | BMS_FAULT_AFE_HW |                              BMS_FAULT_OC_DSG)

/* Faults that inhibit CHG FET only (pack may still discharge safely) */
#define BMS_CHG_ONLY_FAULTS (BMS_FAULT_OT_CHG | BMS_FAULT_UT_CHG | BMS_FAULT_OC_CHG)

static const uint32_t s_qual_bit[BMS_Q_COUNT] = {
    BMS_FAULT_OV, BMS_FAULT_UV, BMS_FAULT_OT_DSG, BMS_FAULT_OT_CHG,
    BMS_FAULT_UT_CHG, BMS_FAULT_UT_DSG, BMS_FAULT_IMBALANCE,
    BMS_FAULT_NTC_CELL, BMS_FAULT_NTC_FET, BMS_FAULT_OC_CHG, BMS_FAULT_OC_DSG
};

void bms_core_init(bms_core_t *bms, bool require_button_wake, uint32_t boot_latched_faults)
{
    memset(bms, 0, sizeof(*bms));
    bms->require_button_wake = require_button_wake;
    bms->wake_latched        = !require_button_wake;
    bms->active_faults       = BMS_FAULT_NONE;
    bms->latched_faults      = boot_latched_faults;
    bms->comm_fail_streak    = 0U;
    bms->btn_debounced       = false;
    bms->btn_raw_last        = false;
    bms->btn_change_ms       = 0UL;
    bms->btn_hold_start_ms   = 0UL;
    bms->btn_reset_armed     = true;
    balancer_init(&bms->balancer);

    bms->state = (boot_latched_faults != BMS_FAULT_NONE) ? BMS_STATE_FAULT_LATCHED : BMS_STATE_INIT;
}

bool bms_core_live_health_ok(const bms_inputs_t *in)
{
    if (!in->afe_comm_ok) {
        return false;
    }
    if ((in->cell_ntc_status != NTC_OK) || (in->fet_ntc_status != NTC_OK)) {
        return false;
    }
    if ((in->cell_temp_dc < BMS_RESET_MIN_TEMP_DC) || (in->cell_temp_dc > BMS_RESET_MAX_TEMP_DC)) {
        return false;
    }
    if ((in->fet_temp_dc < BMS_RESET_MIN_TEMP_DC) || (in->fet_temp_dc > BMS_RESET_MAX_TEMP_DC)) {
        return false;
    }

    uint16_t min_mv = in->cell_mv[0];
    uint16_t max_mv = in->cell_mv[0];
    for (int i = 0; i < 10; i++) {
        uint16_t v = in->cell_mv[i];
        if ((v < BMS_RESET_MIN_CELL_MV) || (v > BMS_RESET_MAX_CELL_MV)) {
            return false;
        }
        if (v < min_mv) {
            min_mv = v;
        }
        if (v > max_mv) {
            max_mv = v;
        }
    }

    if ((uint16_t)(max_mv - min_mv) >= BMS_RESET_MAX_SPREAD_MV) {
        return false;
    }

    return true;
}

/*
 * Qualify one software fault:
 *  - inactive: trip_cond must hold continuously for trip_ms
 *  - active:   clear_cond must hold continuously for recover_ms
 * A single sample outside the condition restarts the corresponding timer, so a
 * one-sample glitch can never trip (or recover) a qualified fault.
 */
static void qualify(bms_qual_t *q, bool trip_cond, bool clear_cond, uint32_t now,
                    uint32_t trip_ms, uint32_t recover_ms)
{
    if (!q->active) {
        q->clear_timing = false;
        if (trip_cond) {
            if (!q->trip_timing) {
                q->trip_timing   = true;
                q->trip_since_ms = now;
            }
            if ((uint32_t)(now - q->trip_since_ms) >= trip_ms) {
                q->active      = true;
                q->trip_timing = false;
            }
        } else {
            q->trip_timing = false;
        }
    } else {
        q->trip_timing = false;
        if (clear_cond) {
            if (!q->clear_timing) {
                q->clear_timing   = true;
                q->clear_since_ms = now;
            }
            if ((uint32_t)(now - q->clear_since_ms) >= recover_ms) {
                q->active       = false;
                q->clear_timing = false;
            }
        } else {
            q->clear_timing = false;
        }
    }
}

static uint8_t compute_soc_leds(uint16_t min_mv)
{
    if (min_mv >= 3950U) {
        return 0x0FU; /* 4 bars */
    }
    if (min_mv >= 3750U) {
        return 0x07U; /* 3 bars */
    }
    if (min_mv >= 3500U) {
        return 0x03U; /* 2 bars */
    }
    if (min_mv >= 3200U) {
        return 0x01U; /* 1 bar */
    }
    return 0x00U;
}

/* Blink the highest lit SoC bar (LED1 if no bars) with the given half-period */
static uint8_t charging_leds(uint8_t soc, uint32_t now)
{
    uint8_t top = 0x01U;
    for (uint8_t bit = 0x08U; bit != 0U; bit >>= 1) {
        if ((soc & bit) != 0U) {
            top = bit;
            break;
        }
    }
    bool on = ((now / BMS_CHG_LED_BLINK_MS) & 1UL) == 0UL;
    uint8_t base = (soc != 0U) ? soc : top;
    return on ? base : (uint8_t)(base & (uint8_t)~top);
}

/* 4-LED fault flash code for a fault mask (priority table in bms_core.h). */
uint8_t bms_fault_led_pattern(uint32_t fault_mask)
{
    if (fault_mask == BMS_FAULT_NONE) {
        return 0x00U;
    }
    if ((fault_mask & (BMS_FAULT_AFE_COMM | BMS_FAULT_AFE_HW)) != 0UL) {
        return 0x0FU; /* LED1+2+3+4 */
    }
    if ((fault_mask & (BMS_FAULT_NTC_CELL | BMS_FAULT_NTC_FET)) != 0UL) {
        return 0x06U; /* LED2+LED3 */
    }
    if ((fault_mask & BMS_FAULT_IMBALANCE) != 0UL) {
        return 0x09U; /* LED1+LED4 */
    }
    if ((fault_mask & (BMS_FAULT_OC_DSG | BMS_FAULT_OC_CHG)) != 0UL) {
        return 0x03U; /* LED1+LED2 */
    }
    if ((fault_mask & (BMS_FAULT_OT_DSG | BMS_FAULT_OT_CHG)) != 0UL) {
        return 0x04U; /* LED3 */
    }
    if ((fault_mask & (BMS_FAULT_UT_CHG | BMS_FAULT_UT_DSG)) != 0UL) {
        return 0x02U; /* LED2 */
    }
    if ((fault_mask & BMS_FAULT_OV) != 0UL) {
        return 0x08U; /* LED4 */
    }
    if ((fault_mask & BMS_FAULT_UV) != 0UL) {
        return 0x01U; /* LED1 */
    }
    return 0x0FU; /* unknown non-zero fault bit */
}


/* ---------------- v0.8 triple-press travel/storage sleep ---------------- */

static void travel_exit(bms_core_t *bms, uint32_t now)
{
    bms->travel_sleep       = false;
    bms->travel_exit_armed  = false;
    bms->travel_press_count = 0U;
    /* Show the normal SoC fuel-gauge display so the user sees the pack is awake. */
    bms->led_btn_active   = true;
    bms->led_btn_start_ms = now;
}

/*
 * Called once per step after the state machine / fault evaluation.
 *  - press_edge / release_edge: debounced button edges this step.
 *  - healthy: no active or latched fault and state ACTIVE or IDLE.
 */
static void travel_update(bms_core_t *bms, const bms_inputs_t *in,
                          bool press_edge, bool release_edge, bool healthy)
{
    const uint32_t now = in->now_ms;

    if (press_edge) {
        bms->travel_press_down_ms = now;
        bms->travel_press_long    = false;
    }
    if (bms->btn_debounced &&
        ((uint32_t)(now - bms->travel_press_down_ms) >= BMS_TRAVEL_MAX_PRESS_MS)) {
        /* Long press (e.g. the 5 s fault-clear hold): not part of a triple-press. */
        bms->travel_press_long  = true;
        bms->travel_press_count = 0U;
    }

    if (bms->travel_sleep) {
        if (in->charger_present) {
            travel_exit(bms, now); /* charger plug-in always wakes the pack */
            return;
        }
        if (!healthy && (bms->state != BMS_STATE_INIT)) {
            /* A fault appeared: leave travel sleep so the normal fault LED codes
             * are shown (FETs are OFF in fault states anyway). */
            travel_exit(bms, now);
            return;
        }
        if (release_edge && !bms->travel_exit_armed) {
            bms->travel_exit_armed = true; /* the 3rd entry press was released */
            return;
        }
        if (press_edge && bms->travel_exit_armed) {
            travel_exit(bms, now); /* single new press after the entry press release */
        }
        return;
    }

    if (release_edge && bms->travel_press_long) {
        bms->travel_press_count = 0U;
    }

    if (!press_edge) {
        return;
    }

    if (!healthy || in->charger_present) {
        bms->travel_press_count = 0U;
        return;
    }

    if ((bms->travel_press_count != 0U) &&
        ((uint32_t)(now - bms->travel_last_press_ms) > BMS_TRAVEL_PRESS_WINDOW_MS)) {
        bms->travel_press_count = 0U; /* too slow: this press starts a new sequence */
    }
    bms->travel_last_press_ms = now;
    if (bms->travel_press_count < 255U) {
        bms->travel_press_count++;
    }
    if (bms->travel_press_count >= BMS_TRAVEL_PRESS_COUNT) {
        bms->travel_sleep        = true;
        bms->travel_exit_armed   = false; /* must see this 3rd press released first */
        bms->travel_press_count  = 0U;
        bms->travel_led_start_ms = now;
    }
}

void bms_core_step(bms_core_t *bms, const bms_inputs_t *in, bms_outputs_t *out)
{
    out->persist_latch_req  = false;
    out->persist_clear_req  = false;
    out->clear_afe_stat_req = false;

    if (!bms->led_time_init) {
        bms->led_time_init = true;
        bms->led_boot_ms   = in->now_ms;
    }

    /* ---------------- 1. Debounce Fuel-Gauge Button (PIO0_13) ---------------- */
    if (in->button_pressed != bms->btn_raw_last) {
        bms->btn_raw_last  = in->button_pressed;
        bms->btn_change_ms = in->now_ms;
    }
    bool prev_debounced = bms->btn_debounced;
    if ((uint32_t)(in->now_ms - bms->btn_change_ms) >= BMS_BTN_DEBOUNCE_MS) {
        bms->btn_debounced = bms->btn_raw_last;
    }
    if (bms->btn_debounced && !prev_debounced) {
        /* Debounced press (physical falling edge, active-LOW): show SoC for 4 s */
        bms->btn_hold_start_ms = in->now_ms;
        bms->led_btn_active    = true;
        bms->led_btn_start_ms  = in->now_ms;
        if (bms->require_button_wake && (bms->state == BMS_STATE_IDLE)) {
            bms->wake_latched = true;
        }
    }
    if (!bms->btn_debounced) {
        bms->btn_reset_armed = true;
    }
    const bool btn_press_edge   = bms->btn_debounced && !prev_debounced;
    const bool btn_release_edge = !bms->btn_debounced && prev_debounced;

    /* ---------------- 2. Evaluate Live Faults ---------------- */
    uint32_t faults = BMS_FAULT_NONE;
    const uint32_t now = in->now_ms;

    /* AFE communication loss: already qualified by a 3-sample streak */
    uint32_t comm_fault = bms->active_faults & BMS_FAULT_AFE_COMM;
    if (!in->afe_comm_ok) {
        if (bms->comm_fail_streak < 255U) {
            bms->comm_fail_streak++;
        }
        if (bms->comm_fail_streak >= BMS_COMM_FAIL_LIMIT) {
            comm_fault = BMS_FAULT_AFE_COMM;
        }
    } else {
        bms->comm_fail_streak = 0U;
        comm_fault = BMS_FAULT_NONE;
    }
    faults |= comm_fault;

    /* Thermistor open/short faults (qualified 3 s / 1 s) */
    bool ntc_cell_bad = (in->cell_ntc_status != NTC_OK);
    bool ntc_fet_bad  = (in->fet_ntc_status != NTC_OK);
    qualify(&bms->qual[BMS_Q_NTC_CELL], ntc_cell_bad, !ntc_cell_bad, now,
            BMS_FAULT_QUAL_TRIP_MS, BMS_FAULT_QUAL_RECOVER_MS);
    qualify(&bms->qual[BMS_Q_NTC_FET], ntc_fet_bad, !ntc_fet_bad, now,
            BMS_FAULT_QUAL_TRIP_MS, BMS_FAULT_QUAL_RECOVER_MS);

    /* Thermal limits with hysteresis (only evaluated when the NTC reading is valid) */
    if (in->cell_ntc_status == NTC_OK) {
        bool fet_ok = (in->fet_ntc_status == NTC_OK);

        bool ot_dsg_trip = (in->cell_temp_dc >= BMS_OT_DSG_CELL_DC) ||
                           (fet_ok && (in->fet_temp_dc >= BMS_OT_DSG_FET_DC));
        bool ot_dsg_clr  = (in->cell_temp_dc <= BMS_OT_DSG_CELL_REC_DC) &&
                           fet_ok && (in->fet_temp_dc <= BMS_OT_DSG_FET_REC_DC);
        qualify(&bms->qual[BMS_Q_OT_DSG], ot_dsg_trip, ot_dsg_clr, now,
                BMS_FAULT_QUAL_TRIP_MS, BMS_FAULT_QUAL_RECOVER_MS);

        qualify(&bms->qual[BMS_Q_OT_CHG],
                in->cell_temp_dc >= BMS_OT_CHG_CELL_DC,
                in->cell_temp_dc <= BMS_OT_CHG_CELL_REC_DC, now,
                BMS_FAULT_QUAL_TRIP_MS, BMS_FAULT_QUAL_RECOVER_MS);

        qualify(&bms->qual[BMS_Q_UT_CHG],
                in->cell_temp_dc <= BMS_UT_CHG_CELL_DC,
                in->cell_temp_dc >= BMS_UT_CHG_CELL_REC_DC, now,
                BMS_FAULT_QUAL_TRIP_MS, BMS_FAULT_QUAL_RECOVER_MS);

        qualify(&bms->qual[BMS_Q_UT_DSG],
                in->cell_temp_dc <= BMS_UT_DSG_CELL_DC,
                in->cell_temp_dc >= BMS_UT_DSG_CELL_REC_DC, now,
                BMS_FAULT_QUAL_TRIP_MS, BMS_FAULT_QUAL_RECOVER_MS);
    } else if (in->fet_ntc_status == NTC_OK) {
        qualify(&bms->qual[BMS_Q_OT_DSG],
                in->fet_temp_dc >= BMS_OT_DSG_FET_DC,
                in->fet_temp_dc <= BMS_OT_DSG_FET_REC_DC, now,
                BMS_FAULT_QUAL_TRIP_MS, BMS_FAULT_QUAL_RECOVER_MS);
    }

    /* Cell voltage, imbalance, software OC & AFE hardware fault checks (only when AFE comm is OK) */
    uint16_t min_mv = 0U;
    uint16_t max_mv = 0U;
    uint16_t spread_mv = 0U;
    bool hw_ov = false;
    bool hw_uv = false;

    if (in->afe_comm_ok) {
        min_mv = in->cell_mv[0];
        max_mv = in->cell_mv[0];
        for (int i = 1; i < 10; i++) {
            if (in->cell_mv[i] < min_mv) {
                min_mv = in->cell_mv[i];
            }
            if (in->cell_mv[i] > max_mv) {
                max_mv = in->cell_mv[i];
            }
        }
        spread_mv = (uint16_t)(max_mv - min_mv);

        /* Software OV/UV: qualified. Hardware SYS_STAT OV/UV: immediate (below). */
        qualify(&bms->qual[BMS_Q_OV], max_mv >= BMS_OV_SOFT_MV, max_mv <= BMS_OV_RECOVER_MV, now,
                BMS_FAULT_QUAL_TRIP_MS, BMS_FAULT_QUAL_RECOVER_MS);
        qualify(&bms->qual[BMS_Q_UV], min_mv <= BMS_UV_SOFT_MV, min_mv >= BMS_UV_RECOVER_MV, now,
                BMS_FAULT_QUAL_TRIP_MS, BMS_FAULT_QUAL_RECOVER_MS);

        /* Severe imbalance -> latched fault (only after 3 s qualification) */
        bool imbal = spread_mv > BMS_IMBALANCE_FAULT_MV;
        qualify(&bms->qual[BMS_Q_IMBALANCE], imbal, !imbal, now,
                BMS_FAULT_QUAL_TRIP_MS, BMS_FAULT_QUAL_RECOVER_MS);

        /* Software OC (TI native sign: + = charge, - = discharge; see bms_core.h) */
        bool oc_chg = in->current_ma > BMS_OC_CHG_MA;
        qualify(&bms->qual[BMS_Q_OC_CHG], oc_chg, !oc_chg, now,
                BMS_FAULT_QUAL_TRIP_MS, BMS_FAULT_QUAL_RECOVER_MS);
        bool oc_dsg = in->current_ma < BMS_OC_DSG_MA;
        qualify(&bms->qual[BMS_Q_OC_DSG], oc_dsg, !oc_dsg, now,
                BMS_FAULT_QUAL_TRIP_MS, BMS_FAULT_QUAL_RECOVER_MS);

        hw_ov = (in->afe_sys_stat & BQ_STAT_OV) != 0U;
        hw_uv = (in->afe_sys_stat & BQ_STAT_UV) != 0U;

        /* AFE hardware severe faults (SCD, OCD, DEVICE_XREADY) -> immediate latched fault */
        uint8_t severe_afe = (uint8_t)(in->afe_sys_stat & (BQ_STAT_SCD | BQ_STAT_OCD | BQ_STAT_DEVICE_XREADY));
        if (severe_afe != 0U) {
            faults |= BMS_FAULT_AFE_HW;
        }
    }

    for (int i = 0; i < (int)BMS_Q_COUNT; i++) {
        if (bms->qual[i].active) {
            faults |= s_qual_bit[i];
        }
    }
    if (hw_ov) {
        faults |= BMS_FAULT_OV;
    }
    if (hw_uv) {
        faults |= BMS_FAULT_UV;
    }

    bms->active_faults = faults;

    /* Latch severe faults and request Sector 31 persistence */
    uint32_t new_latch = faults & (BMS_FAULT_IMBALANCE | BMS_FAULT_AFE_HW);
    if ((new_latch & ~bms->latched_faults) != 0UL) {
        bms->latched_faults |= new_latch;
        out->persist_latch_req = true;
    }

    /* ---------------- 3. State Machine Transitions ---------------- */
    if (bms->latched_faults != BMS_FAULT_NONE) {
        bms->state = BMS_STATE_FAULT_LATCHED;

        /* Deliberate 5-second continuous button hold to attempt fault reset */
        if (bms->btn_debounced && bms->btn_reset_armed &&
            ((uint32_t)(in->now_ms - bms->btn_hold_start_ms) >= BMS_RESET_HOLD_MS)) {
            bms->btn_reset_armed = false; /* Require release before another attempt */
            if (bms_core_live_health_ok(in)) {
                bms->latched_faults     = BMS_FAULT_NONE;
                bms->active_faults      = BMS_FAULT_NONE;
                memset(bms->qual, 0, sizeof(bms->qual));
                out->persist_clear_req  = true;
                out->clear_afe_stat_req = true;
                bms->state              = BMS_STATE_IDLE;
            }
        }
    } else if ((faults & BMS_CRITICAL_FAULTS) != 0UL) {
        bms->state = BMS_STATE_FAULT_RECOVERABLE;
    } else {
        switch (bms->state) {
            case BMS_STATE_INIT:
                if (in->afe_comm_ok) {
                    bms->state = BMS_STATE_IDLE;
                }
                break;

            case BMS_STATE_FAULT_RECOVERABLE:
                /* All critical faults cleared */
                bms->state = BMS_STATE_IDLE;
                break;

            case BMS_STATE_IDLE:
                if (in->afe_comm_ok && (min_mv >= BMS_FET_ENABLE_MIN_MV) &&
                    (!bms->require_button_wake || bms->wake_latched)) {
                    bms->state = BMS_STATE_ACTIVE;
                }
                break;

            case BMS_STATE_ACTIVE:
                /* Stay active until a fault trips (UV trips at 2750 mV) */
                break;

            case BMS_STATE_FAULT_LATCHED:
            default:
                bms->state = BMS_STATE_IDLE;
                break;
        }
    }

    /* v0.8 triple-press travel/storage sleep gesture (uses current fault/state) */
    {
        bool healthy = (bms->latched_faults == BMS_FAULT_NONE) &&
                       (bms->active_faults == BMS_FAULT_NONE) &&
                       ((bms->state == BMS_STATE_ACTIVE) || (bms->state == BMS_STATE_IDLE));
        travel_update(bms, in, btn_press_edge, btn_release_edge, healthy);
    }

    /* ---------------- 4. Compute FETs, Q12 Clamp & Balancer ---------------- */
    bool dsg_on = false;
    bool chg_on = false;

    if (bms->state == BMS_STATE_ACTIVE) {
        dsg_on = ((faults & BMS_FAULT_OC_DSG) == 0UL);
        chg_on = ((faults & BMS_CHG_ONLY_FAULTS) == 0UL);
    }

    /* GATE-DRIVE SAFETY INVARIANT:
     * PIO0_15 (Q12) is ALWAYS HIGH (clamp active) unless ACTIVE and DSG_ON!
     */
    bool q12_clamp = !((bms->state == BMS_STATE_ACTIVE) && dsg_on);

    /* v0.8 travel sleep: both FETs OFF and Q12 clamped -> 0 V at P+/P- blades. */
    if (bms->travel_sleep) {
        dsg_on    = false;
        chg_on    = false;
        q12_clamp = true;
    }

    /* Aggressive passive balancing allowed in ACTIVE or IDLE when AFE comm & NTCs are OK */
    bool allow_bal = in->afe_comm_ok &&
                     (in->cell_ntc_status == NTC_OK) &&
                     (in->fet_ntc_status == NTC_OK) &&
                     ((bms->state == BMS_STATE_ACTIVE) || (bms->state == BMS_STATE_IDLE)) &&
                     (bms->latched_faults == BMS_FAULT_NONE);

    /* v0.6 idle passive-balancing cap (BMS_IDLE_BAL_MAX_MS = 4 h).
     * Charger present, charging current, or real discharge current clears the cap
     * and the window timer, so charging always balances and each post-charge /
     * post-discharge idle period gets a fresh 4 h window. WKT / UART / button
     * wakes carry none of these, so they never clear idle_bal_expired. */
    bool bal_charging    = in->charger_present || (in->current_ma > BMS_CHG_DETECT_MA);
    bool bal_discharging = in->current_ma < -BMS_SLEEP_CURRENT_MA;
    bool bal_idle        = !bal_charging && !bal_discharging;
    if (!bal_idle) {
        bms->idle_bal_running = false;
        bms->idle_bal_expired = false;
    } else if (bms->idle_bal_running &&
               ((uint32_t)(now - bms->idle_bal_start_ms) >= BMS_IDLE_BAL_MAX_MS)) {
        /* Checked BEFORE balancer_update so cb1 = cb2 = 0 on the exact 4 h tick and
         * the balancer's eligible_mask / last_cb1 / last_cb2 are cleared. */
        bms->idle_bal_expired = true;
        bms->idle_bal_running = false;
    }
    if (bal_idle && bms->idle_bal_expired) {
        allow_bal = false;
    }
    if (bms->travel_sleep) {
        allow_bal = false; /* no balancing current paths / wake-keeping in travel sleep */
    }

    uint8_t cb1 = 0U, cb2 = 0U;
    balancer_update(&bms->balancer, in->cell_mv, in->current_ma,
                    in->cell_temp_dc, in->fet_temp_dc,
                    allow_bal, in->now_ms, &cb1, &cb2);

    if (bal_idle && !bms->idle_bal_expired) {
        if ((cb1 != 0U) || (cb2 != 0U) || (bms->balancer.eligible_mask != 0U)) {
            if (!bms->idle_bal_running) {
                bms->idle_bal_running  = true;
                bms->idle_bal_start_ms = now;
            }
        } else {
            /* Finished naturally (spread <= 10 mV) or not balancing: window idle,
             * idle_bal_expired stays false so the pack sleeps normally. */
            bms->idle_bal_running = false;
        }
    }

    /* ---------------- 5. LED display (stock-style fuel gauge) ----------------
     * Faults: per-fault 4-LED code (see bms_fault_led_pattern / table in bms_core.h),
     * blinking pattern/0x00 fast (200 ms) when LATCHED, slow (500 ms) when recoverable.
     * Otherwise: solid SoC bars for 2 s after boot, solid SoC bars for 4 s after a
     * button press, top bar blinking every 500 ms while charging, else OFF.
     */
    uint8_t leds = 0U;
    if ((bms->state == BMS_STATE_FAULT_LATCHED) || (bms->state == BMS_STATE_FAULT_RECOVERABLE)) {
        uint8_t pattern;
        bool blink;
        if (bms->state == BMS_STATE_FAULT_LATCHED) {
            uint32_t mask = (bms->latched_faults != BMS_FAULT_NONE) ? bms->latched_faults
                                                                    : bms->active_faults;
            pattern = bms_fault_led_pattern(mask);
            blink = ((in->now_ms / BMS_FAULT_LED_FAST_MS) & 1UL) != 0UL;
        } else {
            pattern = bms_fault_led_pattern(bms->active_faults);
            blink = ((in->now_ms / BMS_FAULT_LED_SLOW_MS) & 1UL) != 0UL;
        }
        leds = blink ? pattern : 0x00U;
        /* Show the fault code for 10 s after entering the fault (or after a button
         * press), then turn LEDs off so a faulted pack can Deep-Sleep on the shelf. */
        if (!bms->fault_led_prev) {
            bms->fault_led_start_ms = in->now_ms;
        }
        bms->fault_led_prev = true;
        if (bms->btn_debounced && !prev_debounced) {
            bms->fault_led_start_ms = in->now_ms;
        }
        if ((uint32_t)(in->now_ms - bms->fault_led_start_ms) >= BMS_FAULT_LED_SHOW_MS) {
            leds = 0x00U;
        }
    } else {
        bms->fault_led_prev = false;
        uint8_t soc = compute_soc_leds(min_mv);
        bool boot_show = (uint32_t)(in->now_ms - bms->led_boot_ms) < BMS_BOOT_LED_MS;
        bool btn_show  = bms->led_btn_active &&
                         ((uint32_t)(in->now_ms - bms->led_btn_start_ms) < BMS_BTN_LED_MS);
        if (bms->led_btn_active && !btn_show) {
            bms->led_btn_active = false;
        }
        if (boot_show || btn_show) {
            leds = soc;
        } else if (in->current_ma > BMS_CHG_DETECT_MA) {
            leds = charging_leds(soc, in->now_ms);
        } else {
            leds = 0x00U;
        }
    }

    /* v0.8 travel-sleep entry confirmation overrides the normal display:
     * all 4 LEDs ON 150 ms, OFF 150 ms, ON 150 ms, OFF 150 ms (600 ms), then OFF. */
    if (bms->travel_sleep) {
        uint32_t el = (uint32_t)(in->now_ms - bms->travel_led_start_ms);
        if (el < BMS_TRAVEL_LED_CONFIRM_MS) {
            leds = (((el / BMS_TRAVEL_LED_STEP_MS) & 1UL) == 0UL) ? 0x0FU : 0x00U;
        } else {
            leds = 0x00U;
        }
        bms->led_btn_active = false;
    }

    out->state            = bms->state;
    out->active_faults    = bms->active_faults;
    out->latched_faults   = bms->latched_faults;
    out->chg_on           = chg_on;
    out->dsg_on           = dsg_on;
    out->q12_clamp_active = q12_clamp;
    out->cellbal1         = cb1;
    out->cellbal2         = cb2;
    out->led_mask         = leds;
    out->travel_sleep     = bms->travel_sleep;
}

/* Deep-Sleep eligibility (see bms_core.h). */
bool bms_can_enter_sleep(const bms_sleep_inputs_t *s)
{
    int32_t i = s->current_ma;
    if (i < 0) {
        i = (i == INT32_MIN) ? INT32_MAX : -i;
    }
    if (!s->afe_ready) {
        return false; /* cannot safely disable CC / trust ALERT wake without the AFE */
    }
    if (i > BMS_SLEEP_CURRENT_MA) {
        return false;
    }
    if (s->charger_present || s->tool_sense_active || s->button_pressed) {
        return false;
    }
    if (s->led_mask != 0U) {
        return false; /* boot/button SoC display, charging blink, or fault code showing */
    }
    if ((s->cellbal1 != 0U) || (s->cellbal2 != 0U)) {
        return false; /* stay awake until passive balancing finishes (<= 10 mV) */
    }
    /* v0.8 travel sleep: skip the idle delay once the entry LED confirmation is
     * done (led_mask == 0) and the button is released; WKT wakes then return to
     * Power-Down as soon as a fresh CC sample is available. */
    if (!s->travel_sleep &&
        ((uint32_t)(s->now_ms - s->last_activity_ms) < BMS_SLEEP_IDLE_MS)) {
        return false;
    }
    if (s->woke_from_sleep &&
        ((uint32_t)(s->now_ms - s->wake_ms) < BMS_SLEEP_WAKE_SETTLE_MS)) {
        return false; /* let a fresh coulomb-counter sample complete after waking */
    }
    return true;
}
