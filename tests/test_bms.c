/*
 * Host-side unit test suite for Ryobi 40V OP40605 V1.4 clean-room open BMS.
 */

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "bq76930.h"
#include "ntc.h"
#include "balancer.h"
#include "bms_core.h"
#include "ryobi_proto.h"

static int g_tests_passed = 0;

#define RUN_TEST(fn) do {     fn();     g_tests_passed++;     printf("  [PASS] %s\n", #fn); } while (0)

/* ---------------- 1. BQ76930 CRC-8 & Math Tests ---------------- */

static void test_bq76930_crc8(void)
{
    /* Single-byte and multi-byte CRC-8 (poly 0x07, init 0x00) */
    const uint8_t d1[1] = { 0x00U };
    assert(bq76930_crc8(d1, 1U) == 0x00U);

    const uint8_t d2[1] = { 0x01U };
    assert(bq76930_crc8(d2, 1U) == 0x07U);

    /* Write SYS_CTRL2 (reg 0x05) = 0x43 to addr 0x08 (write byte 0x10) */
    const uint8_t frame[3] = { 0x10U, 0x05U, 0x43U };
    uint8_t c = bq76930_crc8(frame, 3U);
    /* Verify deterministic & detects single-bit corruption */
    const uint8_t frame_bad[3] = { 0x10U, 0x05U, 0x42U };
    assert(bq76930_crc8(frame_bad, 3U) != c);

    /* Known standard CRC-8/SMBUS check value: "123456789" -> 0xF4 */
    const uint8_t check[9] = { '1','2','3','4','5','6','7','8','9' };
    assert(bq76930_crc8(check, 9U) == 0xF4U);
}

static void test_bq76930_conversions(void)
{
    /* ADCGAIN1=0x08 (bits 3:2 = 0b10), ADCGAIN2=0xA0 (bits 7:5 = 0b101) -> 365 + 21 = 386 uV */
    uint16_t gain = bq76930_decode_gain_uv(0x08U, 0xA0U);
    assert(gain == 386U);

    /* Cell voltage: ADC = 10000, gain = 380 uV, offset = +15 mV -> 3800 + 15 = 3815 mV */
    assert(bq76930_adc_to_cell_mv(10000U, 380U, 15) == 3815U);

    /* Cell voltage with negative offset: ADC = 10000, gain = 380 uV, offset = -10 mV -> 3790 mV */
    assert(bq76930_adc_to_cell_mv(10000U, 380U, -10) == 3790U);

    /* Pack voltage: ADC = 26316, gain = 380 uV, offset = 0 -> ~40000 mV */
    uint32_t vpack = bq76930_adc_to_pack_mv(26316U, 380U, 0);
    assert((vpack >= 39995UL) && (vpack <= 40005UL));

    /* Coulomb Counter: 8.44 uV/LSB across 2000 uOhm (2 mOhm) shunt:
     * +1000 LSB -> +8.44 mV -> +4220 mA; -50 LSB -> -211 mA */
    assert(bq76930_cc_to_ma(1000, 2000) == 4220);
    assert(bq76930_cc_to_ma(-50, 2000) == -211);

    /* OV_TRIP / UV_TRIP round-trip check */
    uint8_t ov = bq76930_calc_ov_trip(4250U, 380U, 0);
    uint16_t ov_adc = (uint16_t)(0x2008U | ((uint16_t)ov << 4));
    uint16_t ov_mv  = bq76930_adc_to_cell_mv(ov_adc, 380U, 0);
    assert((ov_mv >= 4240U) && (ov_mv <= 4260U));

    uint8_t uv = bq76930_calc_uv_trip(2500U, 380U, 0);
    uint16_t uv_adc = (uint16_t)(0x1000U | ((uint16_t)uv << 4));
    uint16_t uv_mv  = bq76930_adc_to_cell_mv(uv_adc, 380U, 0);
    assert((uv_mv >= 2490U) && (uv_mv <= 2510U));
}

/* ---------------- 2. NTC Conversion & Fault Detection Tests ---------------- */

static void test_ntc_lookup_and_faults(void)
{
    int16_t dc = 0;

    /* B25/85 = 3435 K, 10k NTC + 10k pull-up. Expected ADC from the beta equation:
     * -40 C 3936, -20 C 3627, 0 C 3037, 15 C 2451, 25 C 2048, 45 C 1337,
     * 55 C 1059, 70 C 740, 100 C 368, 120 C 238. Tolerance +/-5 dC (0.5 C). */
    static const struct { uint16_t adc; int16_t dc; } pts[] = {
        { 3936U, -400 }, { 3627U, -200 }, { 3037U, 0 }, { 2451U, 150 }, { 2048U, 250 },
        { 1337U, 450 }, { 1059U, 550 }, { 740U, 700 }, { 368U, 1000 }, { 238U, 1200 },
    };
    for (unsigned int i = 0; i < sizeof(pts) / sizeof(pts[0]); i++) {
        assert(ntc_adc_to_deci_c(pts[i].adc, &dc) == NTC_OK);
        (void)0; /* adc=%u */
        assert((dc >= pts[i].dc - 5) && (dc <= pts[i].dc + 5));
    }

    /* Bench reading: RT1 ADC = 2100 -> ~23.7 C */
    assert(ntc_adc_to_deci_c(2100U, &dc) == NTC_OK);
    assert((dc >= 232) && (dc <= 242));

    /* The old B=3950 table read ~60 C at ADC 815; B=3435 reads cooler (~66 C) */
    assert(ntc_adc_to_deci_c(815U, &dc) == NTC_OK);
    assert((dc >= 650) && (dc <= 670));

    /* Shorted to GND */
    assert(ntc_adc_to_deci_c(50U, &dc) == NTC_FAULT_SHORT);

    /* Open circuit */
    assert(ntc_adc_to_deci_c(4050U, &dc) == NTC_FAULT_OPEN);
}

/* ---------------- 3. Aggressive Non-Adjacent Balancer Tests ---------------- */

static void test_balancer_non_adjacent_and_alternating(void)
{
    balancer_t bal;
    balancer_init(&bal);

    /* All cells except cell 5 (idx 4) and cell 10 (idx 9) are high -> many adjacent eligible! */
    uint16_t cells[10] = {
        4050, 4045, 4040, 4035, 4000, /* Group 1: cells 1..4 all >= min+35 */
        4060, 4055, 4050, 4045, 4000  /* Group 2: cells 6..9 all >= min+45 */
    };
    uint8_t cb1 = 0U, cb2 = 0U;

    /* Window 0: must pick highest non-adjacent cells (idx 0 & idx 2 in both groups) */
    balancer_update(&bal, cells, 0, 250, 250, true, 0UL, &cb1, &cb2);
    assert((cb1 & (cb1 << 1)) == 0U);
    assert((cb2 & (cb2 << 1)) == 0U);
    assert(cb1 == ((1U << 0) | (1U << 2))); /* Cells 1 & 3 */
    assert(cb2 == ((1U << 0) | (1U << 2))); /* Cells 6 & 8 */

    /* Window 1 (+10 s): alternates to previously blocked adjacent eligible cells (idx 1 & idx 3) */
    balancer_update(&bal, cells, 0, 250, 250, true, BAL_WINDOW_MS + 100UL, &cb1, &cb2);
    assert((cb1 & (cb1 << 1)) == 0U);
    assert((cb2 & (cb2 << 1)) == 0U);
    assert(cb1 == ((1U << 1) | (1U << 3))); /* Cells 2 & 4 */
    assert(cb2 == ((1U << 1) | (1U << 3))); /* Cells 7 & 9 */
}

static void test_balancer_gates_and_hysteresis(void)
{
    balancer_t bal;
    balancer_init(&bal);

    uint16_t cells[10] = {
        3520, 3500, 3500, 3500, 3500,
        3500, 3500, 3500, 3500, 3500
    };
    uint8_t cb1 = 0U, cb2 = 0U;

    /* Starts at +20 mV (>= 15 mV) */
    balancer_update(&bal, cells, 0, 250, 250, true, 0UL, &cb1, &cb2);
    assert(cb1 == 0x01U);

    /* Hysteresis: stays ON at +12 mV (> 10 mV) */
    cells[0] = 3512U;
    balancer_update(&bal, cells, 0, 250, 250, true, 500UL, &cb1, &cb2);
    assert(cb1 == 0x01U);

    /* Stops at +10 mV (<= 10 mV) */
    cells[0] = 3510U;
    balancer_update(&bal, cells, 0, 250, 250, true, 1000UL, &cb1, &cb2);
    assert(cb1 == 0x00U);

    /* Thermal cutoff: >50 C cell temp disables balancing */
    cells[0] = 3530U;
    balancer_update(&bal, cells, 0, 510, 300, true, 1500UL, &cb1, &cb2);
    assert(cb1 == 0x00U);

    /* Thermal cutoff: >60 C MOSFET temp disables balancing */
    balancer_update(&bal, cells, 0, 300, 610, true, 2000UL, &cb1, &cb2);
    assert(cb1 == 0x00U);

    /* Discharge load cutoff: -1000 mA disables balancing */
    balancer_update(&bal, cells, -1000, 250, 250, true, 2500UL, &cb1, &cb2);
    assert(cb1 == 0x00U);

    /* Low cell floor: <3400 mV disables balancing */
    for (int i = 0; i < 10; i++) {
        cells[i] = 3350U;
    }
    cells[0] = 3390U;
    balancer_update(&bal, cells, 0, 250, 250, true, 3000UL, &cb1, &cb2);
    assert(cb1 == 0x00U);
}

/* Run the 50 ms control loop from in->now_ms until (and including) end_ms. */
static void run_until(bms_core_t *bms, bms_inputs_t *in, bms_outputs_t *out, uint32_t end_ms)
{
    bms_core_step(bms, in, out); /* evaluate inputs at the current time first */
    while (in->now_ms < end_ms) {
        in->now_ms += 50UL;
        if (in->now_ms > end_ms) {
            in->now_ms = end_ms;
        }
        bms_core_step(bms, in, out);
    }
}

/* ---------------- 4. BMS Core State Machine & Safety Tests ---------------- */

static bms_inputs_t make_healthy_inputs(uint32_t now_ms, uint16_t cell_mv)
{
    bms_inputs_t in;
    memset(&in, 0, sizeof(in));
    in.now_ms          = now_ms;
    in.afe_comm_ok     = true;
    in.afe_sys_stat    = 0x00U;
    in.current_ma      = 0;
    in.cell_ntc_status = NTC_OK;
    in.cell_temp_dc    = 230; /* 23.0 C */
    in.fet_ntc_status  = NTC_OK;
    in.fet_temp_dc     = 230;
    in.button_pressed  = false;
    for (int i = 0; i < 10; i++) {
        in.cell_mv[i] = cell_mv;
    }
    return in;
}

static void assert_q12_invariant(const bms_outputs_t *out)
{
    if ((out->state == BMS_STATE_ACTIVE) && out->dsg_on) {
        assert(out->q12_clamp_active == false);
    } else {
        assert(out->q12_clamp_active == true);
    }
}

static void test_bms_3200mv_gate_and_q12_invariant(void)
{
    bms_core_t bms;
    bms_outputs_t out;
    bms_core_init(&bms, false, BMS_FAULT_NONE);

    /* Boot at 3150 mV -> moves INIT -> IDLE, must NOT enter ACTIVE, Q12 clamped HIGH */
    bms_inputs_t in = make_healthy_inputs(50UL, 3150U);
    bms_core_step(&bms, &in, &out);
    assert(out.state == BMS_STATE_IDLE);
    assert(!out.dsg_on && !out.chg_on);
    assert_q12_invariant(&out);

    bms_core_step(&bms, &in, &out);
    assert(out.state == BMS_STATE_IDLE);
    assert_q12_invariant(&out);

    /* Rise to 3200 mV -> enters ACTIVE, CHG+DSG ON, Q12 released LOW */
    in = make_healthy_inputs(100UL, 3200U);
    bms_core_step(&bms, &in, &out);
    assert(out.state == BMS_STATE_ACTIVE);
    assert(out.dsg_on && out.chg_on);
    assert_q12_invariant(&out);

    /* Sag to 3000 mV while ACTIVE -> stays ACTIVE (above 2750 mV soft UV) */
    in = make_healthy_inputs(150UL, 3000U);
    bms_core_step(&bms, &in, &out);
    assert(out.state == BMS_STATE_ACTIVE);
    assert_q12_invariant(&out);

    /* Drop to 2740 mV -> software UV must persist 3 s before tripping */
    in = make_healthy_inputs(200UL, 2740U);
    bms_core_step(&bms, &in, &out);
    assert(out.state == BMS_STATE_ACTIVE);
    assert((out.active_faults & BMS_FAULT_UV) == 0UL);
    run_until(&bms, &in, &out, 3150UL);
    assert((out.active_faults & BMS_FAULT_UV) == 0UL); /* 2950 ms: not yet */
    run_until(&bms, &in, &out, 3200UL);
    assert(out.state == BMS_STATE_FAULT_RECOVERABLE);
    assert((out.active_faults & BMS_FAULT_UV) != 0UL);
    assert(!out.dsg_on && !out.chg_on);
    assert_q12_invariant(&out);
}

static void test_bms_ov_ot_ut_protections(void)
{
    bms_core_t bms;
    bms_outputs_t out;
    bms_core_init(&bms, false, BMS_FAULT_NONE);

    bms_inputs_t in = make_healthy_inputs(50UL, 4000U);
    bms_core_step(&bms, &in, &out); /* INIT -> IDLE */
    in.now_ms = 100UL;
    bms_core_step(&bms, &in, &out); /* IDLE -> ACTIVE */
    assert(out.state == BMS_STATE_ACTIVE);

    /* OT Charge (46 C): after 3 s qualification inhibits CHG_ON only; DSG_ON remains */
    in.cell_temp_dc = 460;
    run_until(&bms, &in, &out, 3000UL);
    assert((out.active_faults & BMS_FAULT_OT_CHG) == 0UL);
    run_until(&bms, &in, &out, 3100UL);
    assert(out.state == BMS_STATE_ACTIVE);
    assert((out.active_faults & BMS_FAULT_OT_CHG) != 0UL);
    assert(!out.chg_on && out.dsg_on);
    assert_q12_invariant(&out);

    /* OT Discharge (61 C): after 3 s cuts ALL FETs and clamps Q12 HIGH */
    in.cell_temp_dc = 610;
    run_until(&bms, &in, &out, 6000UL);
    assert((out.active_faults & BMS_FAULT_OT_DSG) == 0UL);
    run_until(&bms, &in, &out, 6150UL);
    assert(out.state == BMS_STATE_FAULT_RECOVERABLE);
    assert((out.active_faults & BMS_FAULT_OT_DSG) != 0UL);
    assert(!out.chg_on && !out.dsg_on);
    assert_q12_invariant(&out);

    /* Cool back down to 25 C -> recovers after 1 s healthy, then IDLE -> ACTIVE */
    in.cell_temp_dc = 250;
    run_until(&bms, &in, &out, 7050UL);
    assert((out.active_faults & (BMS_FAULT_OT_DSG | BMS_FAULT_OT_CHG)) != 0UL);
    run_until(&bms, &in, &out, 7200UL);
    assert((out.active_faults & (BMS_FAULT_OT_DSG | BMS_FAULT_OT_CHG)) == 0UL);
    assert(out.state == BMS_STATE_ACTIVE); /* IDLE on recovery step, ACTIVE next 50 ms step */

    /* UT Charge (-1 C): after 3 s inhibits CHG_ON only */
    in.cell_temp_dc = -10;
    run_until(&bms, &in, &out, 10300UL);
    assert(out.state == BMS_STATE_ACTIVE);
    assert((out.active_faults & BMS_FAULT_UT_CHG) != 0UL);
    assert(!out.chg_on && out.dsg_on);

    /* UT Discharge (-16 C): after 3 s cuts ALL FETs and clamps Q12 HIGH */
    in.cell_temp_dc = -160;
    run_until(&bms, &in, &out, 13400UL);
    assert(out.state == BMS_STATE_FAULT_RECOVERABLE);
    assert((out.active_faults & BMS_FAULT_UT_DSG) != 0UL);
    assert(!out.chg_on && !out.dsg_on);
    assert_q12_invariant(&out);

    /* Fresh pack: software OV trip (4225 mV) after 3 s */
    bms_core_init(&bms, false, BMS_FAULT_NONE);
    in = make_healthy_inputs(20000UL, 4000U);
    bms_core_step(&bms, &in, &out); /* -> IDLE */
    run_until(&bms, &in, &out, 20050UL); /* -> ACTIVE */
    in.cell_mv[3] = 4225U;
    run_until(&bms, &in, &out, 23000UL);
    assert((out.active_faults & BMS_FAULT_OV) == 0UL);
    run_until(&bms, &in, &out, 23100UL);
    assert(out.state == BMS_STATE_FAULT_RECOVERABLE);
    assert((out.active_faults & BMS_FAULT_OV) != 0UL);
    assert_q12_invariant(&out);

    /* Hardware BQ76930 SYS_STAT OV / UV act immediately (0 ms qualification) */
    bms_core_init(&bms, false, BMS_FAULT_NONE);
    in = make_healthy_inputs(30000UL, 4000U);
    bms_core_step(&bms, &in, &out);
    in.afe_sys_stat = BQ_STAT_OV;
    in.now_ms = 30050UL;
    bms_core_step(&bms, &in, &out);
    assert((out.active_faults & BMS_FAULT_OV) != 0UL);
    assert(out.state == BMS_STATE_FAULT_RECOVERABLE);

    bms_core_init(&bms, false, BMS_FAULT_NONE);
    in = make_healthy_inputs(40000UL, 4000U);
    bms_core_step(&bms, &in, &out);
    in.afe_sys_stat = BQ_STAT_UV;
    in.now_ms = 40050UL;
    bms_core_step(&bms, &in, &out);
    assert((out.active_faults & BMS_FAULT_UV) != 0UL);

    /* Hardware SCD/OCD -> AFE_HW immediate and latched */
    bms_core_init(&bms, false, BMS_FAULT_NONE);
    in = make_healthy_inputs(50000UL, 4000U);
    bms_core_step(&bms, &in, &out);
    in.afe_sys_stat = BQ_STAT_SCD;
    in.now_ms = 50050UL;
    bms_core_step(&bms, &in, &out);
    assert(out.state == BMS_STATE_FAULT_LATCHED);
    assert(out.persist_latch_req);
}

static void test_bms_5s_button_hold_fault_reset(void)
{
    bms_core_t bms;
    bms_outputs_t out;
    /* Boot with a latched AFE HW fault from Sector 31 */
    bms_core_init(&bms, false, BMS_FAULT_AFE_HW);

    /* Case A: Pack still has a low cell (2950 mV < 3000 mV, spread 200 mV) -> 5 s hold MUST REFUSE to clear! */
    bms_inputs_t in = make_healthy_inputs(0UL, 3150U);
    in.cell_mv[2]     = 2950U;
    in.button_pressed = true;

    bms_core_step(&bms, &in, &out); /* raw edge at t=0 */
    in.now_ms = 60UL;
    bms_core_step(&bms, &in, &out); /* debounced pressed at t=60 */
    in.now_ms = 5200UL;
    bms_core_step(&bms, &in, &out); /* >5000 ms hold while cell 3 is 2800 mV */
    assert(out.state == BMS_STATE_FAULT_LATCHED);
    assert(out.latched_faults == BMS_FAULT_AFE_HW);
    assert(!out.persist_clear_req);
    assert_q12_invariant(&out);

    /* Release button to re-arm */
    in.button_pressed = false;
    in.now_ms = 5300UL;
    bms_core_step(&bms, &in, &out);
    in.now_ms = 5400UL;
    bms_core_step(&bms, &in, &out);

    /* Case B: Pack is still too hot (48 C) -> 5 s hold MUST REFUSE to clear! */
    for (int i = 0; i < 10; i++) {
        in.cell_mv[i] = 3800U;
    }
    in.cell_temp_dc   = 480;
    in.button_pressed = true;
    in.now_ms = 6000UL;
    bms_core_step(&bms, &in, &out);
    in.now_ms = 6060UL;
    bms_core_step(&bms, &in, &out);
    in.now_ms = 11200UL;
    bms_core_step(&bms, &in, &out);
    assert(out.state == BMS_STATE_FAULT_LATCHED);
    assert(!out.persist_clear_req);

    /* Release button */
    in.button_pressed = false;
    in.now_ms = 11300UL;
    bms_core_step(&bms, &in, &out);
    in.now_ms = 11400UL;
    bms_core_step(&bms, &in, &out);

    /* Case C: All live health checks pass -> short hold (4.5 s) does NOT clear; 5.0 s DOES clear! */
    in.cell_temp_dc   = 230;
    in.button_pressed = true;
    in.now_ms = 12000UL;
    bms_core_step(&bms, &in, &out);
    in.now_ms = 12060UL;
    bms_core_step(&bms, &in, &out);

    /* 4.5 s hold -> still latched */
    in.now_ms = 16560UL;
    bms_core_step(&bms, &in, &out);
    assert(out.state == BMS_STATE_FAULT_LATCHED);

    /* 5.0 s hold -> clears latched fault, requests Sector 31 clear & AFE SYS_STAT clear */
    in.now_ms = 17100UL;
    bms_core_step(&bms, &in, &out);
    assert(out.state == BMS_STATE_IDLE);
    assert(out.latched_faults == BMS_FAULT_NONE);
    assert(out.persist_clear_req == true);
    assert(out.clear_afe_stat_req == true);
    assert_q12_invariant(&out);
}

static void test_bms_button_wake_variant(void)
{
    bms_core_t bms;
    bms_outputs_t out;
    bms_core_init(&bms, true, BMS_FAULT_NONE);

    /* Healthy pack at 3900 mV stays IDLE until button is pressed */
    bms_inputs_t in = make_healthy_inputs(50UL, 3900U);
    bms_core_step(&bms, &in, &out); /* INIT -> IDLE */
    assert(out.state == BMS_STATE_IDLE);
    in.now_ms = 100UL;
    bms_core_step(&bms, &in, &out); /* stays IDLE */
    assert(out.state == BMS_STATE_IDLE);
    assert_q12_invariant(&out);

    /* Debounced button press wakes pack to ACTIVE */
    in.button_pressed = true;
    in.now_ms = 150UL;
    bms_core_step(&bms, &in, &out);
    in.now_ms = 210UL;
    bms_core_step(&bms, &in, &out);
    assert(out.state == BMS_STATE_ACTIVE);
    assert(out.dsg_on && out.chg_on);
    assert_q12_invariant(&out);
}


/* ---------------- 5. v2: Debounce, Software OC, LED behavior ---------------- */

static void boot_to_active(bms_core_t *bms, bms_inputs_t *in, bms_outputs_t *out, uint32_t t0)
{
    bms_core_init(bms, false, BMS_FAULT_NONE);
    *in = make_healthy_inputs(t0, 3900U);
    bms_core_step(bms, in, out);
    in->now_ms = t0 + 50UL;
    bms_core_step(bms, in, out);
    assert(out->state == BMS_STATE_ACTIVE);
}

static void test_bms_imbalance_glitch_does_not_latch(void)
{
    bms_core_t bms;
    bms_outputs_t out;
    bms_inputs_t in;
    boot_to_active(&bms, &in, &out, 0UL);

    /* One-sample imbalance glitch (spread 600 mV) */
    in.now_ms = 1000UL;
    in.cell_mv[4] = 3300U;
    bms_core_step(&bms, &in, &out);
    in.cell_mv[4] = 3900U;
    run_until(&bms, &in, &out, 6000UL);
    assert((out.active_faults & BMS_FAULT_IMBALANCE) == 0UL);
    assert(out.latched_faults == BMS_FAULT_NONE);
    assert(out.state == BMS_STATE_ACTIVE);

    /* 2.9 s imbalance then clear -> still no latch */
    in.cell_mv[4] = 3300U;
    uint32_t t = in.now_ms;
    run_until(&bms, &in, &out, t + 2900UL);
    in.cell_mv[4] = 3900U;
    run_until(&bms, &in, &out, t + 6000UL);
    assert(out.latched_faults == BMS_FAULT_NONE);

    /* Persistent imbalance >= 3 s -> qualified and latched to Sector 31 */
    in.cell_mv[4] = 3300U;
    t = in.now_ms;
    run_until(&bms, &in, &out, t + 2950UL);
    assert(out.latched_faults == BMS_FAULT_NONE);
    run_until(&bms, &in, &out, t + 3000UL);
    assert((out.latched_faults & BMS_FAULT_IMBALANCE) != 0UL);
    assert(out.persist_latch_req);
    assert(out.state == BMS_STATE_FAULT_LATCHED);
    assert_q12_invariant(&out);
}

static void test_bms_software_oc_chg_and_dsg(void)
{
    bms_core_t bms;
    bms_outputs_t out;
    bms_inputs_t in;

    /* Charge OC: +10.5 A for 3 s -> OC_CHG, CHG FET off, DSG stays on */
    boot_to_active(&bms, &in, &out, 0UL);
    in.current_ma = 10500;
    run_until(&bms, &in, &out, 3000UL);
    assert((out.active_faults & BMS_FAULT_OC_CHG) == 0UL);
    run_until(&bms, &in, &out, 3050UL);
    assert((out.active_faults & BMS_FAULT_OC_CHG) != 0UL);
    assert(!out.chg_on && out.dsg_on);
    assert(out.state == BMS_STATE_ACTIVE);
    assert_q12_invariant(&out);

    /* Brief dip below threshold resets nothing if <1 s; recovery needs 1 s below */
    in.current_ma = 2000;
    run_until(&bms, &in, &out, 3950UL);
    assert((out.active_faults & BMS_FAULT_OC_CHG) != 0UL);
    run_until(&bms, &in, &out, 4050UL);
    assert((out.active_faults & BMS_FAULT_OC_CHG) == 0UL);
    assert(out.chg_on);

    /* Charge OC glitch of 1 s does not trip */
    in.current_ma = 12000;
    run_until(&bms, &in, &out, 5050UL);
    in.current_ma = 0;
    run_until(&bms, &in, &out, 9000UL);
    assert((out.active_faults & BMS_FAULT_OC_CHG) == 0UL);

    /* Discharge OC: -56 A for 3 s -> OC_DSG, DSG off, Q12 clamp engaged */
    boot_to_active(&bms, &in, &out, 0UL);
    in.current_ma = -56000;
    run_until(&bms, &in, &out, 3000UL);
    assert((out.active_faults & BMS_FAULT_OC_DSG) == 0UL);
    run_until(&bms, &in, &out, 3050UL);
    assert((out.active_faults & BMS_FAULT_OC_DSG) != 0UL);
    assert(!out.dsg_on);
    assert(out.q12_clamp_active);
    assert(out.state == BMS_STATE_FAULT_RECOVERABLE);
    assert_q12_invariant(&out);

    /* -50 A is below the -55 A limit: recovers after 1 s */
    in.current_ma = -50000;
    run_until(&bms, &in, &out, 3950UL);
    assert((out.active_faults & BMS_FAULT_OC_DSG) != 0UL);
    run_until(&bms, &in, &out, 4100UL);
    assert((out.active_faults & BMS_FAULT_OC_DSG) == 0UL);
    run_until(&bms, &in, &out, 4200UL);
    assert(out.state == BMS_STATE_ACTIVE);
    assert(out.dsg_on && !out.q12_clamp_active);

    /* Moderate discharge (-20 A) never trips */
    in.current_ma = -20000;
    run_until(&bms, &in, &out, 12000UL);
    assert(out.active_faults == BMS_FAULT_NONE);
}

static void test_bms_led_boot_button_and_charging(void)
{
    bms_core_t bms;
    bms_outputs_t out;
    bms_inputs_t in;
    boot_to_active(&bms, &in, &out, 0UL);

    /* Boot: solid SoC bars (3900 mV -> 3 bars) for 2 s */
    assert(out.led_mask == 0x07U);
    run_until(&bms, &in, &out, 1950UL);
    assert(out.led_mask == 0x07U);
    run_until(&bms, &in, &out, 2000UL);
    assert(out.led_mask == 0x00U); /* OFF at rest */
    run_until(&bms, &in, &out, 5000UL);
    assert(out.led_mask == 0x00U);

    /* Button press (debounced) -> solid SoC for 4 s, then OFF */
    in.button_pressed = true;
    bms_core_step(&bms, &in, &out);          /* raw edge at 5050 */
    run_until(&bms, &in, &out, 5100UL);      /* debounced press at 5100 */
    assert(out.led_mask == 0x07U);
    in.button_pressed = false;
    run_until(&bms, &in, &out, 9000UL);
    assert(out.led_mask == 0x07U);           /* 3950 ms after debounced press (5050) */
    run_until(&bms, &in, &out, 9050UL);
    assert(out.led_mask == 0x00U);           /* 4000 ms -> OFF */

    /* Short glitch on button (< debounce) does not light LEDs */
    in.button_pressed = true;
    in.now_ms += 50UL;
    bms_core_step(&bms, &in, &out);
    in.button_pressed = false;
    run_until(&bms, &in, &out, in.now_ms + 200UL);
    assert(out.led_mask == 0x00U);

    /* Charging (+1 A): top bar (LED3 = 0x04) blinks with 500 ms half-period */
    in.current_ma = 1000;
    bool seen_on = false, seen_off = false;
    for (int i = 0; i < 40; i++) {
        in.now_ms += 50UL;
        bms_core_step(&bms, &in, &out);
        if (out.led_mask == 0x07U) {
            seen_on = true;
        } else if (out.led_mask == 0x03U) {
            seen_off = true;
        } else {
            assert(!"unexpected LED pattern while charging");
        }
    }
    assert(seen_on && seen_off);

    /* Discharge (-1 A) is not charging: LEDs stay OFF */
    in.current_ma = -1000;
    for (int i = 0; i < 40; i++) {
        in.now_ms += 50UL;
        bms_core_step(&bms, &in, &out);
        assert(out.led_mask == 0x00U);
    }
}

static void test_bms_fault_led_code_table(void)
{
    /* No fault -> all off */
    assert(bms_fault_led_pattern(BMS_FAULT_NONE) == 0x00U);

    /* Every category */
    assert(bms_fault_led_pattern(BMS_FAULT_UV) == 0x01U);                              /* LED1 */
    assert(bms_fault_led_pattern(BMS_FAULT_OV) == 0x08U);                              /* LED4 */
    assert(bms_fault_led_pattern(BMS_FAULT_UT_CHG) == 0x02U);                          /* LED2 */
    assert(bms_fault_led_pattern(BMS_FAULT_UT_DSG) == 0x02U);
    assert(bms_fault_led_pattern(BMS_FAULT_UT_CHG | BMS_FAULT_UT_DSG) == 0x02U);
    assert(bms_fault_led_pattern(BMS_FAULT_OT_CHG) == 0x04U);                          /* LED3 */
    assert(bms_fault_led_pattern(BMS_FAULT_OT_DSG) == 0x04U);
    assert(bms_fault_led_pattern(BMS_FAULT_OC_DSG) == 0x03U);                          /* LED1+2 */
    assert(bms_fault_led_pattern(BMS_FAULT_OC_CHG) == 0x03U);
    assert(bms_fault_led_pattern(BMS_FAULT_IMBALANCE) == 0x09U);                       /* LED1+4 */
    assert(bms_fault_led_pattern(BMS_FAULT_NTC_CELL) == 0x06U);                        /* LED2+3 */
    assert(bms_fault_led_pattern(BMS_FAULT_NTC_FET) == 0x06U);
    assert(bms_fault_led_pattern(BMS_FAULT_AFE_COMM) == 0x0FU);                        /* all 4 */
    assert(bms_fault_led_pattern(BMS_FAULT_AFE_HW) == 0x0FU);

    /* Unknown non-zero bit -> all 4 */
    assert(bms_fault_led_pattern(1UL << 20) == 0x0FU);
    assert(bms_fault_led_pattern(0x80000000UL) == 0x0FU);

    /* Priority order: each row beats every lower row */
    const uint32_t afe  = BMS_FAULT_AFE_COMM;
    const uint32_t ntc  = BMS_FAULT_NTC_CELL;
    const uint32_t imb  = BMS_FAULT_IMBALANCE;
    const uint32_t oc   = BMS_FAULT_OC_DSG;
    const uint32_t ot   = BMS_FAULT_OT_DSG;
    const uint32_t ut   = BMS_FAULT_UT_DSG;
    const uint32_t ov   = BMS_FAULT_OV;
    const uint32_t uv   = BMS_FAULT_UV;
    assert(bms_fault_led_pattern(afe | ntc | imb | oc | ot | ut | ov | uv) == 0x0FU);
    assert(bms_fault_led_pattern(BMS_FAULT_AFE_HW | ntc | oc) == 0x0FU);
    assert(bms_fault_led_pattern(ntc | imb | oc | ot | ut | ov | uv) == 0x06U);
    assert(bms_fault_led_pattern(imb | oc | ot | ut | ov | uv) == 0x09U);
    assert(bms_fault_led_pattern(oc | ot | ut | ov | uv) == 0x03U);
    assert(bms_fault_led_pattern(BMS_FAULT_OC_CHG | ot | ut) == 0x03U);
    assert(bms_fault_led_pattern(ot | ut | ov | uv) == 0x04U);
    assert(bms_fault_led_pattern(BMS_FAULT_OT_CHG | BMS_FAULT_UT_CHG) == 0x04U);
    assert(bms_fault_led_pattern(ut | ov | uv) == 0x02U);
    assert(bms_fault_led_pattern(ov | uv) == 0x08U);
}

/* Step every 50 ms from start_ms to end_ms; verify LED == pattern on 'on' phases and
 * 0x00 on 'off' phases of the given half-period, and that both phases occurred. */
static void check_fault_blink(bms_core_t *bms, bms_inputs_t *in, bms_outputs_t *out,
                              uint32_t start_ms, uint32_t end_ms,
                              uint32_t half_ms, uint8_t pattern)
{
    bool seen_on = false, seen_off = false;
    for (uint32_t t = start_ms; t <= end_ms; t += 50UL) {
        in->now_ms = t;
        bms_core_step(bms, in, out);
        if (((t / half_ms) & 1UL) != 0UL) {
            assert(out->led_mask == pattern);
            seen_on = true;
        } else {
            assert(out->led_mask == 0x00U);
            seen_off = true;
        }
    }
    assert(seen_on && seen_off);
}

static void test_bms_fault_led_patterns(void)
{
    bms_core_t bms;
    bms_outputs_t out;
    bms_inputs_t in;
    boot_to_active(&bms, &in, &out, 0UL);

    /* Recoverable UV -> UV code 0x01 (LED1), slow 500 ms blink */
    for (int i = 0; i < 10; i++) {
        in.cell_mv[i] = 2700U;
    }
    run_until(&bms, &in, &out, 3100UL);
    assert(out.state == BMS_STATE_FAULT_RECOVERABLE);
    assert((out.active_faults & BMS_FAULT_UV) != 0UL);
    check_fault_blink(&bms, &in, &out, 3150UL, 6000UL, BMS_FAULT_LED_SLOW_MS, 0x01U);

    /* Recoverable OT discharge -> OT code 0x04 (LED3), slow blink */
    bms_core_init(&bms, false, BMS_FAULT_NONE);
    in = make_healthy_inputs(0UL, 3900U);
    run_until(&bms, &in, &out, 100UL);
    in.cell_temp_dc = 610;
    run_until(&bms, &in, &out, 3200UL);
    assert(out.state == BMS_STATE_FAULT_RECOVERABLE);
    check_fault_blink(&bms, &in, &out, 3250UL, 6000UL, BMS_FAULT_LED_SLOW_MS, 0x04U);

    /* Recoverable NTC fault -> NTC code 0x06 (LED2+LED3), slow blink */
    bms_core_init(&bms, false, BMS_FAULT_NONE);
    in = make_healthy_inputs(0UL, 3900U);
    run_until(&bms, &in, &out, 100UL);
    in.fet_ntc_status = NTC_FAULT_OPEN;
    run_until(&bms, &in, &out, 3200UL);
    assert(out.state == BMS_STATE_FAULT_RECOVERABLE);
    assert((out.active_faults & BMS_FAULT_NTC_FET) != 0UL);
    check_fault_blink(&bms, &in, &out, 3250UL, 6000UL, BMS_FAULT_LED_SLOW_MS, 0x06U);

    /* Latched AFE_HW (boot record) -> AFE code 0x0F (all 4), fast 200 ms blink */
    bms_core_init(&bms, false, BMS_FAULT_AFE_HW);
    in = make_healthy_inputs(0UL, 3800U);
    bms_core_step(&bms, &in, &out);
    assert(out.state == BMS_STATE_FAULT_LATCHED);
    check_fault_blink(&bms, &in, &out, 0UL, 2000UL, BMS_FAULT_LED_FAST_MS, 0x0FU);

    /* Latched imbalance -> imbalance code 0x09 (LED1+LED4), fast 200 ms blink */
    bms_core_init(&bms, false, BMS_FAULT_IMBALANCE);
    in = make_healthy_inputs(0UL, 3800U);
    bms_core_step(&bms, &in, &out);
    assert(out.state == BMS_STATE_FAULT_LATCHED);
    check_fault_blink(&bms, &in, &out, 0UL, 2000UL, BMS_FAULT_LED_FAST_MS, 0x09U);

    /* Live hardware SCD -> latched AFE_HW -> 0x0F fast blink */
    bms_core_init(&bms, false, BMS_FAULT_NONE);
    in = make_healthy_inputs(0UL, 3800U);
    run_until(&bms, &in, &out, 100UL);
    in.afe_sys_stat = BQ_STAT_SCD;
    run_until(&bms, &in, &out, 150UL);
    assert(out.state == BMS_STATE_FAULT_LATCHED);
    check_fault_blink(&bms, &in, &out, 150UL, 2000UL, BMS_FAULT_LED_FAST_MS, 0x0FU);
}


static bms_sleep_inputs_t idle_sleep_inputs(void)
{
    bms_sleep_inputs_t s;
    memset(&s, 0, sizeof(s));
    s.now_ms           = 120000UL;
    s.last_activity_ms = 120000UL - BMS_SLEEP_IDLE_MS; /* idle exactly 60 s */
    s.afe_ready        = true;
    s.state            = BMS_STATE_ACTIVE;
    return s;
}

static void test_bms_deep_sleep_policy(void)
{
    bms_sleep_inputs_t s = idle_sleep_inputs();
    assert(bms_can_enter_sleep(&s));

    /* < 60 s idle -> stay awake */
    s = idle_sleep_inputs();
    s.last_activity_ms = s.now_ms - (BMS_SLEEP_IDLE_MS - 1UL);
    assert(!bms_can_enter_sleep(&s));

    /* Charge / discharge current above 50 mA -> stay awake */
    s = idle_sleep_inputs(); s.current_ma = 51;   assert(!bms_can_enter_sleep(&s));
    s = idle_sleep_inputs(); s.current_ma = -51;  assert(!bms_can_enter_sleep(&s));
    s = idle_sleep_inputs(); s.current_ma = 50;   assert(bms_can_enter_sleep(&s));
    s = idle_sleep_inputs(); s.current_ma = -50;  assert(bms_can_enter_sleep(&s));

    /* Charger, tool sense, button -> stay awake */
    s = idle_sleep_inputs(); s.charger_present = true;   assert(!bms_can_enter_sleep(&s));
    s = idle_sleep_inputs(); s.tool_sense_active = true; assert(!bms_can_enter_sleep(&s));
    s = idle_sleep_inputs(); s.button_pressed = true;    assert(!bms_can_enter_sleep(&s));

    /* LED display active -> stay awake */
    s = idle_sleep_inputs(); s.led_mask = 0x01U; assert(!bms_can_enter_sleep(&s));

    /* Passive balancing active -> stay awake until balanced */
    s = idle_sleep_inputs(); s.cellbal1 = 0x02U; assert(!bms_can_enter_sleep(&s));
    s = idle_sleep_inputs(); s.cellbal2 = 0x10U; assert(!bms_can_enter_sleep(&s));

    /* AFE not ready / no fresh CC sample since wake -> stay awake */
    s = idle_sleep_inputs(); s.afe_ready = false; assert(!bms_can_enter_sleep(&s));

    /* After a wake, stay awake for the CC settle window (350 ms) */
    s = idle_sleep_inputs();
    s.woke_from_sleep = true;
    s.wake_ms = s.now_ms - 300UL;
    assert(!bms_can_enter_sleep(&s));
    s.wake_ms = s.now_ms - BMS_SLEEP_WAKE_SETTLE_MS;
    assert(bms_can_enter_sleep(&s));

    /* Latched fault is not itself a reason to stay awake (LEDs time out after 10 s) */
    s = idle_sleep_inputs(); s.state = BMS_STATE_FAULT_LATCHED;
    assert(bms_can_enter_sleep(&s));
}

static void test_bms_fault_led_timeout_allows_sleep(void)
{
    bms_core_t bms;
    bms_outputs_t out;
    bms_inputs_t in;

    /* Latched fault: code shown (fast blink) for 10 s, then LEDs off */
    bms_core_init(&bms, false, BMS_FAULT_AFE_HW);
    in = make_healthy_inputs(0UL, 3800U);
    bool shown = false;
    for (uint32_t t = 0UL; t < BMS_FAULT_LED_SHOW_MS; t += 50UL) {
        in.now_ms = t;
        bms_core_step(&bms, &in, &out);
        assert(out.state == BMS_STATE_FAULT_LATCHED);
        if (out.led_mask == 0x0FU) {
            shown = true;
        }
    }
    assert(shown);
    for (uint32_t t = BMS_FAULT_LED_SHOW_MS; t <= 70000UL; t += 50UL) {
        in.now_ms = t;
        bms_core_step(&bms, &in, &out);
        assert(out.led_mask == 0x00U);
    }

    bms_sleep_inputs_t s = idle_sleep_inputs();
    s.now_ms = 70000UL;
    s.last_activity_ms = 70000UL - 60000UL;
    s.led_mask = out.led_mask;
    s.state = out.state;
    assert(bms_can_enter_sleep(&s));

    /* Button press shows the fault code again for 10 s */
    in.button_pressed = true;
    in.now_ms = 70050UL;
    bms_core_step(&bms, &in, &out);
    in.now_ms = 70100UL; /* debounced */
    bms_core_step(&bms, &in, &out);
    in.button_pressed = false;
    shown = false;
    for (uint32_t t = 70150UL; t < 70100UL + BMS_FAULT_LED_SHOW_MS; t += 50UL) {
        in.now_ms = t;
        bms_core_step(&bms, &in, &out);
        if (out.led_mask == 0x0FU) {
            shown = true;
        }
    }
    assert(shown);
    in.now_ms = 70100UL + BMS_FAULT_LED_SHOW_MS + 200UL;
    bms_core_step(&bms, &in, &out);
    assert(out.led_mask == 0x00U);

    /* Recoverable UV fault: slow code for 10 s, then off */
    boot_to_active(&bms, &in, &out, 0UL);
    for (int i = 0; i < 10; i++) {
        in.cell_mv[i] = 2700U;
    }
    run_until(&bms, &in, &out, 3100UL);
    assert(out.state == BMS_STATE_FAULT_RECOVERABLE);
    run_until(&bms, &in, &out, 3100UL + BMS_FAULT_LED_SHOW_MS + 100UL);
    assert(out.state == BMS_STATE_FAULT_RECOVERABLE);
    for (int i = 0; i < 40; i++) {
        in.now_ms += 50UL;
        bms_core_step(&bms, &in, &out);
        assert(out.led_mask == 0x00U);
    }
}

static void test_bms_fet_overtemp_95c_recoverable(void)
{
    bms_core_t bms;
    bms_outputs_t out;
    bms_inputs_t in;
    assert(BMS_OT_DSG_FET_DC == 950);
    assert(BMS_OT_DSG_FET_REC_DC == 800);
    boot_to_active(&bms, &in, &out, 0UL);

    /* 90 C MOSFET: below the 95 C cutoff -> no fault */
    in.fet_temp_dc = 900;
    run_until(&bms, &in, &out, 4000UL);
    assert(out.state == BMS_STATE_ACTIVE);
    assert((out.active_faults & BMS_FAULT_OT_DSG) == 0UL);

    /* 95 C MOSFET: trips after 3 s qualification, cuts FETs, NOT latched */
    in.fet_temp_dc = 950;
    run_until(&bms, &in, &out, 6950UL);
    assert((out.active_faults & BMS_FAULT_OT_DSG) == 0UL);
    run_until(&bms, &in, &out, 7100UL);
    assert(out.state == BMS_STATE_FAULT_RECOVERABLE);
    assert((out.active_faults & BMS_FAULT_OT_DSG) != 0UL);
    assert(out.latched_faults == BMS_FAULT_NONE);
    assert(!out.dsg_on && !out.chg_on && out.q12_clamp_active);

    /* 85 C: above the 80 C recovery point -> still faulted */
    in.fet_temp_dc = 850;
    run_until(&bms, &in, &out, 10000UL);
    assert(out.state == BMS_STATE_FAULT_RECOVERABLE);
    assert((out.active_faults & BMS_FAULT_OT_DSG) != 0UL);

    /* 80 C: recovers after 1 s healthy */
    in.fet_temp_dc = 800;
    run_until(&bms, &in, &out, 10900UL);
    assert((out.active_faults & BMS_FAULT_OT_DSG) != 0UL);
    run_until(&bms, &in, &out, 11100UL);
    assert((out.active_faults & BMS_FAULT_OT_DSG) == 0UL);
    assert(out.state == BMS_STATE_ACTIVE);
    assert(out.latched_faults == BMS_FAULT_NONE);
}

static void decode_levels(const uint8_t *lv, int n, uint8_t out[4], int *bits_out)
{
    /* skip leading low, sync high 45, sync low 45, then pairs */
    int i = 0;
    while (i < n && lv[i] == 0) i++;
    int start = i;
    while (i < n && lv[i] == 1) i++;
    assert((i - start) == 45);
    start = i;
    while (i < n && lv[i] == 0) i++;
    assert((i - start) == 45);
    int bits[40];
    int nb = 0;
    while (nb < 32) {
        start = i;
        while (i < n && lv[i] == 1) i++;
        assert((i - start) == 5);
        start = i;
        while (i < n && lv[i] == 0) i++;
        assert((i - start) == 5 || (i - start) == 15);
        bits[nb++] = ((i - start) == 15) ? 1 : 0;
    }
    start = i;
    while (i < n && lv[i] == 1) i++;
    assert((i - start) == 5);
    for (int b = 0; b < 4; b++) {
        uint8_t v = 0;
        for (int k = 0; k < 8; k++) {
            v |= (uint8_t)(bits[b * 8 + k] << k);
        }
        out[b] = v;
    }
    *bits_out = i; /* index where trailing low begins */
}

static void test_ryobi_packet_and_checksum(void)
{
    uint8_t p[4];
    ryobi_build_packet(0x01, 0x19, 0x38, p);
    assert(p[0] == 0x20 && p[1] == 0x01 && p[2] == 0x19 && p[3] == 0x38);
    ryobi_build_packet(0xF0, 0x19, 0x38, p);
    assert(p[0] == (0xF0 ^ 0x19 ^ 0x38));
    assert(ryobi_checksum(0x00, 0x19, 0x78) == 0x61);
}

static void fill_out(bms_outputs_t *o, bms_state_t st, uint32_t active, uint32_t latched)
{
    memset(o, 0, sizeof(*o));
    o->state = st;
    o->active_faults = active;
    o->latched_faults = latched;
    o->chg_on = true;
}

static void test_ryobi_status_encoding(void)
{
    uint16_t cells[10];
    for (int i = 0; i < 10; i++) cells[i] = 3900;
    bms_outputs_t o;
    ryobi_status_t st;
    uint8_t p[4];

    fill_out(&o, BMS_STATE_ACTIVE, 0, 0);
    assert(ryobi_classify(&o, cells, 250, true) == RYOBI_CHG_READY);
    ryobi_status_init(&st);
    ryobi_status_update(&st, RYOBI_CHG_READY, false);
    ryobi_status_packet(&st, p);
    assert(p[1] == 1 && p[2] == 0x19 && p[3] == 0x38 && p[0] == (1 ^ 0x19 ^ 0x38));
    for (int k = 0; k < 300; k++) {
        ryobi_status_update(&st, RYOBI_CHG_READY, true);
    }
    ryobi_status_packet(&st, p);
    assert(p[1] == 240); /* 12000 mA / 50 */

    assert(ryobi_classify(&o, cells, 50, true) == RYOBI_CHG_COOL);
    ryobi_status_update(&st, RYOBI_CHG_COOL, false);
    ryobi_status_packet(&st, p);
    assert(p[1] == 1 && p[2] == 0x09 && p[3] == 0x38);

    assert(ryobi_classify(&o, cells, 500, true) == RYOBI_CHG_HOT);
    ryobi_status_update(&st, RYOBI_CHG_HOT, false);
    ryobi_status_packet(&st, p);
    assert(p[1] == 0 && p[2] == 0x37 && p[3] == 0x38);

    assert(ryobi_classify(&o, cells, -10, true) == RYOBI_CHG_COLD);
    ryobi_status_update(&st, RYOBI_CHG_COLD, false);
    ryobi_status_packet(&st, p);
    assert(p[1] == 0 && p[2] == 0x8A && p[3] == 0x38);

    cells[3] = 4050;
    assert(ryobi_classify(&o, cells, 250, true) == RYOBI_CHG_FULL);
    ryobi_status_update(&st, RYOBI_CHG_FULL, false);
    ryobi_status_packet(&st, p);
    assert(p[1] == 0 && p[2] == 0x19 && p[3] == 0x78);
    assert(p[0] == (0x19 ^ 0x78));

    cells[3] = 3900;
    fill_out(&o, BMS_STATE_FAULT_LATCHED, 0, BMS_FAULT_OV);
    assert(ryobi_classify(&o, cells, 250, true) == RYOBI_CHG_DEFECTIVE);
    ryobi_status_update(&st, RYOBI_CHG_DEFECTIVE, false);
    assert(!st.transmit);
    fill_out(&o, BMS_STATE_ACTIVE, 0, 0);
    assert(ryobi_classify(&o, cells, 250, false) == RYOBI_CHG_DEFECTIVE);
}

static void test_ryobi_timing_and_presence(void)
{
    ryobi_tx_t tx;
    ryobi_tx_init(&tx);
    uint8_t p[4];
    ryobi_build_packet(0x01, 0x19, 0x38, p);
    ryobi_tx_set_packet(&tx, p);

    static uint8_t lv[3000];
    for (int i = 0; i < 60; i++) {
        assert(!ryobi_tx_tick(&tx));
    }
    ryobi_tx_set_present(&tx, true);
    int n = 0;
    for (int i = 0; i < 2000; i++) {
        lv[n++] = ryobi_tx_tick(&tx) ? 1 : 0;
    }
    /* 50.0 ms (500 ticks of 100 us) low before first sync */
    for (int i = 0; i < 500; i++) assert(lv[i] == 0);
    assert(lv[500] == 1);

    uint8_t dec[4];
    int end = 0;
    decode_levels(lv, n, dec, &end);
    assert(dec[0] == 0x20 && dec[1] == 0x01 && dec[2] == 0x19 && dec[3] == 0x38);
    assert(tx.packets_sent >= 1);

    /* gap low 50.0 ms (500 ticks of 100 us) then next sync */
    int gap = 0;
    int j = end;
    while (j < n && lv[j] == 0) { gap++; j++; }
    assert(gap == 500);
    assert(lv[j] == 1);

    /* removal drops line immediately */
    ryobi_tx_set_present(&tx, false);
    assert(!ryobi_tx_tick(&tx));

    ryobi_presence_t pr;
    ryobi_presence_init(&pr);
    assert(!ryobi_presence_update(&pr, false, 50));
    assert(ryobi_presence_update(&pr, true, 50));
    assert(ryobi_presence_update(&pr, false, 450));
    assert(!ryobi_presence_update(&pr, false, 50));
}

static void test_ryobi_exact_waveform_us(void)
{
    /* Verify exact tick-by-tick (100 us) timing, polarity, LSB-first bit order,
     * and total duration for packet [0x20, 0x01, 0x19, 0x38]:
     *   20011938 has 8 '1' bits and 24 '0' bits:
     *   sync = 45+45 = 90 ticks (9.0 ms)
     *   32 bits = 32*5 (sep) + 24*5 ('0') + 8*15 ('1') = 160+120+120 = 400 ticks (40.0 ms)
     *   stop = 5 ticks (0.5 ms)
     *   active packet total = 495 ticks = 49.5 ms
     *   inter-packet gap    = 500 ticks = 50.0 ms
     *   full repeat period  = 995 ticks = 99.5 ms
     */
    assert(RYOBI_TICK_US == 100U);
    ryobi_tx_t tx;
    ryobi_tx_init(&tx);
    uint8_t p[4];
    ryobi_build_packet(0x01, 0x19, 0x38, p);
    ryobi_tx_set_packet(&tx, p);
    ryobi_tx_set_present(&tx, true);

    /* Advance through 500-tick (50.0 ms) presence start delay */
    for (int i = 0; i < 500; i++) {
        assert(!ryobi_tx_tick(&tx));
    }

    /* Record 996 ticks: 495 active + 500 gap + 1st tick of next sync */
    uint8_t wave[996];
    for (int i = 0; i < 996; i++) {
        wave[i] = ryobi_tx_tick(&tx) ? 1U : 0U;
    }

    /* Build expected run sequence: (level, ticks) */
    int pos = 0;
    /* Sync HIGH 45 (4.5 ms), Sync LOW 45 (4.5 ms) */
    for (int k = 0; k < 45; k++) assert(wave[pos++] == 1U);
    for (int k = 0; k < 45; k++) assert(wave[pos++] == 0U);
    /* 32 bits LSB-first, byte 0..3 */
    for (int b = 0; b < 4; b++) {
        for (int bit = 0; bit < 8; bit++) {
            for (int k = 0; k < 5; k++) assert(wave[pos++] == 1U);
            int low_ticks = ((p[b] >> bit) & 1U) ? 15 : 5;
            for (int k = 0; k < low_ticks; k++) assert(wave[pos++] == 0U);
        }
    }
    /* Stop HIGH 5 (0.5 ms) */
    for (int k = 0; k < 5; k++) assert(wave[pos++] == 1U);
    assert(pos == 495);
    /* Inter-packet gap LOW 500 (50.0 ms) */
    for (int k = 0; k < 500; k++) assert(wave[pos++] == 0U);
    assert(pos == 995);
    /* Next packet sync starts HIGH at tick 995 */
    assert(wave[995] == 1U);
    assert(tx.packets_sent == 1U);
}


/* Mirror of the main.c charger-session bookkeeping (one main-loop iteration). */
typedef struct {
    ryobi_status_t st;
    uint8_t pkt[4];
} sim_chg_t;

static void sim_step(sim_chg_t *c, const bms_outputs_t *o, const uint16_t cells[10],
                     int16_t temp_dc, bool ntc_ok, bool present)
{
    if (!present) {
        ryobi_status_init(&c->st);
    }
    ryobi_charge_status_t rs = ryobi_classify_session(o, cells, temp_dc, ntc_ok,
                                                     present && c->st.session_active);
    ryobi_status_update(&c->st, rs, false);
    if (!present) {
        c->st.session_active = false;
    }
    if (present && c->st.transmit) {
        ryobi_status_packet(&c->st, c->pkt);
    } else {
        memset(c->pkt, 0, sizeof(c->pkt));
    }
}

static void sim_set_cells(uint16_t cells[10], uint16_t base, uint16_t maxv)
{
    for (int i = 0; i < 10; i++) cells[i] = base;
    cells[6] = maxv;
}

static void test_ryobi_charge_cutoff_hysteresis(void)
{
    uint16_t cells[10];
    bms_outputs_t o;
    sim_chg_t c;
    fill_out(&o, BMS_STATE_ACTIVE, 0, 0);

    /* 1. Fresh plug-in with max cell = 4050 mV -> FULL (0x78) */
    ryobi_status_init(&c.st);
    sim_set_cells(cells, 4040, 4050);
    sim_step(&c, &o, cells, 250, true, false);
    sim_step(&c, &o, cells, 250, true, true);
    assert(c.st.status == RYOBI_CHG_FULL);
    assert(c.pkt[1] == 0 && c.pkt[3] == 0x78);

    /* Fresh plug-in at 4049 mV -> charging (0x38) */
    ryobi_status_init(&c.st);
    sim_set_cells(cells, 4040, 4049);
    sim_step(&c, &o, cells, 250, true, false);
    sim_step(&c, &o, cells, 250, true, true);
    assert(c.st.status == RYOBI_CHG_READY && c.pkt[3] == 0x38);

    /* 2. Active charge started at 4049 mV stays active at 4050 and 4137, full at 4138 */
    static const uint16_t rise[] = {4050, 4060, 4100, 4130, 4137};
    for (unsigned k = 0; k < sizeof(rise) / sizeof(rise[0]); k++) {
        sim_set_cells(cells, 4040, rise[k]);
        sim_step(&c, &o, cells, 250, true, true);
        assert(c.st.status == RYOBI_CHG_READY);
        assert(c.pkt[3] == 0x38);
        assert(c.st.session_active);
    }
    /* Temperature hold mid-charge (hot), then recovery above 4050: still active */
    sim_set_cells(cells, 4040, 4100);
    sim_step(&c, &o, cells, 500, true, true);
    assert(c.st.status == RYOBI_CHG_HOT && c.pkt[3] == 0x38);
    sim_step(&c, &o, cells, 250, true, true);
    assert(c.st.status == RYOBI_CHG_READY && c.pkt[3] == 0x38);
    /* Cool-band charging is also an active session */
    sim_step(&c, &o, cells, 50, true, true);
    assert(c.st.status == RYOBI_CHG_COOL && c.pkt[3] == 0x38 && c.st.session_active);
    sim_step(&c, &o, cells, 250, true, true);
    assert(c.st.status == RYOBI_CHG_READY && c.pkt[3] == 0x38);

    sim_set_cells(cells, 4040, 4138);
    sim_step(&c, &o, cells, 250, true, true);
    assert(c.st.status == RYOBI_CHG_FULL);
    assert(c.pkt[1] == 0 && c.pkt[2] == 0x19 && c.pkt[3] == 0x78);
    assert(!c.st.session_active);

    /* 3. After full, stays FULL while settling down to 4050; re-enables at <= 4049 */
    static const uint16_t settle[] = {4137, 4120, 4100, 4060, 4050};
    for (unsigned k = 0; k < sizeof(settle) / sizeof(settle[0]); k++) {
        sim_set_cells(cells, 4040, settle[k]);
        sim_step(&c, &o, cells, 250, true, true);
        assert(c.st.status == RYOBI_CHG_FULL);
        assert(c.pkt[3] == 0x78);
    }
    sim_set_cells(cells, 4040, 4049);
    sim_step(&c, &o, cells, 250, true, true);
    assert(c.st.status == RYOBI_CHG_READY && c.pkt[3] == 0x38);

    /* Unplug mid-charge above 4050, re-plug at 4100 -> fresh plug-in rules -> FULL */
    sim_set_cells(cells, 4040, 4100);
    sim_step(&c, &o, cells, 250, true, true);
    assert(c.st.status == RYOBI_CHG_READY);
    sim_step(&c, &o, cells, 250, true, false);
    assert(c.pkt[3] == 0 && !c.st.session_active);
    sim_step(&c, &o, cells, 250, true, true);
    assert(c.st.status == RYOBI_CHG_FULL && c.pkt[3] == 0x78);

    /* Unplug while idle (not charging) at 3900 must not carry a session into next plug-in */
    ryobi_status_init(&c.st);
    sim_set_cells(cells, 3900, 3900);
    sim_step(&c, &o, cells, 250, true, false);
    sim_step(&c, &o, cells, 250, true, false);
    sim_set_cells(cells, 4040, 4060);
    sim_step(&c, &o, cells, 250, true, true);
    assert(c.st.status == RYOBI_CHG_FULL && c.pkt[3] == 0x78);

    /* Faults unchanged: latched fault -> silent; bad NTC -> silent */
    fill_out(&o, BMS_STATE_FAULT_LATCHED, 0, BMS_FAULT_OV);
    sim_step(&c, &o, cells, 250, true, true);
    assert(c.st.status == RYOBI_CHG_DEFECTIVE && !c.st.transmit && c.pkt[3] == 0);
    fill_out(&o, BMS_STATE_ACTIVE, 0, 0);
    sim_step(&c, &o, cells, 250, false, true);
    assert(c.st.status == RYOBI_CHG_DEFECTIVE && !c.st.transmit);
}


/* ---------------- v0.6: 4-hour idle passive-balancing cap ---------------- */

/* Overnight-style spread: C3 lagging ~45 mV behind C1/C2/C4/C5. */
static void set_unbalanced(bms_inputs_t *in)
{
    static const uint16_t cells[10] = {
        4088, 4089, 4042, 4089, 4087, 4059, 4059, 4060, 4065, 4066
    };
    for (int i = 0; i < 10; i++) {
        in->cell_mv[i] = cells[i];
    }
}

/* Mirror of main.c last_activity_ms handling for the sleep policy. */
static void track_activity(uint32_t *last_activity_ms, const bms_inputs_t *in, const bms_outputs_t *out)
{
    int32_t imag = (in->current_ma < 0) ? -in->current_ma : in->current_ma;
    if ((imag > BMS_SLEEP_CURRENT_MA) || in->charger_present ||
        (out->cellbal1 != 0U) || (out->cellbal2 != 0U) || (out->led_mask != 0U)) {
        *last_activity_ms = in->now_ms;
    }
}

static bool sleep_ok(const bms_inputs_t *in, const bms_outputs_t *out, uint32_t last_activity_ms)
{
    bms_sleep_inputs_t s;
    memset(&s, 0, sizeof(s));
    s.now_ms           = in->now_ms;
    s.last_activity_ms = last_activity_ms;
    s.current_ma       = in->current_ma;
    s.charger_present  = in->charger_present;
    s.led_mask         = out->led_mask;
    s.cellbal1         = out->cellbal1;
    s.cellbal2         = out->cellbal2;
    s.state            = out->state;
    s.afe_ready        = true;
    return bms_can_enter_sleep(&s);
}

static void step_idle(bms_core_t *bms, bms_inputs_t *in, bms_outputs_t *out,
                      uint32_t t, uint32_t *last_activity_ms)
{
    in->now_ms = t;
    bms_core_step(bms, in, out);
    track_activity(last_activity_ms, in, out);
}

static void test_bms_idle_balance_cap_4h(void)
{
    bms_core_t bms;
    bms_outputs_t out;
    bms_core_init(&bms, false, BMS_FAULT_NONE);

    const uint32_t t0 = 1000UL;
    bms_inputs_t in = make_healthy_inputs(t0, 4088U);
    set_unbalanced(&in);
    uint32_t last_act = t0;

    /* Boot + settle into ACTIVE, idle balancing starts */
    step_idle(&bms, &in, &out, t0, &last_act);
    step_idle(&bms, &in, &out, t0 + 50UL, &last_act);
    assert(out.state == BMS_STATE_ACTIVE);
    assert((out.cellbal1 != 0U) || (out.cellbal2 != 0U));
    assert(bms.idle_bal_running && !bms.idle_bal_expired);
    const uint32_t start = bms.idle_bal_start_ms;

    /* Idle balancing stays active up to 4 h - 1 s and blocks sleep */
    bool saw_cb1 = false, saw_cb2 = false;
    for (uint32_t dt = 100UL; dt <= BMS_IDLE_BAL_MAX_MS - 1000UL; dt += 10000UL) {
        step_idle(&bms, &in, &out, start + dt, &last_act);
        assert((out.cellbal1 != 0U) || (out.cellbal2 != 0U));
        assert(!bms.idle_bal_expired);
        assert(!sleep_ok(&in, &out, last_act));
        saw_cb1 |= (out.cellbal1 != 0U);
        saw_cb2 |= (out.cellbal2 != 0U);
    }
    step_idle(&bms, &in, &out, start + BMS_IDLE_BAL_MAX_MS - 1000UL, &last_act);
    assert((out.cellbal1 != 0U) || (out.cellbal2 != 0U));
    assert(!bms.idle_bal_expired && bms.idle_bal_running);
    assert(!sleep_ok(&in, &out, last_act));
    assert(saw_cb1 && saw_cb2);

    /* At exactly 4 h: balancing OFF, balancer state cleared */
    step_idle(&bms, &in, &out, start + BMS_IDLE_BAL_MAX_MS, &last_act);
    assert(out.cellbal1 == 0U && out.cellbal2 == 0U);
    assert(bms.idle_bal_expired && !bms.idle_bal_running);
    assert(bms.balancer.eligible_mask == 0U);
    assert(bms.balancer.last_cb1 == 0U && bms.balancer.last_cb2 == 0U);
    /* Stopping balancing is not activity: after the 60 s idle window, sleep is allowed */
    assert(!sleep_ok(&in, &out, last_act)); /* still inside 60 s idle window */
    step_idle(&bms, &in, &out, start + BMS_IDLE_BAL_MAX_MS + BMS_SLEEP_IDLE_MS, &last_act);
    assert(out.cellbal1 == 0U && out.cellbal2 == 0U);
    assert(sleep_ok(&in, &out, last_act));

    /* Simulated WKT wakeups every 30 s (plus UART/button-style ticks): stays OFF */
    uint32_t t = in.now_ms;
    for (int k = 0; k < 200; k++) {
        t += 30000UL;               /* WKT period */
        step_idle(&bms, &in, &out, t + 400UL, &last_act); /* after CC settle */
        assert(out.cellbal1 == 0U && out.cellbal2 == 0U);
        assert(bms.idle_bal_expired);
        assert(sleep_ok(&in, &out, last_act));
        in.button_pressed = true;   /* button wake does not reset the cap */
        step_idle(&bms, &in, &out, t + 500UL, &last_act);
        in.button_pressed = false;
        step_idle(&bms, &in, &out, t + 1000UL, &last_act);
        assert(out.cellbal1 == 0U && out.cellbal2 == 0U);
        assert(bms.idle_bal_expired);
    }
}

static void expire_idle_balance(bms_core_t *bms, bms_inputs_t *in, bms_outputs_t *out)
{
    bms_core_init(bms, false, BMS_FAULT_NONE);
    *in = make_healthy_inputs(5000UL, 4088U);
    set_unbalanced(in);
    bms_core_step(bms, in, out);
    bms_core_step(bms, in, out);
    assert(bms->idle_bal_running);
    uint32_t start = bms->idle_bal_start_ms;
    for (uint32_t dt = 10000UL; dt < BMS_IDLE_BAL_MAX_MS; dt += 10000UL) {
        in->now_ms = start + dt;
        bms_core_step(bms, in, out);
    }
    in->now_ms = start + BMS_IDLE_BAL_MAX_MS;
    bms_core_step(bms, in, out);
    assert(bms->idle_bal_expired);
    assert(out->cellbal1 == 0U && out->cellbal2 == 0U);
}

static void test_bms_idle_balance_cap_reset_by_charger(void)
{
    bms_core_t bms;
    bms_outputs_t out;
    bms_inputs_t in;

    /* Case A: charger presence pin resets the cap; balancing works while charging */
    expire_idle_balance(&bms, &in, &out);
    in.charger_present = true;
    for (int k = 0; k < 20; k++) {
        in.now_ms += 50UL;
        bms_core_step(&bms, &in, &out);
    }
    assert(!bms.idle_bal_expired);
    assert((out.cellbal1 != 0U) || (out.cellbal2 != 0U));

    /* Long charge (6 h) -> still balancing (no cap while charging) */
    uint32_t chg_start = in.now_ms;
    for (uint32_t dt = 10000UL; dt <= 6UL * 60UL * 60UL * 1000UL; dt += 10000UL) {
        in.now_ms = chg_start + dt;
        bms_core_step(&bms, &in, &out);
        assert((out.cellbal1 != 0U) || (out.cellbal2 != 0U));
        assert(!bms.idle_bal_expired);
    }

    /* Unplug: fresh 4 h idle window */
    in.charger_present = false;
    in.now_ms += 50UL;
    bms_core_step(&bms, &in, &out);
    assert(bms.idle_bal_running && !bms.idle_bal_expired);
    uint32_t start = bms.idle_bal_start_ms;
    assert(start == in.now_ms);
    for (uint32_t dt = 10000UL; dt <= BMS_IDLE_BAL_MAX_MS - 1000UL; dt += 10000UL) {
        in.now_ms = start + dt;
        bms_core_step(&bms, &in, &out);
        assert((out.cellbal1 != 0U) || (out.cellbal2 != 0U));
    }
    in.now_ms = start + BMS_IDLE_BAL_MAX_MS;
    bms_core_step(&bms, &in, &out);
    assert(bms.idle_bal_expired);
    assert(out.cellbal1 == 0U && out.cellbal2 == 0U);

    /* Case B: charging current (> +300 mA) without the presence pin resets the cap */
    expire_idle_balance(&bms, &in, &out);
    in.current_ma = BMS_CHG_DETECT_MA + 1;
    in.now_ms += 50UL;
    bms_core_step(&bms, &in, &out);
    assert(!bms.idle_bal_expired);
    assert((out.cellbal1 != 0U) || (out.cellbal2 != 0U));
    in.current_ma = 0;
    in.now_ms += 50UL;
    bms_core_step(&bms, &in, &out);
    assert(bms.idle_bal_running && !bms.idle_bal_expired);
    assert((out.cellbal1 != 0U) || (out.cellbal2 != 0U));

    /* Case C: real discharge current (< -50 mA) resets the cap */
    expire_idle_balance(&bms, &in, &out);
    in.current_ma = -(BMS_SLEEP_CURRENT_MA + 1);
    in.now_ms += 50UL;
    bms_core_step(&bms, &in, &out);
    assert(!bms.idle_bal_expired);
    in.current_ma = 0;
    in.now_ms += 50UL;
    bms_core_step(&bms, &in, &out);
    assert(!bms.idle_bal_expired);
    assert((out.cellbal1 != 0U) || (out.cellbal2 != 0U));
}

static void test_bms_idle_balance_natural_finish_allows_sleep(void)
{
    bms_core_t bms;
    bms_outputs_t out;
    bms_core_init(&bms, false, BMS_FAULT_NONE);
    bms_inputs_t in = make_healthy_inputs(2000UL, 4088U);
    set_unbalanced(&in);
    uint32_t last_act = 2000UL;
    step_idle(&bms, &in, &out, 2000UL, &last_act);
    step_idle(&bms, &in, &out, 2050UL, &last_act);
    assert(bms.idle_bal_running);

    /* Spread closes to <= 10 mV after 1 h: balancing stops, window ends, not expired */
    for (int i = 0; i < 10; i++) {
        in.cell_mv[i] = 4085U;
    }
    for (uint32_t t = 3600000UL; t <= 3600000UL + 120000UL; t += 50UL) {
        step_idle(&bms, &in, &out, 2000UL + t, &last_act);
    }
    assert(out.cellbal1 == 0U && out.cellbal2 == 0U);
    assert(!bms.idle_bal_running && !bms.idle_bal_expired);
    assert(sleep_ok(&in, &out, last_act));

    /* Later a new spread appears while idle: a fresh window starts and balances */
    set_unbalanced(&in);
    step_idle(&bms, &in, &out, in.now_ms + 50UL, &last_act);
    assert((out.cellbal1 != 0U) || (out.cellbal2 != 0U));
    assert(bms.idle_bal_running && bms.idle_bal_start_ms == in.now_ms);
}

/* ---------------- v0.8 travel/storage sleep & CC_EN self-heal tests ---------------- */

/* Press the button at t_press (held hold_ms), stepping the 50 ms loop. Leaves the
 * button released and returns the time of the last step. */
static uint32_t btn_press(bms_core_t *bms, bms_inputs_t *in, bms_outputs_t *out,
                         uint32_t t_press, uint32_t hold_ms)
{
    in->now_ms = t_press;
    in->button_pressed = true;
    run_until(bms, in, out, t_press + hold_ms);
    in->button_pressed = false;
    run_until(bms, in, out, t_press + hold_ms + 150UL);
    return in->now_ms;
}

static void boot_active(bms_core_t *bms, bms_inputs_t *in, bms_outputs_t *out)
{
    bms_core_init(bms, false, BMS_FAULT_NONE);
    *in = make_healthy_inputs(0UL, 3900U);
    run_until(bms, in, out, 5000UL); /* boot LED display finished, ACTIVE */
    assert(out->state == BMS_STATE_ACTIVE);
    assert(out->dsg_on);
    assert(!out->travel_sleep);
}

static void assert_travel_off(const bms_outputs_t *out)
{
    assert(out->travel_sleep);
    assert(!out->dsg_on);
    assert(!out->chg_on);
    assert(out->q12_clamp_active);
    assert(out->cellbal1 == 0U && out->cellbal2 == 0U);
}

static void test_bms_travel_triple_press_enters(void)
{
    bms_core_t bms; bms_inputs_t in; bms_outputs_t out;
    boot_active(&bms, &in, &out);

    /* Presses at 6000, 6300, 6600 ms (300 ms apart, 100 ms holds) */
    btn_press(&bms, &in, &out, 6000UL, 100UL);
    assert(!out.travel_sleep);
    btn_press(&bms, &in, &out, 6300UL, 100UL);
    assert(!out.travel_sleep);

    /* 3rd press: enter on the debounced press edge; keep it held to check */
    in.now_ms = 6600UL; in.button_pressed = true;
    run_until(&bms, &in, &out, 6700UL);
    assert_travel_off(&out);

    /* LED confirmation: all 4 on 150 / off 150 / on 150 / off 150 from entry edge */
    uint32_t t0 = bms.travel_led_start_ms;
    in.button_pressed = false;
    uint32_t seen_on1 = 0, seen_off1 = 0, seen_on2 = 0;
    for (uint32_t t = t0; t <= t0 + 700UL; t += 10UL) {
        in.now_ms = t;
        bms_core_step(&bms, &in, &out);
        uint32_t el = t - t0;
        if (el < 150UL)                 { assert(out.led_mask == 0x0FU); seen_on1++; }
        else if (el < 300UL)            { assert(out.led_mask == 0x00U); seen_off1++; }
        else if (el < 450UL)            { assert(out.led_mask == 0x0FU); seen_on2++; }
        else                            { assert(out.led_mask == 0x00U); }
        assert_travel_off(&out);
    }
    assert(seen_on1 && seen_off1 && seen_on2);

    /* Prompt Power-Down once confirmation is done: idle timer recent, still allowed */
    bms_sleep_inputs_t s = idle_sleep_inputs();
    s.now_ms = 10000UL; s.last_activity_ms = 9900UL; /* only 100 ms idle */
    s.travel_sleep = false;
    assert(!bms_can_enter_sleep(&s));
    s.travel_sleep = true;
    assert(bms_can_enter_sleep(&s));
    /* Still blocked by button held, LEDs on, charger, or no fresh CC */
    s.button_pressed = true;  assert(!bms_can_enter_sleep(&s)); s.button_pressed = false;
    s.led_mask = 0x0FU;       assert(!bms_can_enter_sleep(&s)); s.led_mask = 0U;
    s.charger_present = true; assert(!bms_can_enter_sleep(&s)); s.charger_present = false;
    s.afe_ready = false;      assert(!bms_can_enter_sleep(&s)); s.afe_ready = true;
    /* WKT wake: settle window still applies, then prompt sleep again */
    s.woke_from_sleep = true; s.wake_ms = s.now_ms - 100UL;
    assert(!bms_can_enter_sleep(&s));
    s.wake_ms = s.now_ms - BMS_SLEEP_WAKE_SETTLE_MS;
    assert(bms_can_enter_sleep(&s));
}

static void test_bms_travel_single_double_slow_no_entry(void)
{
    bms_core_t bms; bms_inputs_t in; bms_outputs_t out;

    /* Single press */
    boot_active(&bms, &in, &out);
    uint32_t t = btn_press(&bms, &in, &out, 6000UL, 100UL);
    run_until(&bms, &in, &out, t + 3000UL);
    assert(!out.travel_sleep && out.dsg_on);

    /* Double press */
    boot_active(&bms, &in, &out);
    btn_press(&bms, &in, &out, 6000UL, 100UL);
    t = btn_press(&bms, &in, &out, 6300UL, 100UL);
    run_until(&bms, &in, &out, t + 3000UL);
    assert(!out.travel_sleep && out.dsg_on);

    /* 3 slow presses, 1000 ms apart (> 800 ms window) */
    boot_active(&bms, &in, &out);
    btn_press(&bms, &in, &out, 6000UL, 100UL);
    btn_press(&bms, &in, &out, 7000UL, 100UL);
    t = btn_press(&bms, &in, &out, 8000UL, 100UL);
    run_until(&bms, &in, &out, t + 2000UL);
    assert(!out.travel_sleep && out.dsg_on);

    /* Two quick presses, pause, two quick presses: never 3 in a window */
    boot_active(&bms, &in, &out);
    btn_press(&bms, &in, &out, 6000UL, 100UL);
    btn_press(&bms, &in, &out, 6300UL, 100UL);
    btn_press(&bms, &in, &out, 7500UL, 100UL);
    t = btn_press(&bms, &in, &out, 7800UL, 100UL);
    run_until(&bms, &in, &out, t + 2000UL);
    assert(!out.travel_sleep && out.dsg_on);

    /* Exactly at the 800 ms boundary still counts; 850 ms does not */
    boot_active(&bms, &in, &out);
    btn_press(&bms, &in, &out, 6000UL, 100UL);
    btn_press(&bms, &in, &out, 6800UL, 100UL);
    btn_press(&bms, &in, &out, 7600UL, 100UL);
    assert(out.travel_sleep);

    /* A long (held >= 800 ms) press breaks the sequence */
    boot_active(&bms, &in, &out);
    btn_press(&bms, &in, &out, 6000UL, 100UL);
    btn_press(&bms, &in, &out, 6300UL, 1000UL); /* held 1 s */
    t = btn_press(&bms, &in, &out, 7600UL, 100UL);
    run_until(&bms, &in, &out, t + 1000UL);
    assert(!out.travel_sleep && out.dsg_on);

    /* Unhealthy pack (UV) cannot enter travel sleep */
    boot_active(&bms, &in, &out);
    for (int i = 0; i < 10; i++) { in.cell_mv[i] = 2700U; }
    run_until(&bms, &in, &out, 9000UL);
    assert(out.state == BMS_STATE_FAULT_RECOVERABLE);
    btn_press(&bms, &in, &out, 9100UL, 100UL);
    btn_press(&bms, &in, &out, 9400UL, 100UL);
    btn_press(&bms, &in, &out, 9700UL, 100UL);
    assert(!out.travel_sleep);
}

static void test_bms_travel_exit_by_single_press(void)
{
    bms_core_t bms; bms_inputs_t in; bms_outputs_t out;
    boot_active(&bms, &in, &out);
    btn_press(&bms, &in, &out, 6000UL, 100UL);
    btn_press(&bms, &in, &out, 6300UL, 100UL);

    /* 3rd press held for 1.5 s: entry happens, and holding/releasing it never exits */
    in.now_ms = 6600UL; in.button_pressed = true;
    run_until(&bms, &in, &out, 8100UL);
    assert_travel_off(&out);
    in.button_pressed = false;
    run_until(&bms, &in, &out, 8500UL);
    assert_travel_off(&out); /* release of 3rd press does not exit */
    run_until(&bms, &in, &out, 20000UL);
    assert_travel_off(&out); /* stays in travel sleep indefinitely */

    /* Next single press exits and re-enables DSG, showing the SoC display */
    in.now_ms = 20100UL; in.button_pressed = true;
    run_until(&bms, &in, &out, 20200UL);
    assert(!out.travel_sleep);
    assert(out.dsg_on && out.chg_on);
    assert(!out.q12_clamp_active);
    assert(out.led_mask != 0U); /* SoC bars shown */
    in.button_pressed = false;
    run_until(&bms, &in, &out, 21000UL);
    assert(!out.travel_sleep && out.dsg_on);

    /* Can re-enter with another triple-press */
    btn_press(&bms, &in, &out, 22000UL, 100UL);
    btn_press(&bms, &in, &out, 22300UL, 100UL);
    btn_press(&bms, &in, &out, 22600UL, 100UL);
    assert_travel_off(&out);
}

static void test_bms_travel_exit_by_charger(void)
{
    bms_core_t bms; bms_inputs_t in; bms_outputs_t out;
    boot_active(&bms, &in, &out);
    btn_press(&bms, &in, &out, 6000UL, 100UL);
    btn_press(&bms, &in, &out, 6300UL, 100UL);
    btn_press(&bms, &in, &out, 6600UL, 100UL);
    assert_travel_off(&out);

    in.charger_present = true;
    run_until(&bms, &in, &out, 7500UL);
    assert(!out.travel_sleep);
    assert(out.chg_on);
    in.charger_present = false;
    run_until(&bms, &in, &out, 8000UL);
    assert(!out.travel_sleep && out.dsg_on);

    /* Triple-press while the charger is connected does not enter travel sleep */
    in.charger_present = true;
    btn_press(&bms, &in, &out, 9000UL, 100UL);
    btn_press(&bms, &in, &out, 9300UL, 100UL);
    btn_press(&bms, &in, &out, 9600UL, 100UL);
    assert(!out.travel_sleep);
}

static void test_bms_travel_no_conflict_with_5s_fault_reset(void)
{
    bms_core_t bms; bms_outputs_t out;
    bms_core_init(&bms, false, BMS_FAULT_AFE_HW);
    bms_inputs_t in = make_healthy_inputs(0UL, 3800U);
    run_until(&bms, &in, &out, 1000UL);
    assert(out.state == BMS_STATE_FAULT_LATCHED);

    /* Three short presses while latched: no travel sleep, fault stays latched */
    btn_press(&bms, &in, &out, 2000UL, 100UL);
    btn_press(&bms, &in, &out, 2300UL, 100UL);
    btn_press(&bms, &in, &out, 2600UL, 100UL);
    assert(!out.travel_sleep);
    assert(out.state == BMS_STATE_FAULT_LATCHED);

    /* 5 s hold still clears the latched fault, and does not enter travel sleep */
    run_until(&bms, &in, &out, 5000UL);
    in.now_ms = 5100UL; in.button_pressed = true;
    run_until(&bms, &in, &out, 10300UL);
    assert(out.latched_faults == BMS_FAULT_NONE);
    in.button_pressed = false;
    run_until(&bms, &in, &out, 10600UL);
    assert(!out.travel_sleep);
    run_until(&bms, &in, &out, 12000UL);
    assert(out.state == BMS_STATE_ACTIVE && out.dsg_on);

    /* After reset, triple-press works normally */
    btn_press(&bms, &in, &out, 13000UL, 100UL);
    btn_press(&bms, &in, &out, 13300UL, 100UL);
    btn_press(&bms, &in, &out, 13600UL, 100UL);
    assert_travel_off(&out);
}

static void test_bq76930_cc_en_self_heal_helpers(void)
{
    /* Stuck CC_EN=0 with DSG_ON|CHG_ON (observed 0x03 on the bench) */
    assert(bq76930_cc_en_missing(0x03U));
    assert(bq76930_ctrl2_with_cc_en(0x03U) == 0x43U);
    /* FETs both off */
    assert(bq76930_cc_en_missing(0x00U));
    assert(bq76930_ctrl2_with_cc_en(0x00U) == BQ_CTRL2_CC_EN);
    /* DSG only */
    assert(bq76930_ctrl2_with_cc_en(BQ_CTRL2_DSG_ON) == (BQ_CTRL2_DSG_ON | BQ_CTRL2_CC_EN));
    /* Already enabled: no heal needed, value unchanged */
    assert(!bq76930_cc_en_missing(0x43U));
    assert(bq76930_ctrl2_with_cc_en(0x43U) == 0x43U);
    assert(!bq76930_cc_en_missing(BQ_CTRL2_CC_EN));
}

int main(void)
{
    printf("Running Ryobi 40V Open BMS host unit tests...\n");
    RUN_TEST(test_bq76930_crc8);
    RUN_TEST(test_bq76930_conversions);
    RUN_TEST(test_ntc_lookup_and_faults);
    RUN_TEST(test_balancer_non_adjacent_and_alternating);
    RUN_TEST(test_balancer_gates_and_hysteresis);
    RUN_TEST(test_bms_3200mv_gate_and_q12_invariant);
    RUN_TEST(test_bms_ov_ot_ut_protections);
    RUN_TEST(test_bms_5s_button_hold_fault_reset);
    RUN_TEST(test_bms_button_wake_variant);
    RUN_TEST(test_bms_imbalance_glitch_does_not_latch);
    RUN_TEST(test_bms_software_oc_chg_and_dsg);
    RUN_TEST(test_bms_led_boot_button_and_charging);
    RUN_TEST(test_bms_fault_led_code_table);
    RUN_TEST(test_bms_fault_led_patterns);
    RUN_TEST(test_bms_deep_sleep_policy);
    RUN_TEST(test_bms_fault_led_timeout_allows_sleep);
    RUN_TEST(test_bms_fet_overtemp_95c_recoverable);
    RUN_TEST(test_bms_idle_balance_cap_4h);
    RUN_TEST(test_bms_idle_balance_cap_reset_by_charger);
    RUN_TEST(test_bms_idle_balance_natural_finish_allows_sleep);
    RUN_TEST(test_ryobi_packet_and_checksum);
    RUN_TEST(test_ryobi_status_encoding);
    RUN_TEST(test_ryobi_timing_and_presence);
    RUN_TEST(test_ryobi_exact_waveform_us);
    RUN_TEST(test_ryobi_charge_cutoff_hysteresis);
    RUN_TEST(test_bms_travel_triple_press_enters);
    RUN_TEST(test_bms_travel_single_double_slow_no_entry);
    RUN_TEST(test_bms_travel_exit_by_single_press);
    RUN_TEST(test_bms_travel_exit_by_charger);
    RUN_TEST(test_bms_travel_no_conflict_with_5s_fault_reset);
    RUN_TEST(test_bq76930_cc_en_self_heal_helpers);
    printf("All %d unit tests passed!\n", g_tests_passed);
    return 0;
}
