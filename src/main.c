/*
 * Ryobi 40V OP40605 V1.4 Clean-Room Source-Available BMS Firmware
 * Target: NXP LPC824M201JHI33 + TI BQ7693003
 */

#include <stdbool.h>
#include <stdint.h>

#include "board_op40605_v14.h"
#include "lpc824_hal.h"
#include "bq76930.h"
#include "ntc.h"
#include "bms_core.h"
#include "telemetry.h"
#include "ryobi_proto.h"

#define LOOP_PERIOD_MS          50UL
#define TELEMETRY_PERIOD_MS     500UL
#define WWDT_TIMEOUT_MS         4000UL

/* v0.8: re-enable the BQ76930 continuous coulomb counter (CC_EN), preserving the
 * CHG_ON / DSG_ON bits. If the read or write fails, recover the I2C bus and retry once. */
static bool restore_cc_en(const bq76930_dev_t *afe)
{
    for (uint8_t attempt = 0U; attempt < 2U; attempt++) {
        uint8_t ctrl2 = 0U;
        if (bq76930_read_reg(afe, BQ_REG_SYS_CTRL2, &ctrl2) &&
            bq76930_write_reg(afe, BQ_REG_SYS_CTRL2, bq76930_ctrl2_with_cc_en(ctrl2))) {
            return true;
        }
        if (attempt == 0U) {
            hal_i2c0_recover();
        }
    }
    return false;
}

int main(void)
{
    hal_init();
    hal_wwdt_init(WWDT_TIMEOUT_MS);

    /* Ensure Q12 DSG-kill clamp is active on boot */
    hal_q12_set_clamp(true);

    /* Load persistent latched fault record from Sector 31 if valid */
    flash_fault_log_t log_rec;
    uint32_t boot_latched = BMS_FAULT_NONE;
    uint32_t fault_count  = 0UL;
    if (hal_flash_log_read(&log_rec)) {
        boot_latched = log_rec.latched_faults;
        fault_count  = log_rec.fault_count;
    }

    bms_core_t bms;
    bms_core_init(&bms, (CONFIG_REQUIRE_BUTTON_WAKE != 0), boot_latched);

    const bq76930_bus_t bus = {
        .write      = hal_i2c0_write,
        .write_read = hal_i2c0_write_read
    };

    bq76930_dev_t afe;
    bool afe_ready = bq76930_init(&afe, &bus, BQ76930_I2C_ADDR,
                                  (BQ76930_CRC_ENABLED != 0U), BOARD_SHUNT_UOHM);
    if (afe_ready) {
        (void)bq76930_configure_protections(&afe, BMS_OV_HW_MV, BMS_UV_HW_MV);
    }

    hal_ryobi_tx_init();
    ryobi_presence_t presence;
    ryobi_presence_init(&presence);
    ryobi_status_t ryobi;
    ryobi_status_init(&ryobi);
    uint8_t ryobi_pkt[4] = {0U, 0U, 0U, 0U};

    telemetry_send_header();
    hal_sleep_init();

    bq76930_sample_t sample = {0};
    uint32_t last_loop_ms   = hal_millis();
    uint32_t last_telem_ms  = last_loop_ms;
    uint8_t  last_cb1       = 0xFFU;
    uint8_t  last_cb2       = 0xFFU;
    bool     last_chg       = false;
    bool     last_dsg       = false;
    bool     alert_prev_high = false;
    uint32_t last_activity_ms = last_loop_ms;
    uint32_t wake_ms          = 0UL;
    bool     woke_from_sleep  = false;
    bool     cc_fresh_since_wake = true;
    char     cmd_buf[8];
    uint8_t  cmd_len        = 0U;

    while (1) {
        /* Poll UART0 for "!ISP\n" command to enter ROM bootloader cleanly */
        char rx_ch;
        while (hal_uart0_getc_nonblock(&rx_ch)) {
            last_activity_ms = hal_millis(); /* UART RX keeps the MCU awake */
            if (rx_ch == '\r' || rx_ch == '\n') {
                if (cmd_len == 4U &&
                    cmd_buf[0] == '!' && cmd_buf[1] == 'I' &&
                    cmd_buf[2] == 'S' && cmd_buf[3] == 'P') {
                    hal_q12_set_clamp(true);
                    if (afe_ready) {
                        (void)bq76930_set_fets(&afe, false, false);
                        (void)bq76930_set_cellbal(&afe, 0U, 0U);
                    }
                    hal_reinvoke_isp();
                }
                cmd_len = 0U;
            } else if (cmd_len < sizeof(cmd_buf)) {
                cmd_buf[cmd_len++] = rx_ch;
            } else {
                cmd_len = 0U;
            }
        }

        uint32_t now = hal_millis();
        /* BQ76930 ALERT (PIO0_19, active-HIGH): on a rising edge run the control
         * step immediately instead of waiting for the next 50 ms tick. */
        bool alert_high = hal_afe_alert_is_high();
        bool alert_edge = alert_high && !alert_prev_high;
        alert_prev_high = alert_high;
        if (!alert_edge && ((uint32_t)(now - last_loop_ms) < LOOP_PERIOD_MS)) {
            continue;
        }
        last_loop_ms = now;
        hal_wwdt_feed();

        /* Re-attempt AFE init if it failed at boot */
        if (!afe_ready) {
            hal_i2c0_recover();
            afe_ready = bq76930_init(&afe, &bus, BQ76930_I2C_ADDR,
                                     (BQ76930_CRC_ENABLED != 0U), BOARD_SHUNT_UOHM);
            if (afe_ready) {
                (void)bq76930_configure_protections(&afe, BMS_OV_HW_MV, BMS_UV_HW_MV);
            }
        }

        bool comm_ok = afe_ready && bq76930_sample(&afe, &sample);
        if (!comm_ok) {
            hal_i2c0_recover();
        }

        /* Read real board NTCs on LPC824 ADC (RT3 cell = ADC3, RT1 MOSFET = ADC2) */
        uint16_t adc_cell = hal_adc_read(ADC_CH_RT3_CELL);
        uint16_t adc_fet  = hal_adc_read(ADC_CH_RT1_MOSFET);
        int16_t cell_temp_dc = 250;
        int16_t fet_temp_dc  = 250;
        ntc_status_t cell_ntc = ntc_adc_to_deci_c(adc_cell, &cell_temp_dc);
        ntc_status_t fet_ntc  = ntc_adc_to_deci_c(adc_fet, &fet_temp_dc);

        /* Ryobi charger handshake on PIO0_9, gated by PIO0_8 charger presence (LOW). */
        bool chg_present = ryobi_presence_update(&presence,
                                                !hal_gpio_read(PIN_SENSE_CHARGER),
                                                (uint16_t)LOOP_PERIOD_MS);

        bms_inputs_t in = {
            .now_ms          = now,
            .afe_comm_ok     = comm_ok,
            .afe_sys_stat    = sample.sys_stat,
            .current_ma      = sample.current_ma,
            .cell_ntc_status = cell_ntc,
            .cell_temp_dc    = cell_temp_dc,
            .fet_ntc_status  = fet_ntc,
            .fet_temp_dc     = fet_temp_dc,
            .button_pressed  = hal_button_is_pressed(),
            .charger_present = chg_present || !hal_gpio_read(PIN_SENSE_CHARGER)
        };
        for (int i = 0; i < 10; i++) {
            in.cell_mv[i] = sample.cell_mv[i];
        }

        if (comm_ok && sample.cc_updated) {
            cc_fresh_since_wake = true;
        }

        /* v0.8 CC_EN self-heal: if a wake-time restore failed, CC_EN stays 0,
         * CC_READY never fires and cc_fresh_since_wake would block Power-Down
         * forever. Whenever the sampled SYS_CTRL2 shows CC_EN clear while awake,
         * set it again, keeping the current CHG_ON / DSG_ON bits. */
        if (comm_ok && bq76930_cc_en_missing(sample.sys_ctrl2)) {
            if (bq76930_write_reg(&afe, BQ_REG_SYS_CTRL2,
                                  bq76930_ctrl2_with_cc_en(sample.sys_ctrl2))) {
                sample.sys_ctrl2 = bq76930_ctrl2_with_cc_en(sample.sys_ctrl2);
            }
        }

        bms_outputs_t out;
        bms_core_step(&bms, &in, &out);

        /* Enforce gate-drive ordering:
         * - Turning DSG OFF: clamp Q12 HIGH first, then clear AFE DSG_ON.
         * - Turning DSG ON:  set AFE DSG_ON first, then release Q12 LOW.
         */
        if (out.q12_clamp_active) {
            hal_q12_set_clamp(true);
        }

        if (comm_ok) {
            if (out.clear_afe_stat_req) {
                (void)bq76930_clear_sys_stat(&afe, BQ_STAT_FAULT_MASK);
            }

            if ((out.chg_on != last_chg) || (out.dsg_on != last_dsg)) {
                if (bq76930_set_fets(&afe, out.chg_on, out.dsg_on)) {
                    last_chg = out.chg_on;
                    last_dsg = out.dsg_on;
                }
            }

            if ((out.cellbal1 != last_cb1) || (out.cellbal2 != last_cb2)) {
                if (bq76930_set_cellbal(&afe, out.cellbal1, out.cellbal2)) {
                    last_cb1 = out.cellbal1;
                    last_cb2 = out.cellbal2;
                }
            }
        }

        if (!out.q12_clamp_active && comm_ok && last_dsg) {
            hal_q12_set_clamp(false);
        }

        /* Persist fault log updates to Sector 31 */
        if (out.persist_latch_req || out.persist_clear_req) {
            flash_fault_log_t rec = {0};
            rec.latched_faults = out.persist_clear_req ? BMS_FAULT_NONE : out.latched_faults;
            rec.fault_count    = out.persist_latch_req ? (fault_count + 1UL) : fault_count;
            rec.last_uptime_ms = now;
            if (hal_flash_log_write(&rec)) {
                fault_count = rec.fault_count;
            }
        }

        hal_leds_set_mask(out.led_mask);

        /* Charger presence (chg_present) was sampled before the control step above. */
        bool pkt_done = hal_ryobi_tx_take_packet_done();
        if (!chg_present) {
            /* Charger removed: end the charge session so the next plug-in uses
             * the 4050 mV re-charge hysteresis. */
            ryobi_status_init(&ryobi);
        }
        ryobi_charge_status_t rs = ryobi_classify_session(&out, in.cell_mv, cell_temp_dc,
                                                         cell_ntc == NTC_OK,
                                                         chg_present && ryobi.session_active);
        ryobi_status_update(&ryobi, rs, pkt_done);
        if (!chg_present) {
            ryobi.session_active = false;
        }
        if (chg_present && ryobi.transmit && comm_ok) {
            ryobi_status_packet(&ryobi, ryobi_pkt);
            hal_ryobi_tx_set_packet(ryobi_pkt);
            hal_ryobi_tx_set_present(true);
        } else {
            hal_ryobi_tx_set_present(false);
            for (int i = 0; i < 4; i++) {
                ryobi_pkt[i] = 0U;
            }
        }

        /* ---------------- Deep-Sleep policy ---------------- */
        {
            bool chg_pin_low  = !hal_gpio_read(PIN_SENSE_CHARGER);
            /* PIO0_25 / PIO0_1 are active-HIGH on OP40605 V1.4 (both idle LOW, SENSE=2). */
            bool tool_active  = hal_gpio_read(PIN_SENSE_LOAD) || hal_gpio_read(PIN_SENSE_INTERLOCK);
            bool btn_low      = hal_button_is_pressed();
            int32_t imag      = (in.current_ma < 0) ? -in.current_ma : in.current_ma;
            /* v0.8 travel sleep: a connected tool/inverter may assert the tool-sense
             * pins; DSG is OFF anyway, so tool sense does not count as activity. */
            if (out.travel_sleep) {
                tool_active = false;
            }
            if ((imag > BMS_SLEEP_CURRENT_MA) || chg_pin_low || chg_present || tool_active ||
                btn_low || (out.cellbal1 != 0U) || (out.cellbal2 != 0U) ||
                (out.led_mask != 0U)) {
                last_activity_ms = now;
            }

            bms_sleep_inputs_t si = {
                .now_ms           = now,
                .last_activity_ms = last_activity_ms,
                .wake_ms          = wake_ms,
                .woke_from_sleep  = woke_from_sleep,
                .current_ma       = in.current_ma,
                .charger_present  = chg_pin_low || chg_present,
                .tool_sense_active = tool_active,
                .button_pressed   = btn_low,
                .led_mask         = out.led_mask,
                .cellbal1         = out.cellbal1,
                .cellbal2         = out.cellbal2,
                .state            = out.state,
                .afe_ready        = comm_ok && cc_fresh_since_wake,
                .travel_sleep     = out.travel_sleep
            };

            if (bms_can_enter_sleep(&si)) {
                /* Disable the BQ76930 coulomb counter so CC_READY does not assert
                 * ALERT every 250 ms; keep CHG_ON/DSG_ON as they are. */
                uint8_t ctrl2 = 0U;
                if (bq76930_read_reg(&afe, BQ_REG_SYS_CTRL2, &ctrl2) &&
                    bq76930_write_reg(&afe, BQ_REG_SYS_CTRL2, (uint8_t)(ctrl2 & (uint8_t)~BQ_CTRL2_CC_EN))) {
                    (void)bq76930_clear_sys_stat(&afe, BQ_STAT_CC_READY);

                    /* A conversion already in flight when CC_EN was cleared still
                     * completes (up to 250 ms later) and sets CC_READY, which raises
                     * ALERT and would wake us straight back up (# WAKE ALERT loop).
                     * Drain it: poll SYS_STAT for up to 270 ms. */
                    bool sleep_ok = true;
                    for (uint32_t waited_ms = 0U; waited_ms < 270U; waited_ms += 5U) {
                        uint8_t st = 0U;
                        hal_delay_ms(5U);
                        hal_wwdt_feed();
                        if (!bq76930_read_reg(&afe, BQ_REG_SYS_STAT, &st)) {
                            sleep_ok = false; /* I2C error: let the main loop recover */
                            break;
                        }
                        if ((st & (BQ_STAT_SCD | BQ_STAT_OCD | BQ_STAT_OV |
                                   BQ_STAT_UV | BQ_STAT_DEVICE_XREADY)) != 0U) {
                            sleep_ok = false; /* real AFE fault: handle it awake */
                            break;
                        }
                        if ((st & BQ_STAT_CC_READY) != 0U) {
                            /* Final in-flight conversion finished; clear it. */
                            (void)bq76930_clear_sys_stat(&afe, BQ_STAT_CC_READY);
                            break;
                        }
                    }
                    if (sleep_ok && hal_gpio_read(PIN_AFE_ALERT)) {
                        sleep_ok = false; /* ALERT still HIGH: would wake immediately */
                    }
                    if (!sleep_ok) {
                        /* Abort sleep: re-enable continuous CC and stay awake. */
                        if (bq76930_read_reg(&afe, BQ_REG_SYS_CTRL2, &ctrl2)) {
                            (void)bq76930_write_reg(&afe, BQ_REG_SYS_CTRL2,
                                                    (uint8_t)(ctrl2 | BQ_CTRL2_CC_EN));
                        }
                    } else {
                    hal_uart0_puts("# SLEEP\r\n");
                    uint32_t wf = hal_deep_sleep();

                    /* Re-enable continuous CC, preserving the FET bits.
                     * v0.8: retry once after an I2C bus recovery; if it still fails,
                     * the main-loop self-heal below restores CC_EN. */
                    (void)restore_cc_en(&afe);

                    now = hal_millis();
                    wake_ms = now;
                    woke_from_sleep = true;
                    cc_fresh_since_wake = false;
                    sample.cc_updated = false;
                    last_loop_ms = now - LOOP_PERIOD_MS; /* sample immediately */
                    if ((wf & (HAL_WAKE_BUTTON | HAL_WAKE_CHARGER | HAL_WAKE_TOOL | HAL_WAKE_UART)) != 0UL) {
                        last_activity_ms = now;
                    }
                    hal_uart0_puts("# WAKE");
                    if ((wf & HAL_WAKE_BUTTON) != 0UL)  { hal_uart0_puts(" BTN"); }
                    if ((wf & HAL_WAKE_CHARGER) != 0UL) { hal_uart0_puts(" CHG"); }
                    if ((wf & HAL_WAKE_TOOL) != 0UL)    { hal_uart0_puts(" TOOL"); }
                    if ((wf & HAL_WAKE_ALERT) != 0UL)   { hal_uart0_puts(" ALERT"); }
                    if ((wf & HAL_WAKE_UART) != 0UL)    { hal_uart0_puts(" UART"); }
                    if ((wf & HAL_WAKE_WKT) != 0UL)     { hal_uart0_puts(" WKT"); }
                    hal_uart0_puts("\r\n");
                    }
                }
            }
        }

        if ((uint32_t)(now - last_telem_ms) >= TELEMETRY_PERIOD_MS) {
            last_telem_ms = now;
            telemetry_send_frame(now, &out, &sample, cell_temp_dc, fet_temp_dc, adc_cell, adc_fet,
                                 hal_read_sense_pins(), ryobi_pkt);
        }
    }
}
