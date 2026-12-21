/*
 * Lightweight integer-only UART0 CSV telemetry formatter (avoids printf Flash bloat).
 */

#include "telemetry.h"
#include "lpc824_hal.h"

static void put_u32(uint32_t v)
{
    char buf[11];
    int idx = 0;
    if (v == 0UL) {
        hal_uart0_putc('0');
        return;
    }
    while (v > 0UL) {
        buf[idx++] = (char)('0' + (v % 10UL));
        v /= 10UL;
    }
    while (idx > 0) {
        hal_uart0_putc(buf[--idx]);
    }
}

static void put_i32(int32_t v)
{
    if (v < 0) {
        hal_uart0_putc('-');
        put_u32((uint32_t)(-v));
    } else {
        put_u32((uint32_t)v);
    }
}

static void put_hex(uint32_t v, int digits)
{
    static const char hex[] = "0123456789ABCDEF";
    for (int i = digits - 1; i >= 0; i--) {
        hal_uart0_putc(hex[(v >> (i * 4)) & 0x0FUL]);
    }
}

void telemetry_send_header(void)
{
    hal_uart0_puts("# RYOBI-40V-OPEN-BMS v0.6 (OP40605 V1.4 clean-room)\r\n");
    hal_uart0_puts("# ms,ST,FLT,LATCH,CHG,DSG,Q12,I_mA,Vpack_mV,C1,C2,C3,C4,C5,C6,C7,C8,C9,C10,RT3_dC,RT1_dC,BAL,S0,C2,A3,A2,SENSE,PKT\r\n");
}

void telemetry_send_frame(uint32_t uptime_ms,
                          const bms_outputs_t *out,
                          const bq76930_sample_t *afe,
                          int16_t cell_temp_dc,
                          int16_t fet_temp_dc,
                          uint16_t adc_cell,
                          uint16_t adc_fet,
                          uint8_t sense_nibble,
                          const uint8_t ryobi_pkt[4])
{
    put_u32(uptime_ms);
    hal_uart0_putc(',');
    put_u32((uint32_t)out->state);
    hal_uart0_putc(',');
    put_hex(out->active_faults, 8);
    hal_uart0_putc(',');
    put_hex(out->latched_faults, 8);
    hal_uart0_putc(',');
    hal_uart0_putc(out->chg_on ? '1' : '0');
    hal_uart0_putc(',');
    hal_uart0_putc(out->dsg_on ? '1' : '0');
    hal_uart0_putc(',');
    hal_uart0_putc(out->q12_clamp_active ? '1' : '0');
    hal_uart0_putc(',');
    put_i32(afe->current_ma);
    hal_uart0_putc(',');
    put_u32(afe->pack_mv);

    for (int i = 0; i < 10; i++) {
        hal_uart0_putc(',');
        put_u32(afe->cell_mv[i]);
    }

    hal_uart0_putc(',');
    put_i32(cell_temp_dc);
    hal_uart0_putc(',');
    put_i32(fet_temp_dc);
    hal_uart0_putc(',');
    uint32_t bal_mask = (uint32_t)out->cellbal1 | ((uint32_t)out->cellbal2 << 5);
    put_hex(bal_mask, 3);
    hal_uart0_putc(',');
    put_hex(afe->sys_stat, 2);
    hal_uart0_putc(',');
    put_hex(afe->sys_ctrl2, 2);
    hal_uart0_putc(',');
    put_u32(adc_cell);
    hal_uart0_putc(',');
    put_u32(adc_fet);
    hal_uart0_putc(',');
    /* SENSE: bit0=PIO0_1, bit1=PIO0_8, bit2=PIO0_25, bit3=PIO0_19 */
    put_hex(sense_nibble & 0x0FU, 1);
    hal_uart0_putc(',');
    /* PKT: last Ryobi charger packet byte0..byte3 (00000000 when silent) */
    for (int i = 0; i < 4; i++) {
        put_hex(ryobi_pkt[i], 2);
    }
    hal_uart0_puts("\r\n");
}
