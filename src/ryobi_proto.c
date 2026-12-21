/* Clean-room Ryobi 40V single-wire charger protocol. See ryobi_proto.h for the spec. */

#include "ryobi_proto.h"

uint8_t ryobi_checksum(uint8_t b1, uint8_t b2, uint8_t b3)
{
    return (uint8_t)(b1 ^ b2 ^ b3);
}

void ryobi_build_packet(uint8_t byte1, uint8_t byte2, uint8_t byte3, uint8_t out[4])
{
    out[0] = ryobi_checksum(byte1, byte2, byte3);
    out[1] = byte1;
    out[2] = byte2;
    out[3] = byte3;
}

static uint16_t max_cell(const uint16_t cell_mv[10])
{
    uint16_t m = 0U;
    for (int i = 0; i < 10; i++) {
        if (cell_mv[i] > m) {
            m = cell_mv[i];
        }
    }
    return m;
}

ryobi_charge_status_t ryobi_classify_session(const bms_outputs_t *out,
                                             const uint16_t cell_mv[10],
                                             int16_t cell_temp_dc,
                                             bool cell_ntc_ok,
                                             bool session_active)
{
    if ((out->state == BMS_STATE_FAULT_LATCHED) ||
        (out->latched_faults != BMS_FAULT_NONE) ||
        !cell_ntc_ok) {
        return RYOBI_CHG_DEFECTIVE;
    }
    if (((out->active_faults & BMS_FAULT_OT_CHG) != 0UL) ||
        (cell_temp_dc >= BMS_OT_CHG_CELL_DC)) {
        return RYOBI_CHG_HOT;
    }
    if (((out->active_faults & BMS_FAULT_UT_CHG) != 0UL) ||
        (cell_temp_dc <= BMS_UT_CHG_CELL_DC)) {
        return RYOBI_CHG_COLD;
    }
    uint16_t full_mv = session_active ? RYOBI_FULL_CELL_MV : RYOBI_RECHARGE_HYST_MV;
    if ((max_cell(cell_mv) >= full_mv) ||
        ((out->active_faults & BMS_FAULT_OV) != 0UL)) {
        return RYOBI_CHG_FULL;
    }
    if (cell_temp_dc < RYOBI_COOL_BAND_DC) {
        return RYOBI_CHG_COOL;
    }
    return RYOBI_CHG_READY;
}

ryobi_charge_status_t ryobi_classify(const bms_outputs_t *out,
                                     const uint16_t cell_mv[10],
                                     int16_t cell_temp_dc,
                                     bool cell_ntc_ok)
{
    return ryobi_classify_session(out, cell_mv, cell_temp_dc, cell_ntc_ok, false);
}

void ryobi_status_init(ryobi_status_t *st)
{
    st->status = RYOBI_CHG_DEFECTIVE;
    st->target_code = 0U;
    st->ramp_code = 0U;
    st->transmit = false;
    st->session_active = false;
}

void ryobi_status_update(ryobi_status_t *st, ryobi_charge_status_t s, bool packet_done)
{
    if (s != st->status) {
        st->status = s;
        st->ramp_code = 0U;
    }
    switch (s) {
    case RYOBI_CHG_READY:
        st->target_code = (uint8_t)(RYOBI_REQ_NORMAL_MA / RYOBI_CURRENT_UNIT_MA);
        st->transmit = true;
        st->session_active = true;
        break;
    case RYOBI_CHG_COOL:
        st->target_code = (uint8_t)(RYOBI_REQ_COOL_MA / RYOBI_CURRENT_UNIT_MA);
        st->transmit = true;
        st->session_active = true;
        break;
    case RYOBI_CHG_HOT:
    case RYOBI_CHG_COLD:
        /* Temperature hold: keep session_active so a paused mid-charge cycle
         * resumes toward the 4138 mV cutoff instead of the 4050 mV hysteresis. */
        st->target_code = 0U;
        st->transmit = true;
        break;
    case RYOBI_CHG_FULL:
        st->target_code = 0U;
        st->transmit = true;
        st->session_active = false;
        break;
    case RYOBI_CHG_DEFECTIVE:
    default:
        st->target_code = 0U;
        st->ramp_code = 0U;
        st->transmit = false;
        st->session_active = false;
        return;
    }

    if (st->target_code == 0U) {
        st->ramp_code = 0U;
        return;
    }
    if (st->ramp_code == 0U) {
        st->ramp_code = 1U;
    } else if (packet_done && (st->ramp_code < st->target_code)) {
        st->ramp_code++;
    }
    if (st->ramp_code > st->target_code) {
        st->ramp_code = st->target_code;
    }
}

void ryobi_status_packet(const ryobi_status_t *st, uint8_t out[4])
{
    uint8_t b2 = RYOBI_STATUS_NORMAL;
    uint8_t b3 = RYOBI_STATE_CHARGING;
    switch (st->status) {
    case RYOBI_CHG_HOT:  b2 = RYOBI_STATUS_HOT;  break;
    case RYOBI_CHG_COLD: b2 = RYOBI_STATUS_COLD; break;
    case RYOBI_CHG_COOL: b2 = RYOBI_STATUS_COOL; break;
    case RYOBI_CHG_FULL: b3 = RYOBI_STATE_FULL;  break;
    case RYOBI_CHG_READY:
    case RYOBI_CHG_DEFECTIVE:
    default:
        break;
    }
    ryobi_build_packet(st->ramp_code, b2, b3, out);
}

void ryobi_tx_init(ryobi_tx_t *tx)
{
    tx->charger_present = false;
    for (int i = 0; i < 4; i++) {
        tx->pkt[i] = 0U;
        tx->snap[i] = 0U;
    }
    tx->phase = RYOBI_TX_IDLE;
    tx->ticks_left = 0U;
    tx->bit_index = 0U;
    tx->line_high = false;
    tx->packets_sent = 0U;
}

void ryobi_tx_set_packet(ryobi_tx_t *tx, const uint8_t pkt[4])
{
    for (int i = 0; i < 4; i++) {
        tx->pkt[i] = pkt[i];
    }
}

void ryobi_tx_set_present(ryobi_tx_t *tx, bool present)
{
    tx->charger_present = present;
}

static void snapshot(ryobi_tx_t *tx)
{
    for (int i = 0; i < 4; i++) {
        tx->snap[i] = tx->pkt[i];
    }
    tx->snap[0] = ryobi_checksum(tx->snap[1], tx->snap[2], tx->snap[3]);
}

static bool bit_is_one(const ryobi_tx_t *tx, uint8_t idx)
{
    uint8_t byte = tx->snap[idx >> 3];
    return ((byte >> (idx & 7U)) & 1U) != 0U;
}

bool ryobi_tx_tick(ryobi_tx_t *tx)
{
    if (!tx->charger_present) {
        tx->phase = RYOBI_TX_IDLE;
        tx->ticks_left = 0U;
        tx->bit_index = 0U;
        tx->line_high = false;
        return false;
    }

    if (tx->phase == RYOBI_TX_IDLE) {
        /* Wait RYOBI_PRESENCE_START_TICKS (50 ms) after presence before the first sync. */
        if (tx->ticks_left == 0U) {
            tx->ticks_left = RYOBI_PRESENCE_START_TICKS + 1U;
        }
        tx->ticks_left--;
        if (tx->ticks_left == 0U) {
            tx->phase = RYOBI_TX_SYNC_HIGH;
            tx->ticks_left = RYOBI_SYNC_TICKS;
            tx->line_high = true;
        } else {
            tx->line_high = false;
        }
        return tx->line_high;
    }

    if (tx->ticks_left > 0U) {
        tx->ticks_left--;
    }
    if (tx->ticks_left > 0U) {
        return tx->line_high;
    }

    switch (tx->phase) {
    case RYOBI_TX_SYNC_HIGH:
        snapshot(tx);
        tx->phase = RYOBI_TX_SYNC_LOW;
        tx->ticks_left = RYOBI_SYNC_TICKS;
        tx->line_high = false;
        break;
    case RYOBI_TX_SYNC_LOW:
        tx->bit_index = 0U;
        tx->phase = RYOBI_TX_SEP_HIGH;
        tx->ticks_left = RYOBI_SEP_TICKS;
        tx->line_high = true;
        break;
    case RYOBI_TX_SEP_HIGH:
        if (tx->bit_index < 32U) {
            tx->phase = RYOBI_TX_BIT_LOW;
            tx->ticks_left = bit_is_one(tx, tx->bit_index) ? RYOBI_BIT1_LOW_TICKS : RYOBI_BIT0_LOW_TICKS;
            tx->line_high = false;
        } else {
            tx->phase = RYOBI_TX_GAP;
            tx->ticks_left = RYOBI_GAP_TICKS;
            tx->line_high = false;
            tx->packets_sent++;
        }
        break;
    case RYOBI_TX_BIT_LOW:
        tx->bit_index++;
        tx->phase = RYOBI_TX_SEP_HIGH;
        tx->ticks_left = RYOBI_SEP_TICKS;
        tx->line_high = true;
        break;
    case RYOBI_TX_GAP:
        tx->phase = RYOBI_TX_SYNC_HIGH;
        tx->ticks_left = RYOBI_SYNC_TICKS;
        tx->line_high = true;
        break;
    case RYOBI_TX_END_HIGH:
    case RYOBI_TX_IDLE:
    default:
        tx->phase = RYOBI_TX_IDLE;
        tx->line_high = false;
        break;
    }
    return tx->line_high;
}

void ryobi_presence_init(ryobi_presence_t *p)
{
    p->present = false;
    p->prev_low = false;
    p->high_ms = 0U;
}

bool ryobi_presence_update(ryobi_presence_t *p, bool pio0_8_low, uint16_t elapsed_ms)
{
    if (pio0_8_low) {
        /* Present once the line is seen LOW (insertion pulls PIO0_8 LOW). */
        p->present = true;
        p->high_ms = 0U;
    } else if (p->present) {
        uint32_t h = (uint32_t)p->high_ms + elapsed_ms;
        p->high_ms = (h > 0xFFFFUL) ? 0xFFFFU : (uint16_t)h;
        if (p->high_ms >= RYOBI_REMOVAL_HIGH_MS) {
            p->present = false;
            p->high_ms = 0U;
        }
    }
    p->prev_low = pio0_8_low;
    return p->present;
}
