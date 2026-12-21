/*
 * Clean-room aggressive passive cell balancer for TI BQ76930.
 */

#include "balancer.h"

void balancer_init(balancer_t *bal)
{
    bal->eligible_mask  = 0U;
    bal->last_cb1       = 0U;
    bal->last_cb2       = 0U;
    bal->last_switch_ms = 0UL;
    bal->alt_phase      = false;
}

/*
 * Greedily select highest-voltage non-adjacent cells within a 5-cell group.
 * If prefer_mask != 0, cells in prefer_mask are considered before other eligible cells
 * so cells blocked by an adjacent higher cell get fair bleed time on the alternating window.
 */
static uint8_t select_group_non_adjacent(const uint16_t group_mv[5],
                                         uint8_t eligible_5bit,
                                         uint8_t prefer_5bit)
{
    uint8_t selected = 0U;

    for (int pass = 0; pass < 2; pass++) {
        uint8_t pool = (pass == 0) ? (uint8_t)(eligible_5bit & prefer_5bit)
                                   : eligible_5bit;

        while (pool != 0U) {
            int best_idx = -1;
            uint16_t best_mv = 0U;

            for (int i = 0; i < 5; i++) {
                uint8_t bit = (uint8_t)(1U << i);
                if ((pool & bit) == 0U) {
                    continue;
                }
                /* Check adjacency against already selected cells */
                bool adj_left  = (i > 0) && ((selected & (uint8_t)(1U << (i - 1))) != 0U);
                bool adj_right = (i < 4) && ((selected & (uint8_t)(1U << (i + 1))) != 0U);
                if (adj_left || adj_right) {
                    pool &= (uint8_t)~bit;
                    continue;
                }
                if ((best_idx < 0) || (group_mv[i] > best_mv)) {
                    best_idx = i;
                    best_mv  = group_mv[i];
                }
            }

            if (best_idx < 0) {
                break;
            }
            selected |= (uint8_t)(1U << best_idx);
            pool     &= (uint8_t)~(1U << best_idx);
        }
    }

    /* Hard safety invariant: never allow adjacent bits in a 5-cell group */
    if ((selected & (selected << 1)) != 0U) {
        return 0U;
    }
    return selected;
}

void balancer_update(balancer_t *bal,
                     const uint16_t cell_mv[10],
                     int32_t current_ma,
                     int16_t cell_temp_dc,
                     int16_t fet_temp_dc,
                     bool allow_balance,
                     uint32_t now_ms,
                     uint8_t *out_cb1,
                     uint8_t *out_cb2)
{
    uint16_t min_mv = cell_mv[0];
    for (int i = 1; i < 10; i++) {
        if (cell_mv[i] < min_mv) {
            min_mv = cell_mv[i];
        }
    }

    /* Gate checks: state allowed, voltage floor, thermal limits, not under discharge load */
    if (!allow_balance ||
        (min_mv < BAL_MIN_CELL_MV) ||
        (cell_temp_dc > BAL_MAX_CELL_TEMP_DC) ||
        (fet_temp_dc > BAL_MAX_FET_TEMP_DC) ||
        (current_ma < BAL_DISCHARGE_DISABLE_MA)) {
        bal->eligible_mask = 0U;
        bal->last_cb1      = 0U;
        bal->last_cb2      = 0U;
        *out_cb1           = 0U;
        *out_cb2           = 0U;
        return;
    }

    /* Hysteresis per cell: turn ON at min + 15 mV, keep ON until <= min + 10 mV */
    for (int i = 0; i < 10; i++) {
        uint16_t bit = (uint16_t)(1U << i);
        uint16_t delta = (cell_mv[i] > min_mv) ? (uint16_t)(cell_mv[i] - min_mv) : 0U;
        if ((bal->eligible_mask & bit) != 0U) {
            if (delta <= BAL_STOP_DELTA_MV) {
                bal->eligible_mask &= (uint16_t)~bit;
            }
        } else {
            if (delta >= BAL_START_DELTA_MV) {
                bal->eligible_mask |= bit;
            }
        }
    }

    /* Toggle alternating phase on duty window */
    if ((uint32_t)(now_ms - bal->last_switch_ms) >= BAL_WINDOW_MS) {
        bal->alt_phase      = !bal->alt_phase;
        bal->last_switch_ms = now_ms;
    }

    uint8_t elig1 = (uint8_t)(bal->eligible_mask & 0x1FU);
    uint8_t elig2 = (uint8_t)((bal->eligible_mask >> 5) & 0x1FU);

    /* On alt_phase, prioritize eligible cells that were NOT bleeding in the previous window */
    uint8_t pref1 = bal->alt_phase ? (uint8_t)(elig1 & (uint8_t)~bal->last_cb1) : 0U;
    uint8_t pref2 = bal->alt_phase ? (uint8_t)(elig2 & (uint8_t)~bal->last_cb2) : 0U;

    uint8_t cb1 = select_group_non_adjacent(&cell_mv[0], elig1, pref1);
    uint8_t cb2 = select_group_non_adjacent(&cell_mv[5], elig2, pref2);

    bal->last_cb1 = cb1;
    bal->last_cb2 = cb2;
    *out_cb1      = cb1;
    *out_cb2      = cb2;
}
