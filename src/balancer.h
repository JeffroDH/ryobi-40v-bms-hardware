#ifndef BALANCER_H
#define BALANCER_H

#include <stdbool.h>
#include <stdint.h>

/*
 * Aggressive passive cell balancer for TI BQ76930 (2 x 5-cell groups).
 * Strictly enforces TI SLUSBK2 non-adjacent cell constraint within each group
 * (CELLBAL1 bits 0..4 for cells 1..5; CELLBAL2 bits 0..4 for cells 6..10).
 */

#define BAL_START_DELTA_MV          15U     /* Start balancing cell when >= min + 15 mV */
#define BAL_STOP_DELTA_MV           10U     /* Stop balancing cell when <= min + 10 mV */
#define BAL_MIN_CELL_MV             3400U   /* Minimum pack floor to allow balancing */
#define BAL_MAX_CELL_TEMP_DC        500     /* 50.0 C max cell temp for balancing */
#define BAL_MAX_FET_TEMP_DC         600     /* 60.0 C max MOSFET temp for balancing */
#define BAL_DISCHARGE_DISABLE_MA    (-500)  /* Disable balancing under real discharge load */
#define BAL_WINDOW_MS               10000UL /* Duty window for alternating blocked adjacent cells */

typedef struct {
    uint16_t eligible_mask;     /* 10-bit hysteresis mask of cells currently needing bleed */
    uint8_t  last_cb1;          /* 5-bit mask applied to CELLBAL1 */
    uint8_t  last_cb2;          /* 5-bit mask applied to CELLBAL2 */
    uint32_t last_switch_ms;    /* Timestamp of last alternating phase toggle */
    bool     alt_phase;         /* Alternates priority between adjacent eligible cells */
} balancer_t;

void balancer_init(balancer_t *bal);

/* Updates balancer state and outputs safe non-adjacent 5-bit masks for CELLBAL1 & CELLBAL2. */
void balancer_update(balancer_t *bal,
                     const uint16_t cell_mv[10],
                     int32_t current_ma,
                     int16_t cell_temp_dc,
                     int16_t fet_temp_dc,
                     bool allow_balance,
                     uint32_t now_ms,
                     uint8_t *out_cb1,
                     uint8_t *out_cb2);

#endif /* BALANCER_H */
