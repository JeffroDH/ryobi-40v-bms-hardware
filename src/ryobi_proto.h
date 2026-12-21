#ifndef RYOBI_PROTO_H
#define RYOBI_PROTO_H

#include <stdbool.h>
#include <stdint.h>
#include "bms_core.h"

/*
 * Ryobi 40V single-wire charger interface - clean-room wire protocol spec.
 *
 * Pins
 *   PIO0_9   pack -> charger pulse TX. Push-pull output, idle LOW.
 *   PIO0_8   charger presence sense, active LOW. Stock arms on the falling edge
 *            (charger inserted) and treats the line HIGH for >= 500 ms as removed.
 *   PIO0_25  secondary sense (load/tool), active HIGH (idles LOW); not used for charger TX.
 *   PIO0_1   secondary sense/interlock, active HIGH (idles LOW); not used for charger TX.
 *
 * Trigger
 *   The pack transmits only while a charger is present on PIO0_8 (LOW) and the
 *   pack is in its charger-connected state. First packet starts ~50 ms after
 *   presence is established. After each packet the line returns LOW and the next
 *   packet starts 50 ms later. No charger poll is required.
 *
 * Timing (100 us hardware MRT ticks)
 *   idle                      LOW
 *   sync                      HIGH 4.5 ms (45 ticks), LOW 4.5 ms (45 ticks)
 *   each data bit             HIGH 0.5 ms (5 ticks, separator), then
 *                             LOW 0.5 ms (5 ticks) for '0' or
 *                             LOW 1.5 ms (15 ticks) for '1'
 *   end of packet             HIGH 0.5 ms (5 ticks), then LOW
 *   inter-packet gap          LOW 50.0 ms (500 ticks)
 *   32 data bits, LSB first, 4 bytes in order byte0..byte3.
 *   Active packet duration = 9.5 + 32*0.5 + sum(bit lows) ms (~41.5-73.5 ms);
 *   total repeat period with 50 ms gap is ~100 ms.
 *
 * Packet
 *   byte0  checksum = byte1 XOR byte2 XOR byte3
 *   byte1  requested charge current in 50 mA units. Ramps up by 1 per packet
 *          from 1 toward the target (stock normal target 12000 mA -> 240 = 0xF0;
 *          cool-band target 1000 mA -> 20). 0 = no charge requested.
 *   byte2  temperature/status code:
 *            0x19 normal
 *            0x37 charge over-temperature (hot)
 *            0x8A charge under-temperature (cold, <= 0 C)
 *            0x09 cool band (reduced current)
 *   byte3  charge state code:
 *            0x38 charging allowed / in progress
 *            0x78 charge complete (v5: max cell >= 4138 mV during an active
 *                 charge; >= 4050 mV when not already charging, i.e. re-charge
 *                 hysteresis)
 *            0x98 observed when an internal flag is set; meaning not confirmed,
 *                 not emitted by this implementation.
 *   A charger that receives no packets reports the pack as defective, so a
 *   latched/defective pack is signalled by staying silent (line held LOW).
 */

#define RYOBI_TICK_US               100U
#define RYOBI_SYNC_TICKS            45U     /* 4.5 ms */
#define RYOBI_SEP_TICKS             5U      /* 0.5 ms */
#define RYOBI_BIT0_LOW_TICKS        5U      /* 0.5 ms */
#define RYOBI_BIT1_LOW_TICKS        15U     /* 1.5 ms */
#define RYOBI_GAP_TICKS             500U    /* 50.0 ms */
#define RYOBI_PRESENCE_START_TICKS  500U    /* 50.0 ms */
#define RYOBI_REMOVAL_HIGH_MS       500U    /* 500 ms (polled in main loop) */

#define RYOBI_STATUS_NORMAL         0x19U
#define RYOBI_STATUS_HOT            0x37U
#define RYOBI_STATUS_COLD           0x8AU
#define RYOBI_STATUS_COOL           0x09U

#define RYOBI_STATE_CHARGING        0x38U
#define RYOBI_STATE_FULL            0x78U

#define RYOBI_FULL_CELL_MV          4138U   /* active charge-complete cutoff: max cell >= 4138 mV */
#define RYOBI_RECHARGE_HYST_MV      4050U   /* re-charge hysteresis: a new/!active cycle is refused at >= 4050 mV */
#define RYOBI_COOL_BAND_DC          100     /* below 10.0 C and above cold cutoff */
#define RYOBI_REQ_NORMAL_MA         12000U
#define RYOBI_REQ_COOL_MA           1000U
#define RYOBI_CURRENT_UNIT_MA       50U

typedef enum {
    RYOBI_CHG_READY = 0,
    RYOBI_CHG_COOL,
    RYOBI_CHG_HOT,
    RYOBI_CHG_COLD,
    RYOBI_CHG_FULL,
    RYOBI_CHG_DEFECTIVE
} ryobi_charge_status_t;

typedef struct {
    ryobi_charge_status_t status;
    uint8_t  target_code;     /* byte1 target, 50 mA units */
    uint8_t  ramp_code;       /* byte1 currently advertised */
    bool     transmit;        /* false => stay silent (defective) */
    bool     session_active;  /* true while a charge cycle is in progress (incl. temp hold) */
} ryobi_status_t;

typedef enum {
    RYOBI_TX_IDLE = 0,
    RYOBI_TX_SYNC_HIGH,
    RYOBI_TX_SYNC_LOW,
    RYOBI_TX_SEP_HIGH,
    RYOBI_TX_BIT_LOW,
    RYOBI_TX_END_HIGH,
    RYOBI_TX_GAP
} ryobi_tx_phase_t;

typedef struct {
    volatile bool charger_present;
    volatile uint8_t pkt[4];      /* next packet to send (byte0 recomputed at start) */
    uint8_t  snap[4];
    ryobi_tx_phase_t phase;
    uint16_t ticks_left;
    uint8_t  bit_index;
    bool     line_high;
    uint32_t packets_sent;
} ryobi_tx_t;

/* Packet helpers */
uint8_t ryobi_checksum(uint8_t b1, uint8_t b2, uint8_t b3);
void ryobi_build_packet(uint8_t byte1, uint8_t byte2, uint8_t byte3, uint8_t out[4]);

/* Map BMS state to charger status.
 * session_active: true if a charge cycle is already in progress (or paused by a
 * temperature hold after it started). An active session completes at
 * RYOBI_FULL_CELL_MV (4138 mV); otherwise charge is refused at
 * RYOBI_RECHARGE_HYST_MV (4050 mV) and allowed only below it.
 */
ryobi_charge_status_t ryobi_classify_session(const bms_outputs_t *out,
                                             const uint16_t cell_mv[10],
                                             int16_t cell_temp_dc,
                                             bool cell_ntc_ok,
                                             bool session_active);
/* Stateless form: equivalent to session_active == false (fresh plug-in rules). */
ryobi_charge_status_t ryobi_classify(const bms_outputs_t *out,
                                     const uint16_t cell_mv[10],
                                     int16_t cell_temp_dc,
                                     bool cell_ntc_ok);
void ryobi_status_init(ryobi_status_t *st);
/* Update advertised status; advances the byte1 ramp once per completed packet. */
void ryobi_status_update(ryobi_status_t *st, ryobi_charge_status_t s, bool packet_done);
void ryobi_status_packet(const ryobi_status_t *st, uint8_t out[4]);

/* TX waveform engine, advanced once per 100 us (hardware MRT tick). */
void ryobi_tx_init(ryobi_tx_t *tx);
void ryobi_tx_set_packet(ryobi_tx_t *tx, const uint8_t pkt[4]);
void ryobi_tx_set_present(ryobi_tx_t *tx, bool present);
/* Returns the PIO0_9 level to drive after this tick. */
bool ryobi_tx_tick(ryobi_tx_t *tx);

/* Presence detector (polled). */
typedef struct {
    bool present;
    bool prev_low;
    uint16_t high_ms;
} ryobi_presence_t;
void ryobi_presence_init(ryobi_presence_t *p);
bool ryobi_presence_update(ryobi_presence_t *p, bool pio0_8_low, uint16_t elapsed_ms);

#endif /* RYOBI_PROTO_H */
