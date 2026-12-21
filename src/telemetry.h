#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdint.h>
#include "bq76930.h"
#include "bms_core.h"

/*
 * Lightweight zero-printf CSV telemetry over UART0 (115200 8N1).
 * Format:
 *   ms,ST,FLT,LATCH,CHG,DSG,Q12,I_mA,Vpack_mV,C1..C10_mV,RT3_dC,RT1_dC,BAL,S0,C2 ... SENSE,PKT
 */

void telemetry_send_header(void);
void telemetry_send_frame(uint32_t uptime_ms,
                          const bms_outputs_t *out,
                          const bq76930_sample_t *afe,
                          int16_t cell_temp_dc,
                          int16_t fet_temp_dc,
                          uint16_t adc_cell,
                          uint16_t adc_fet,
                          uint8_t sense_nibble,
                          const uint8_t ryobi_pkt[4]);

#endif /* TELEMETRY_H */
