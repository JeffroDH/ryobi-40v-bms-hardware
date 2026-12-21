#ifndef NTC_H
#define NTC_H

#include <stdbool.h>
#include <stdint.h>

/*
 * 10 kOhm (B25/85 = 3435 K) NTC thermistor conversion for 12-bit ADC (0..4095).
 * - ntc_adc_to_deci_c():     10 kOhm pull-up to VDD, NTC to GND (e.g. RT1 MOSFET NTC)
 * - ntc_adc100k_to_deci_c(): legacy 100 kOhm pull-up table (B=3950 K); NOT used on OP40605 V1.4,
 *   where both RT1 and RT3 use 10 kOhm pull-ups.
 * Returns temperature in tenths of degrees Celsius (e.g. 235 = 23.5 C).
 */

#define NTC_ADC_SHORT_THRESHOLD         100U    /* 10k pull-up: below this -> shorted */
#define NTC_ADC_OPEN_THRESHOLD          3995U   /* 10k pull-up: above this -> open */
#define NTC_ADC100K_SHORT_THRESHOLD     12U     /* 100k pull-up: below this -> shorted */
#define NTC_ADC100K_OPEN_THRESHOLD      3995U   /* 100k pull-up: above this -> open */

typedef enum {
    NTC_OK = 0,
    NTC_FAULT_SHORT,
    NTC_FAULT_OPEN
} ntc_status_t;

ntc_status_t ntc_adc_to_deci_c(uint16_t adc12, int16_t *out_deci_c);
ntc_status_t ntc_adc100k_to_deci_c(uint16_t adc12, int16_t *out_deci_c);

#endif /* NTC_H */
