/*
 * Clean-room integer lookup table with linear interpolation for 10k B=3435 NTC
 * (10 kOhm pull-up to VDD, NTC to GND, 12-bit ADC).
 */

#include "ntc.h"

typedef struct {
    uint16_t adc;
    int16_t deci_c;
} ntc_point_t;

/* 10 kOhm pull-up to 3.3 V, 10 kOhm NTC (B25/85 = 3435 K) to GND.
 * ADC = round(4095 * R_ntc / (R_ntc + 10000)); R from the beta equation
 * R(T) = 10000 * exp(3435 * (1/(T+273.15) - 1/298.15)).
 * Monotonically decreasing ADC count as temperature increases (-40 C to 120 C, 5 C steps).
 */
static const ntc_point_t s_ntc_lut[] = {
    { 3936U,  -400 }  /*  -40 C, R=248277 ohm */,
    { 3882U,  -350 }  /*  -35 C, R=182221 ohm */,
    { 3813U,  -300 }  /*  -30 C, R=135452 ohm */,
    { 3729U,  -250 }  /*  -25 C, R=101898 ohm */,
    { 3627U,  -200 }  /*  -20 C, R=77523 ohm */,
    { 3507U,  -150 }  /*  -15 C, R=59606 ohm */,
    { 3368U,  -100 }  /*  -10 C, R=46290 ohm */,
    { 3210U,   -50 }  /*   -5 C, R=36290 ohm */,
    { 3037U,     0 }  /*    0 C, R=28704 ohm */,
    { 2850U,    50 }  /*    5 C, R=22897 ohm */,
    { 2654U,   100 }  /*   10 C, R=18410 ohm */,
    { 2451U,   150 }  /*   15 C, R=14916 ohm */,
    { 2248U,   200 }  /*   20 C, R=12171 ohm */,
    { 2048U,   250 }  /*   25 C, R=10000 ohm */,
    { 1854U,   300 }  /*   30 C, R=8269 ohm */,
    { 1669U,   350 }  /*   35 C, R=6881 ohm */,
    { 1496U,   400 }  /*   40 C, R=5759 ohm */,
    { 1337U,   450 }  /*   45 C, R=4847 ohm */,
    { 1191U,   500 }  /*   50 C, R=4101 ohm */,
    { 1059U,   550 }  /*   55 C, R=3488 ohm */,
    {  940U,   600 }  /*   60 C, R=2981 ohm */,
    {  834U,   650 }  /*   65 C, R=2559 ohm */,
    {  740U,   700 }  /*   70 C, R=2207 ohm */,
    {  657U,   750 }  /*   75 C, R=1912 ohm */,
    {  584U,   800 }  /*   80 C, R=1662 ohm */,
    {  519U,   850 }  /*   85 C, R=1451 ohm */,
    {  462U,   900 }  /*   90 C, R=1272 ohm */,
    {  412U,   950 }  /*   95 C, R=1118 ohm */,
    {  368U,  1000 }  /*  100 C, R=987 ohm */,
    {  329U,  1050 }  /*  105 C, R=874 ohm */,
    {  295U,  1100 }  /*  110 C, R=776 ohm */,
    {  265U,  1150 }  /*  115 C, R=692 ohm */,
    {  238U,  1200 }  /*  120 C, R=618 ohm */,
};

#define NTC_LUT_LEN (sizeof(s_ntc_lut) / sizeof(s_ntc_lut[0]))

ntc_status_t ntc_adc_to_deci_c(uint16_t adc12, int16_t *out_deci_c)
{
    if (adc12 < NTC_ADC_SHORT_THRESHOLD) {
        *out_deci_c = 1200; /* Clamp high on short */
        return NTC_FAULT_SHORT;
    }
    if (adc12 > NTC_ADC_OPEN_THRESHOLD) {
        *out_deci_c = -400; /* Clamp low on open */
        return NTC_FAULT_OPEN;
    }

    if (adc12 >= s_ntc_lut[0].adc) {
        *out_deci_c = s_ntc_lut[0].deci_c;
        return NTC_OK;
    }
    if (adc12 <= s_ntc_lut[NTC_LUT_LEN - 1U].adc) {
        *out_deci_c = s_ntc_lut[NTC_LUT_LEN - 1U].deci_c;
        return NTC_OK;
    }

    for (unsigned int i = 0U; i + 1U < NTC_LUT_LEN; i++) {
        uint16_t hi = s_ntc_lut[i].adc;
        uint16_t lo = s_ntc_lut[i + 1U].adc;
        if ((adc12 <= hi) && (adc12 >= lo)) {
            int32_t span = (int32_t)(hi - lo);
            int32_t pos  = (int32_t)(hi - adc12);
            int32_t dt   = (int32_t)(s_ntc_lut[i + 1U].deci_c - s_ntc_lut[i].deci_c);
            *out_deci_c  = (int16_t)(s_ntc_lut[i].deci_c + ((pos * dt + (span / 2)) / span));
            return NTC_OK;
        }
    }

    *out_deci_c = 250;
    return NTC_OK;
}

/* 100 kOhm pull-up + 10 kOhm (B=3950) NTC LUT (-20 C to 100 C, 5 C steps) */
static const ntc_point_t s_ntc100k_lut[] = {
    { 2101U, -200 }  /* -20 C, R=105385 ohm */,
    { 1793U, -150 }  /* -15 C, R=77898 ohm */,
    { 1507U, -100 }  /* -10 C, R=58246 ohm */,
    { 1252U,  -50 }  /*  -5 C, R=44026 ohm */,
    { 1030U,    0 }  /*   0 C, R=33621 ohm */,
    {  843U,   50 }  /*   5 C, R=25925 ohm */,
    {  687U,  100 }  /*  10 C, R=20175 ohm */,
    {  560U,  150 }  /*  15 C, R=15837 ohm */,
    {  456U,  200 }  /*  20 C, R=12535 ohm */,
    {  372U,  250 }  /*  25 C, R=10000 ohm */,
    {  305U,  300 }  /*  30 C, R=8037 ohm */,
    {  250U,  350 }  /*  35 C, R=6506 ohm */,
    {  206U,  400 }  /*  40 C, R=5301 ohm */,
    {  171U,  450 }  /*  45 C, R=4348 ohm */,
    {  142U,  500 }  /*  50 C, R=3588 ohm */,
    {  118U,  550 }  /*  55 C, R=2978 ohm */,
    {   99U,  600 }  /*  60 C, R=2486 ohm */,
    {   84U,  650 }  /*  65 C, R=2086 ohm */,
    {   71U,  700 }  /*  70 C, R=1760 ohm */,
    {   60U,  750 }  /*  75 C, R=1492 ohm */,
    {   51U,  800 }  /*  80 C, R=1270 ohm */,
    {   44U,  850 }  /*  85 C, R=1087 ohm */,
    {   38U,  900 }  /*  90 C, R=934 ohm */,
    {   33U,  950 }  /*  95 C, R=805 ohm */,
    {   28U, 1000 }  /* 100 C, R=698 ohm */
};

#define NTC100K_LUT_LEN (sizeof(s_ntc100k_lut) / sizeof(s_ntc100k_lut[0]))

ntc_status_t ntc_adc100k_to_deci_c(uint16_t adc12, int16_t *out_deci_c)
{
    if (adc12 < NTC_ADC100K_SHORT_THRESHOLD) {
        *out_deci_c = 1200;
        return NTC_FAULT_SHORT;
    }
    if (adc12 > NTC_ADC100K_OPEN_THRESHOLD) {
        *out_deci_c = -400;
        return NTC_FAULT_OPEN;
    }
    if (adc12 >= s_ntc100k_lut[0].adc) {
        *out_deci_c = s_ntc100k_lut[0].deci_c;
        return NTC_OK;
    }
    if (adc12 <= s_ntc100k_lut[NTC100K_LUT_LEN - 1U].adc) {
        *out_deci_c = s_ntc100k_lut[NTC100K_LUT_LEN - 1U].deci_c;
        return NTC_OK;
    }
    for (unsigned int i = 0U; i + 1U < NTC100K_LUT_LEN; i++) {
        uint16_t hi = s_ntc100k_lut[i].adc;
        uint16_t lo = s_ntc100k_lut[i + 1U].adc;
        if ((adc12 <= hi) && (adc12 >= lo)) {
            int32_t span = (int32_t)(hi - lo);
            int32_t pos  = (int32_t)(hi - adc12);
            int32_t dt   = (int32_t)(s_ntc100k_lut[i + 1U].deci_c - s_ntc100k_lut[i].deci_c);
            *out_deci_c  = (int16_t)(s_ntc100k_lut[i].deci_c + ((pos * dt + (span / 2)) / span));
            return NTC_OK;
        }
    }
    *out_deci_c = 250;
    return NTC_OK;
}
