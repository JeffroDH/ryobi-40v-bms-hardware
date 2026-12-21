/*
 * Clean-room TI BQ7693003 (10S AFE) driver.
 * Written strictly from TI SLUSBK2 datasheet.
 */

#include "bq76930.h"

/* ---------------- Pure Protocol & Conversion Helpers ---------------- */

uint8_t bq76930_crc8(const uint8_t *data, size_t len)
{
    /* Polynomial x^8 + x^2 + x + 1 (0x07), initial value 0x00 (SLUSBK2 7.3.1.2.1) */
    uint8_t crc = 0x00U;
    for (size_t i = 0U; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            if ((crc & 0x80U) != 0U) {
                crc = (uint8_t)((crc << 1) ^ 0x07U);
            } else {
                crc = (uint8_t)(crc << 1);
            }
        }
    }
    return crc;
}

uint16_t bq76930_decode_gain_uv(uint8_t adcgain1, uint8_t adcgain2)
{
    /* ADCGAIN = 365 uV + [ADCGAIN1[3:2] << 3 | ADCGAIN2[7:5]] (SLUSBK2 7.3.1.1.17) */
    uint16_t bits = (uint16_t)(((adcgain1 & 0x0CU) << 1) | ((adcgain2 & 0xE0U) >> 5));
    return (uint16_t)(365U + bits);
}

uint16_t bq76930_adc_to_cell_mv(uint16_t adc14, uint16_t gain_uv, int8_t offset_mv)
{
    /* V_cell (mV) = (ADC * GAIN_uV) / 1000 + ADCOFFSET (SLUSBK2 7.3.1.1.10) */
    int32_t mv = ((int32_t)(adc14 & 0x3FFFU) * (int32_t)gain_uv + 500) / 1000 + (int32_t)offset_mv;
    if (mv < 0) {
        return 0U;
    }
    return (uint16_t)mv;
}

uint32_t bq76930_adc_to_pack_mv(uint16_t adc16, uint16_t gain_uv, int8_t offset_mv)
{
    /* V_bat (mV) = 4 * GAIN_uV * ADC / 1000 + 10 * ADCOFFSET (SLUSBK2 7.3.1.1.11) */
    int32_t mv = ((int32_t)adc16 * (int32_t)gain_uv * 4 + 500) / 1000 + (10 * (int32_t)offset_mv);
    if (mv < 0) {
        return 0UL;
    }
    return (uint32_t)mv;
}

int32_t bq76930_cc_to_ma(int16_t cc_raw, int32_t shunt_uohm)
{
    /* CC LSB = 8.44 uV across shunt (SLUSBK2 7.3.1.1.15).
     * I_mA = (cc_raw * 8.44 uV) / (shunt_uohm * 1e-6) * 1000 = (cc_raw * 8440) / shunt_uohm
     */
    if (shunt_uohm <= 0) {
        return 0;
    }
    int64_t num = (int64_t)cc_raw * 8440LL;
    return (int32_t)(num / (int64_t)shunt_uohm);
}

uint8_t bq76930_calc_ov_trip(uint16_t ov_mv, uint16_t gain_uv, int8_t offset_mv)
{
    /* OV_TRIP holds bits [11:4] of 14-bit threshold 10_XXXXXXXX_1000 */
    int32_t target = (int32_t)ov_mv - (int32_t)offset_mv;
    if (target < 0) {
        target = 0;
    }
    uint32_t adc = (uint32_t)((target * 1000L) / (int32_t)gain_uv);
    if (adc < 0x2008UL) {
        adc = 0x2008UL;
    }
    if (adc > 0x2FF8UL) {
        adc = 0x2FF8UL;
    }
    return (uint8_t)((adc >> 4) & 0xFFU);
}

uint8_t bq76930_calc_uv_trip(uint16_t uv_mv, uint16_t gain_uv, int8_t offset_mv)
{
    /* UV_TRIP holds bits [11:4] of 14-bit threshold 01_XXXXXXXX_0000 */
    int32_t target = (int32_t)uv_mv - (int32_t)offset_mv;
    if (target < 0) {
        target = 0;
    }
    uint32_t adc = (uint32_t)((target * 1000L) / (int32_t)gain_uv);
    if (adc < 0x1000UL) {
        adc = 0x1000UL;
    }
    if (adc > 0x1FF0UL) {
        adc = 0x1FF0UL;
    }
    return (uint8_t)((adc >> 4) & 0xFFU);
}

/* ---------------- Low-Level I2C Register Access ---------------- */

bool bq76930_write_reg(const bq76930_dev_t *dev, uint8_t reg, uint8_t val)
{
    if (dev->crc_enabled) {
        uint8_t crc_in[3] = { (uint8_t)(dev->i2c_addr << 1), reg, val };
        uint8_t frame[3]  = { reg, val, bq76930_crc8(crc_in, 3U) };
        return dev->bus.write(dev->i2c_addr, frame, 3U);
    } else {
        uint8_t frame[2] = { reg, val };
        return dev->bus.write(dev->i2c_addr, frame, 2U);
    }
}

bool bq76930_read_block(const bq76930_dev_t *dev, uint8_t start_reg, uint8_t *buf, size_t len)
{
    if ((len == 0U) || (len > 32U)) {
        return false;
    }

    if (!dev->crc_enabled) {
        return dev->bus.write_read(dev->i2c_addr, &start_reg, 1U, buf, len);
    }

    uint8_t raw[64];
    if (!dev->bus.write_read(dev->i2c_addr, &start_reg, 1U, raw, len * 2U)) {
        return false;
    }

    /* First byte CRC covers [addr_r, data0]; subsequent bytes cover [data_k] only */
    uint8_t addr_r = (uint8_t)((dev->i2c_addr << 1) | 1U);
    uint8_t first_in[2] = { addr_r, raw[0] };
    if (bq76930_crc8(first_in, 2U) != raw[1]) {
        return false;
    }
    buf[0] = raw[0];

    for (size_t i = 1U; i < len; i++) {
        uint8_t d = raw[i * 2U];
        uint8_t c = raw[i * 2U + 1U];
        if (bq76930_crc8(&d, 1U) != c) {
            return false;
        }
        buf[i] = d;
    }
    return true;
}

bool bq76930_read_reg(const bq76930_dev_t *dev, uint8_t reg, uint8_t *val)
{
    return bq76930_read_block(dev, reg, val, 1U);
}

/* ---------------- Device Configuration & Sampling ---------------- */

/* Platform delay hook. Weak default (host builds) does nothing; the LPC824 HAL
 * overrides it with hal_delay_ms(). */
__attribute__((weak)) void bq76930_platform_delay_ms(uint32_t ms)
{
    (void)ms;
}


bool bq76930_init(bq76930_dev_t *dev, const bq76930_bus_t *bus,
                  uint8_t addr7, bool crc_enabled, int32_t shunt_uohm)
{
    dev->bus         = *bus;
    dev->i2c_addr    = addr7;
    dev->crc_enabled = crc_enabled;
    dev->shunt_uohm  = shunt_uohm;
    dev->adc_gain_uv = 365U;
    dev->adc_offset_mv = 0;

    uint8_t gain1 = 0U, gain2 = 0U, off = 0U;
    if (!bq76930_read_reg(dev, BQ_REG_ADCGAIN1, &gain1) ||
        !bq76930_read_reg(dev, BQ_REG_ADCOFFSET, &off)  ||
        !bq76930_read_reg(dev, BQ_REG_ADCGAIN2, &gain2)) {
        return false;
    }

    dev->adc_gain_uv   = bq76930_decode_gain_uv(gain1, gain2);
    dev->adc_offset_mv = (int8_t)off;

    /*
     * Startup retry loop (up to 10 attempts, ~20 ms apart):
     * write required CC_CFG = 0x19 (SLUSBK2 7.3.1.1.9) and clear SYS_STAT fault bits
     * (write-1-to-clear, mask 0x3F) until DEVICE_XREADY (bit 5) reads back clear.
     */
    bool xready_clear = false;
    for (unsigned int attempt = 0U; attempt < BQ_STARTUP_MAX_ATTEMPTS; attempt++) {
        bool wrote = bq76930_write_reg(dev, BQ_REG_CC_CFG, 0x19U) &&
                     bq76930_clear_sys_stat(dev, BQ_STAT_STARTUP_CLEAR_MASK);
        uint8_t stat = 0U;
        if (wrote && bq76930_read_reg(dev, BQ_REG_SYS_STAT, &stat) &&
            ((stat & BQ_STAT_DEVICE_XREADY) == 0U)) {
            xready_clear = true;
            break;
        }
        if ((attempt + 1U) < BQ_STARTUP_MAX_ATTEMPTS) {
            bq76930_platform_delay_ms(BQ_STARTUP_RETRY_MS);
        }
    }
    if (!xready_clear) {
        return false;
    }

    /* Enable ADC (ADC_EN=1) and die temp (external NTCs are read via LPC824 ADC) */
    if (!bq76930_write_reg(dev, BQ_REG_SYS_CTRL1, BQ_CTRL1_ADC_EN)) {
        return false;
    }

    /* Start with FETs OFF, continuous Coulomb Counter enabled */
    if (!bq76930_write_reg(dev, BQ_REG_SYS_CTRL2, BQ_CTRL2_CC_EN)) {
        return false;
    }

    /* Ensure all cell balance FETs are OFF at boot */
    if (!bq76930_set_cellbal(dev, 0U, 0U)) {
        return false;
    }

    return true;
}

bool bq76930_configure_protections(bq76930_dev_t *dev, uint16_t hw_ov_mv, uint16_t hw_uv_mv)
{
    /* PROTECT1 = 0x9F: RSNS=1, SCD_D=01 (100 us), SCD_T=111 (200 mV -> 200 A @ 1 mOhm RS1) */
    const uint8_t protect1 = 0x9FU;
    /* PROTECT2 = 0x4F: OCD_D=100 (320 ms), OCD_T=1111 (100 mV -> 100 A @ 1 mOhm RS1) */
    const uint8_t protect2 = 0x4FU;
    /* PROTECT3 = 0x00: UV_D=00 (1 s), OV_D=00 (1 s) */
    const uint8_t protect3 = 0x00U;

    uint8_t ov_trip = bq76930_calc_ov_trip(hw_ov_mv, dev->adc_gain_uv, dev->adc_offset_mv);
    uint8_t uv_trip = bq76930_calc_uv_trip(hw_uv_mv, dev->adc_gain_uv, dev->adc_offset_mv);

    return bq76930_write_reg(dev, BQ_REG_PROTECT1, protect1) &&
           bq76930_write_reg(dev, BQ_REG_PROTECT2, protect2) &&
           bq76930_write_reg(dev, BQ_REG_PROTECT3, protect3) &&
           bq76930_write_reg(dev, BQ_REG_OV_TRIP, ov_trip)   &&
           bq76930_write_reg(dev, BQ_REG_UV_TRIP, uv_trip);
}

bool bq76930_clear_sys_stat(const bq76930_dev_t *dev, uint8_t mask)
{
    return bq76930_write_reg(dev, BQ_REG_SYS_STAT, mask);
}

bool bq76930_set_fets(const bq76930_dev_t *dev, bool chg_on, bool dsg_on)
{
    uint8_t ctrl2 = BQ_CTRL2_CC_EN;
    if (chg_on) {
        ctrl2 |= BQ_CTRL2_CHG_ON;
    }
    if (dsg_on) {
        ctrl2 |= BQ_CTRL2_DSG_ON;
    }
    return bq76930_write_reg(dev, BQ_REG_SYS_CTRL2, ctrl2);
}

bool bq76930_set_cellbal(const bq76930_dev_t *dev, uint8_t cb1_mask, uint8_t cb2_mask)
{
    /* Defensive check: reject any adjacent bits in either 5-cell group */
    cb1_mask &= 0x1FU;
    cb2_mask &= 0x1FU;
    if (((cb1_mask & (cb1_mask << 1)) != 0U) || ((cb2_mask & (cb2_mask << 1)) != 0U)) {
        return false;
    }
    return bq76930_write_reg(dev, BQ_REG_CELLBAL1, cb1_mask) &&
           bq76930_write_reg(dev, BQ_REG_CELLBAL2, cb2_mask);
}

bool bq76930_sample(const bq76930_dev_t *dev, bq76930_sample_t *out)
{
    uint8_t stat = 0U, ctrl2 = 0U;
    uint8_t vc_raw[20];
    uint8_t bat_raw[2];

    if (!bq76930_read_reg(dev, BQ_REG_SYS_STAT, &stat)   ||
        !bq76930_read_reg(dev, BQ_REG_SYS_CTRL2, &ctrl2) ||
        !bq76930_read_block(dev, BQ_REG_VC1_HI, vc_raw, 20U) ||
        !bq76930_read_block(dev, BQ_REG_BAT_HI, bat_raw, 2U)) {
        return false;
    }

    out->sys_stat  = stat;
    out->sys_ctrl2 = ctrl2;

    uint16_t min_mv = 0xFFFFU;
    uint16_t max_mv = 0U;
    for (int i = 0; i < 10; i++) {
        uint16_t adc14 = (uint16_t)(((uint16_t)(vc_raw[i * 2] & 0x3FU) << 8) | vc_raw[i * 2 + 1]);
        uint16_t mv = bq76930_adc_to_cell_mv(adc14, dev->adc_gain_uv, dev->adc_offset_mv);
        out->cell_mv[i] = mv;
        if (mv < min_mv) {
            min_mv = mv;
        }
        if (mv > max_mv) {
            max_mv = mv;
        }
    }
    out->min_cell_mv = min_mv;
    out->max_cell_mv = max_mv;

    uint16_t bat_adc = (uint16_t)(((uint16_t)bat_raw[0] << 8) | bat_raw[1]);
    out->pack_mv = bq76930_adc_to_pack_mv(bat_adc, dev->adc_gain_uv, dev->adc_offset_mv);

    out->cc_updated = false;
    if ((stat & BQ_STAT_CC_READY) != 0U) {
        uint8_t cc_raw[2];
        if (bq76930_read_block(dev, BQ_REG_CC_HI, cc_raw, 2U)) {
            int16_t cc = (int16_t)(((uint16_t)cc_raw[0] << 8) | cc_raw[1]);
            /* TI native sign convention (SLUSBK2): CC > 0 = charging current,
             * CC < 0 = discharging current. Not negated here. Polarity on this
             * board is to be confirmed under a known inverter load. */
            out->current_ma = bq76930_cc_to_ma(cc, dev->shunt_uohm);
            out->cc_updated = true;
            /* Clear CC_READY flag so we detect the next 250 ms sample */
            (void)bq76930_clear_sys_stat(dev, BQ_STAT_CC_READY);
        }
    }

    return true;
}
