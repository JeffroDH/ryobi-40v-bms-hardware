#ifndef BQ76930_H
#define BQ76930_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Clean-room TI BQ7693003 (10S AFE) driver.
 * Written strictly from TI SLUSBK2 datasheet.
 */

/* BQ76930 Register Map (SLUSBK2 Table 7) */
#define BQ_REG_SYS_STAT         0x00U
#define BQ_REG_CELLBAL1         0x01U
#define BQ_REG_CELLBAL2         0x02U
#define BQ_REG_SYS_CTRL1        0x04U
#define BQ_REG_SYS_CTRL2        0x05U
#define BQ_REG_PROTECT1         0x06U
#define BQ_REG_PROTECT2         0x07U
#define BQ_REG_PROTECT3         0x08U
#define BQ_REG_OV_TRIP          0x09U
#define BQ_REG_UV_TRIP          0x0AU
#define BQ_REG_CC_CFG           0x0BU
#define BQ_REG_VC1_HI           0x0CU
#define BQ_REG_BAT_HI           0x2AU
#define BQ_REG_CC_HI            0x32U
#define BQ_REG_ADCGAIN1         0x50U
#define BQ_REG_ADCOFFSET        0x51U
#define BQ_REG_ADCGAIN2         0x59U

/* SYS_STAT bits */
#define BQ_STAT_OCD             (1U << 0)
#define BQ_STAT_SCD             (1U << 1)
#define BQ_STAT_OV              (1U << 2)
#define BQ_STAT_UV              (1U << 3)
#define BQ_STAT_OVRD_ALERT      (1U << 4)
#define BQ_STAT_DEVICE_XREADY   (1U << 5)
#define BQ_STAT_CC_READY        (1U << 7)
#define BQ_STAT_STARTUP_CLEAR_MASK 0x3FU
#define BQ_STAT_FAULT_MASK      (BQ_STAT_OCD | BQ_STAT_SCD | BQ_STAT_OV | BQ_STAT_UV | BQ_STAT_OVRD_ALERT | BQ_STAT_DEVICE_XREADY)

/* SYS_CTRL1 bits */
#define BQ_CTRL1_TEMP_SEL       (1U << 3)
#define BQ_CTRL1_ADC_EN         (1U << 4)

/* SYS_CTRL2 bits */
#define BQ_CTRL2_CHG_ON         (1U << 0)
#define BQ_CTRL2_DSG_ON         (1U << 1)
#define BQ_CTRL2_CC_ONESHOT     (1U << 5)
#define BQ_CTRL2_CC_EN          (1U << 6)
#define BQ_CTRL2_DELAY_DIS      (1U << 7)

/* I2C transport callbacks (enables host-side mocking & unit testing) */
typedef struct {
    bool (*write)(uint8_t addr7, const uint8_t *data, size_t len);
    bool (*write_read)(uint8_t addr7, const uint8_t *tx, size_t tx_len,
                       uint8_t *rx, size_t rx_len);
} bq76930_bus_t;

typedef struct {
    bq76930_bus_t bus;
    uint8_t i2c_addr;
    bool crc_enabled;
    int32_t shunt_uohm;
    uint16_t adc_gain_uv;   /* Factory ADCGAIN in uV/LSB (365..396) */
    int8_t adc_offset_mv;   /* Factory ADCOFFSET in mV (-128..127) */
} bq76930_dev_t;

typedef struct {
    uint8_t sys_stat;
    uint8_t sys_ctrl2;
    uint16_t cell_mv[10];
    uint16_t min_cell_mv;
    uint16_t max_cell_mv;
    uint32_t pack_mv;
    int32_t current_ma;
    bool cc_updated;
} bq76930_sample_t;

/* Pure math & protocol helpers (unit-testable on host) */
uint8_t bq76930_crc8(const uint8_t *data, size_t len);
uint16_t bq76930_decode_gain_uv(uint8_t adcgain1, uint8_t adcgain2);
uint16_t bq76930_adc_to_cell_mv(uint16_t adc14, uint16_t gain_uv, int8_t offset_mv);
uint32_t bq76930_adc_to_pack_mv(uint16_t adc16, uint16_t gain_uv, int8_t offset_mv);
int32_t bq76930_cc_to_ma(int16_t cc_raw, int32_t shunt_uohm);
uint8_t bq76930_calc_ov_trip(uint16_t ov_mv, uint16_t gain_uv, int8_t offset_mv);
uint8_t bq76930_calc_uv_trip(uint16_t uv_mv, uint16_t gain_uv, int8_t offset_mv);

/* Startup retry parameters */
#define BQ_STARTUP_MAX_ATTEMPTS 10U
#define BQ_STARTUP_RETRY_MS     20UL

/* Platform delay hook (weak no-op by default; HAL provides hal_delay_ms) */
void bq76930_platform_delay_ms(uint32_t ms);

/* Device API */
bool bq76930_init(bq76930_dev_t *dev, const bq76930_bus_t *bus,
                  uint8_t addr7, bool crc_enabled, int32_t shunt_uohm);
bool bq76930_configure_protections(bq76930_dev_t *dev, uint16_t hw_ov_mv, uint16_t hw_uv_mv);
bool bq76930_read_reg(const bq76930_dev_t *dev, uint8_t reg, uint8_t *val);
bool bq76930_write_reg(const bq76930_dev_t *dev, uint8_t reg, uint8_t val);
bool bq76930_read_block(const bq76930_dev_t *dev, uint8_t start_reg, uint8_t *buf, size_t len);
bool bq76930_clear_sys_stat(const bq76930_dev_t *dev, uint8_t mask);
bool bq76930_set_fets(const bq76930_dev_t *dev, bool chg_on, bool dsg_on);
bool bq76930_set_cellbal(const bq76930_dev_t *dev, uint8_t cb1_mask, uint8_t cb2_mask);
bool bq76930_sample(const bq76930_dev_t *dev, bq76930_sample_t *out);


/* v0.8 CC_EN self-heal helpers (pure).
 * The coulomb counter must stay enabled while the MCU is awake; SYS_CTRL2 is
 * rewritten with CC_EN set while preserving the CHG_ON / DSG_ON bits. */
static inline bool bq76930_cc_en_missing(uint8_t sys_ctrl2)
{
    return (sys_ctrl2 & BQ_CTRL2_CC_EN) == 0U;
}

static inline uint8_t bq76930_ctrl2_with_cc_en(uint8_t sys_ctrl2)
{
    return (uint8_t)(sys_ctrl2 | BQ_CTRL2_CC_EN);
}

#endif /* BQ76930_H */
