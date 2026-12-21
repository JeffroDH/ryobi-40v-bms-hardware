#ifndef LPC824_HAL_H
#define LPC824_HAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Persistent fault record stored in Sector 31 (0x00007C00) */
typedef struct {
    uint32_t magic;
    uint32_t latched_faults;
    uint32_t fault_count;
    uint32_t last_uptime_ms;
    uint32_t reserved[11];
    uint32_t crc32;
} flash_fault_log_t;

/* Core init & timing */
void hal_init(void);
uint32_t hal_millis(void);
void hal_delay_ms(uint32_t ms);

/* GPIO */
void hal_gpio_set_output(uint8_t pin, bool initial_high);
void hal_gpio_set_input(uint8_t pin);
void hal_gpio_write(uint8_t pin, bool high);
bool hal_gpio_read(uint8_t pin);

/* Board convenience helpers */
void hal_q12_set_clamp(bool clamp_active);
bool hal_button_is_pressed(void);
bool hal_afe_alert_is_high(void);
void hal_leds_set_mask(uint8_t mask_4bit);

/* UART0 (115200 8N1) */
void hal_uart0_putc(char c);
void hal_uart0_puts(const char *s);
void hal_uart0_write(const char *buf, size_t len);

/* I2C0 Master (100 kHz with timeout & recovery) */
bool hal_i2c0_write(uint8_t addr7, const uint8_t *data, size_t len);
bool hal_i2c0_write_read(uint8_t addr7, const uint8_t *tx, size_t tx_len,
                         uint8_t *rx, size_t rx_len);
void hal_i2c0_recover(void);

/* 12-bit ADC (self-calibrated on boot) */
uint16_t hal_adc_read(uint8_t channel);

/* Hardware Watchdog (WWDT) */
void hal_wwdt_init(uint32_t timeout_ms);
void hal_wwdt_feed(void);

/* Persistent Sector 31 Fault Log (ROM IAP) */
bool hal_flash_log_read(flash_fault_log_t *out);
bool hal_flash_log_write(const flash_fault_log_t *rec);
uint32_t hal_crc32(const void *data, size_t len);

bool hal_uart0_getc_nonblock(char *out);

/* Ryobi single-wire charger TX on PIO0_9 (100 us hardware MRT channel 0 driven) */
void hal_ryobi_tx_init(void);
void hal_ryobi_tx_set_packet(const uint8_t pkt[4]);
void hal_ryobi_tx_set_present(bool present);
bool hal_ryobi_tx_take_packet_done(void);
/* bit0=PIO0_1, bit1=PIO0_8, bit2=PIO0_25, bit3=PIO0_19 raw levels */
uint8_t hal_read_sense_pins(void);
void hal_reinvoke_isp(void) __attribute__((noreturn));

#endif /* LPC824_HAL_H */

/* Power-Down (PMU PCON PM=2, lowest standby draw).
 * hal_deep_sleep() returns wake flags: bit0..4 = PININT0..4, bit8 = WKT. */
#define HAL_WAKE_BUTTON     (1UL << 0)
#define HAL_WAKE_CHARGER    (1UL << 1)
#define HAL_WAKE_TOOL       (1UL << 2)
#define HAL_WAKE_ALERT      (1UL << 3)
#define HAL_WAKE_UART       (1UL << 4)
#define HAL_WAKE_WKT        (1UL << 8)
void hal_sleep_init(void);
uint32_t hal_deep_sleep(void);
