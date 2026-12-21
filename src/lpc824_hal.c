/*
 * Clean-room bare-metal HAL for NXP LPC824M201JHI33.
 * Written from scratch using NXP UM10800 (LPC82x User Manual).
 */

#include "lpc824_hal.h"
#include "board_op40605_v14.h"
#include "bq76930.h"
#include "ryobi_proto.h"

/* ---------------- Memory-Mapped Register Definitions (UM10800) ---------------- */

#define REG32(addr) (*(volatile uint32_t *)(addr))

/* SysTick (ARMv6-M) */
#define SYST_CSR            REG32(0xE000E010UL)
#define SYST_RVR            REG32(0xE000E014UL)
#define SYST_CVR            REG32(0xE000E018UL)

/* SYSCON (0x40048000) */
#define SYSCON_PRESETCTRL   REG32(0x40048004UL)
#define SYSCON_SYSAHBCLKCTRL REG32(0x40048080UL)
#define SYSCON_UARTCLKDIV   REG32(0x40048094UL)
#define SYSCON_WDTOSCCTRL   REG32(0x4004809CUL)
#define SYSCON_UARTFRGDIV   REG32(0x400480F0UL)
#define SYSCON_UARTFRGMULT  REG32(0x400480F4UL)
#define SYSCON_PDRUNCFG     REG32(0x40048238UL)

/* SWM (0x4000C000) */
#define SWM_PINASSIGN0      REG32(0x4000C000UL)
#define SWM_PINENABLE0      REG32(0x4000C1C0UL)

/* IOCON (0x40044000) - offsets from UM10800 Rev 1.2 Table 82 (ordered by pin name) */
#define IOCON_PIO0_13       REG32(0x40044004UL)  /* button, active-LOW */
#define IOCON_PIO0_16       REG32(0x40044024UL)  /* AFE TS1 wake */
#define IOCON_PIO0_9        REG32(0x40044034UL)  /* single-wire comms TX */
#define IOCON_PIO0_11       REG32(0x4004401CUL)
#define IOCON_PIO0_10       REG32(0x40044020UL)
#define IOCON_PIO0_14       REG32(0x40044048UL)  /* ADC_2 / RT1 */
#define IOCON_PIO0_24       REG32(0x40044060UL)  /* power enable */
#define IOCON_PIO0_23       REG32(0x40044064UL)  /* ADC_3 / RT3 */
#define IOCON_PIO0_19       REG32(0x40044074UL)  /* BQ76930 ALERT */
#define IOCON_PIO0_1        REG32(0x4004402CUL)  /* sense/interlock input */
#define IOCON_PIO0_8        REG32(0x40044038UL)  /* charger presence input */
#define IOCON_PIO0_25       REG32(0x4004405CUL)  /* load/tool sense input */

#define IOCON_MODE_MASK     (3UL << 3)           /* MODE bits 4:3; 00 = inactive (no pull) */

/* GPIO (0xA0000000) */
#define GPIO_DIR0           REG32(0xA0002000UL)
#define GPIO_PIN0           REG32(0xA0002100UL)
#define GPIO_SET0           REG32(0xA0002200UL)
#define GPIO_CLR0           REG32(0xA0002280UL)

/* UART0 (0x40064000) */
#define UART0_CFG           REG32(0x40064000UL)
#define UART0_STAT          REG32(0x40064008UL)
#define UART0_RXDAT         REG32(0x40064014UL)
#define UART0_TXDAT         REG32(0x4006401CUL)
#define NVIC_ISER0          REG32(0xE000E100UL)
#define NVIC_ICER0          REG32(0xE000E180UL)
#define NVIC_ICPR0          REG32(0xE000E280UL)
#define UART0_BRG           REG32(0x40064020UL)

/* I2C0 (0x40050000) */
#define I2C0_CFG            REG32(0x40050000UL)
#define I2C0_STAT           REG32(0x40050004UL)
#define I2C0_CLKDIV         REG32(0x40050014UL)
#define I2C0_MSTCTL         REG32(0x40050020UL)
#define I2C0_MSTTIME        REG32(0x40050024UL)
#define I2C0_MSTDAT         REG32(0x40050028UL)

/* ADC (0x4001C000) */
#define ADC_CTRL            REG32(0x4001C000UL)
#define ADC_SEQA_CTRL       REG32(0x4001C008UL)
#define ADC_SEQA_GDAT       REG32(0x4001C010UL)

/* WWDT (0x40000000) */
#define WWDT_MOD            REG32(0x40000000UL)
#define WWDT_TC             REG32(0x40000004UL)
#define WWDT_FEED           REG32(0x40000008UL)

/* Multi-Rate Timer MRT (0x40004000, UM10800 Chapter 18) */
#define MRT_INTVAL0         REG32(0x40004000UL)
#define MRT_CTRL0           REG32(0x40004008UL)
#define MRT_STAT0           REG32(0x4000400CUL)
#define MRT_IRQ_NUM         10UL

/* ROM IAP Entry Point (UM10800 Section 26.4.1) */
#define IAP_LOCATION        0x1FFF1FF1UL
typedef void (*iap_entry_t)(const uint32_t cmd[5], uint32_t res[4]);

/* ---------------- Local State ---------------- */

static volatile uint32_t s_ticks_ms = 0UL;

/* Ryobi single-wire TX engine: driven by hardware MRT channel 0 at 100 us
 * (1200 clocks at 12 MHz) so I2C, UART and the 50 ms main loop cannot stretch
 * the 0.5/1.5/4.5 ms pulse widths. */
static ryobi_tx_t s_ryobi_tx;
static volatile uint32_t s_ryobi_seen_packets = 0UL;

void SysTick_Handler(void)
{
    s_ticks_ms++;
}

void MRT_IRQHandler(void)
{
    if ((MRT_STAT0 & 1UL) != 0UL) {
        MRT_STAT0 = 1UL; /* write-1-to-clear INTFLAG */
        bool high = ryobi_tx_tick(&s_ryobi_tx);
        hal_gpio_write(PIN_COMMS_TX, high);
    }
}

void hal_ryobi_tx_init(void)
{
    ryobi_tx_init(&s_ryobi_tx);
    hal_gpio_write(PIN_COMMS_TX, false);

    /* Enable MRT clock (SYSAHBCLKCTRL bit 10) and pulse MRT reset (PRESETCTRL bit 7) */
    SYSCON_SYSAHBCLKCTRL |= (1UL << 10);
    SYSCON_PRESETCTRL &= ~(1UL << 7);
    SYSCON_PRESETCTRL |=  (1UL << 7);

    /* Channel 0: repeat interrupt mode (MODE=00), INTEN=1, period = 100 us (1200 @ 12 MHz) */
    MRT_STAT0   = 1UL;
    MRT_CTRL0   = 1UL;
    MRT_INTVAL0 = (1UL << 31) | (SYSCLK_HZ / (1000000UL / RYOBI_TICK_US));

    /* Enable MRT IRQ (IRQ 10) in NVIC */
    NVIC_ISER0 = (1UL << MRT_IRQ_NUM);
}

void hal_ryobi_tx_set_packet(const uint8_t pkt[4])
{
    ryobi_tx_set_packet(&s_ryobi_tx, pkt);
}

void hal_ryobi_tx_set_present(bool present)
{
    ryobi_tx_set_present(&s_ryobi_tx, present);
}

bool hal_ryobi_tx_take_packet_done(void)
{
    uint32_t n = s_ryobi_tx.packets_sent;
    if (n != s_ryobi_seen_packets) {
        s_ryobi_seen_packets = n;
        return true;
    }
    return false;
}

uint8_t hal_read_sense_pins(void)
{
    /* bit0 PIO0_1, bit1 PIO0_8, bit2 PIO0_25, bit3 PIO0_19 (ALERT) */
    uint8_t v = 0U;
    if (hal_gpio_read(PIN_SENSE_INTERLOCK)) { v |= 0x01U; }
    if (hal_gpio_read(PIN_SENSE_CHARGER))   { v |= 0x02U; }
    if (hal_gpio_read(PIN_SENSE_LOAD))      { v |= 0x04U; }
    if (hal_gpio_read(PIN_AFE_ALERT))       { v |= 0x08U; }
    return v;
}

uint32_t hal_millis(void)
{
    return s_ticks_ms;
}

void hal_delay_ms(uint32_t ms)
{
    uint32_t start = hal_millis();
    while ((uint32_t)(hal_millis() - start) < ms) {
        __asm volatile ("nop");
    }
}

/* ---------------- GPIO ---------------- */

void hal_gpio_set_output(uint8_t pin, bool initial_high)
{
    if (initial_high) {
        GPIO_SET0 = (1UL << pin);
    } else {
        GPIO_CLR0 = (1UL << pin);
    }
    GPIO_DIR0 |= (1UL << pin);
}

void hal_gpio_set_input(uint8_t pin)
{
    GPIO_DIR0 &= ~(1UL << pin);
}

void hal_gpio_write(uint8_t pin, bool high)
{
    if (high) {
        GPIO_SET0 = (1UL << pin);
    } else {
        GPIO_CLR0 = (1UL << pin);
    }
}

bool hal_gpio_read(uint8_t pin)
{
    return ((GPIO_PIN0 >> pin) & 1UL) != 0UL;
}

void hal_q12_set_clamp(bool clamp_active)
{
    /* HIGH = Q12 ON = DSG clamped to 0 V (OFF); LOW = Q12 OFF = DSG released */
    hal_gpio_write(PIN_Q12_DSG_CLAMP, clamp_active);
}

bool hal_button_is_pressed(void)
{
    bool level = hal_gpio_read(PIN_BUTTON);
    return (BUTTON_ACTIVE_LOW != 0U) ? !level : level;
}

bool hal_afe_alert_is_high(void)
{
    /* BQ76930 ALERT is active-HIGH on PIO0_19 */
    return hal_gpio_read(PIN_AFE_ALERT);
}

void hal_leds_set_mask(uint8_t mask_4bit)
{
    /* LEDs are active-LOW */
    hal_gpio_write(PIN_LED1, (mask_4bit & 0x01U) == 0U);
    hal_gpio_write(PIN_LED2, (mask_4bit & 0x02U) == 0U);
    hal_gpio_write(PIN_LED3, (mask_4bit & 0x04U) == 0U);
    hal_gpio_write(PIN_LED4, (mask_4bit & 0x08U) == 0U);
}

/* ---------------- UART0 ---------------- */

static void hal_uart0_init(void)
{
    /* Enable UART0 clock & release reset */
    SYSCON_SYSAHBCLKCTRL |= (1UL << 14);
    SYSCON_PRESETCTRL &= ~(1UL << 3);
    SYSCON_PRESETCTRL |=  (1UL << 3);

    /* 12 MHz / (1 + 22/256) / (16 * (5 + 1)) = 115,108 bps (-0.08% error) */
    SYSCON_UARTCLKDIV  = 1UL;
    SYSCON_UARTFRGDIV  = 255UL;
    SYSCON_UARTFRGMULT = 22UL;
    UART0_BRG          = 5UL;

    /* 8N1, enable UART0 */
    UART0_CFG = (1UL << 0) | (1UL << 2);
}

/*
 * UART0 RX software ring buffer.
 * The LPC82x USART RX data register holds only one byte, so a byte arriving while
 * we block on TXRDY (e.g. during a telemetry burst) would be overwritten.
 * uart0_rx_pump() moves any pending RX byte into the ring and is called both
 * inside the TXRDY wait loop and from hal_uart0_getc_nonblock().
 * Power-of-two size; one slot kept empty -> 15 usable bytes of a 16-byte ring.
 */
#define UART0_RX_RING_SIZE  16U
#define UART0_RX_RING_MASK  (UART0_RX_RING_SIZE - 1U)
#define UART0_STAT_RXRDY    (1UL << 0)
#define UART0_STAT_TXRDY    (1UL << 2)
#define UART0_STAT_OVERRUN  (1UL << 8)
#define UART0_STAT_RXERR    ((1UL << 8) | (1UL << 13) | (1UL << 14) | (1UL << 15))

static uint8_t s_rx_ring[UART0_RX_RING_SIZE];
static uint8_t s_rx_head = 0U; /* next write */
static uint8_t s_rx_tail = 0U; /* next read */

static void uart0_rx_pump(void)
{
    uint32_t stat = UART0_STAT;
    if ((stat & UART0_STAT_RXERR) != 0UL) {
        UART0_STAT = stat & UART0_STAT_RXERR; /* write-1-to-clear error flags */
    }
    while ((UART0_STAT & UART0_STAT_RXRDY) != 0UL) {
        uint8_t b = (uint8_t)(UART0_RXDAT & 0xFFUL);
        uint8_t next = (uint8_t)((s_rx_head + 1U) & UART0_RX_RING_MASK);
        if (next != s_rx_tail) {
            s_rx_ring[s_rx_head] = b;
            s_rx_head = next;
        }
        /* ring full: drop newest byte (older buffered bytes, e.g. "!ISP", kept) */
    }
}

void hal_uart0_putc(char c)
{
    uint32_t guard = 50000UL;
    while (((UART0_STAT & UART0_STAT_TXRDY) == 0UL) && (guard-- > 0UL)) {
        uart0_rx_pump(); /* keep RX drained while waiting for TXRDY */
    }
    uart0_rx_pump();
    UART0_TXDAT = (uint8_t)c;
}

void hal_uart0_puts(const char *s)
{
    while (*s != '\0') {
        hal_uart0_putc(*s++);
    }
}

void hal_uart0_write(const char *buf, size_t len)
{
    for (size_t i = 0U; i < len; i++) {
        hal_uart0_putc(buf[i]);
    }
}

bool hal_uart0_getc_nonblock(char *out)
{
    uart0_rx_pump();
    if (s_rx_tail == s_rx_head) {
        return false;
    }
    *out = (char)s_rx_ring[s_rx_tail];
    s_rx_tail = (uint8_t)((s_rx_tail + 1U) & UART0_RX_RING_MASK);
    return true;
}

void hal_reinvoke_isp(void)
{
    /* SAFETY FIRST: Force Q12 DSG clamp HIGH before leaving firmware */
    hal_q12_set_clamp(true);
    hal_leds_set_mask(0x00U);

    hal_uart0_puts("Entering ISP...\r\n");
    uint32_t guard = 100000UL;
    while (((UART0_STAT & (1UL << 3)) == 0UL) && (guard-- > 0UL)) {
        /* Wait for TXIDLE */
    }

    /* Extend WWDT timeout to max (~1.86 hours) so WWDT won't reset during ISP */
    WWDT_TC = 0x00FFFFFFUL;
    hal_wwdt_feed();

    __asm volatile ("cpsid i");
    SYST_CSR   = 0UL;
    MRT_CTRL0  = 0UL;
    MRT_INTVAL0 = (1UL << 31);
    MRT_STAT0  = 1UL;
    hal_gpio_write(PIN_COMMS_TX, false);
    NVIC_ICER0 = 0xFFFFFFFFUL;
    NVIC_ICPR0 = 0xFFFFFFFFUL;

    /* Restore RESETN on Pin 3 & reset UART0/UARTFRG so ROM ISP initializes cleanly */
    SWM_PINENABLE0 &= ~(1UL << 8);
    SYSCON_PRESETCTRL &= ~((1UL << 2) | (1UL << 3));
    SYSCON_PRESETCTRL |=  ((1UL << 2) | (1UL << 3));
    SYSCON_UARTCLKDIV  = 0UL;

    /* Use static buffers (not stack) so changing MSP cannot corrupt cmd/res */
    static uint32_t isp_cmd[5] = {57UL, 0UL, 0UL, 0UL, 0UL};
    static uint32_t isp_res[4] = {0UL, 0UL, 0UL, 0UL};
    __asm volatile (
        "msr msp, %0\n\t"
        "mov r0, %1\n\t"
        "mov r1, %2\n\t"
        "blx %3\n\t"
        :
        : "r"(0x10001FE0UL), "r"(isp_cmd), "r"(isp_res), "r"(IAP_LOCATION)
        : "r0", "r1", "memory"
    );

    while (1) {
        __asm volatile ("wfi");
    }
}

/* ---------------- I2C0 Master ---------------- */

static void hal_i2c0_init(void)
{
    SYSCON_SYSAHBCLKCTRL |= (1UL << 5);
    SYSCON_PRESETCTRL &= ~(1UL << 6);
    SYSCON_PRESETCTRL |=  (1UL << 6);

    /* Standard/Fast-mode open-drain on PIO0_10 (SCL) & PIO0_11 (SDA) */
    IOCON_PIO0_10 = 0UL;
    IOCON_PIO0_11 = 0UL;

    /* 100 kHz from 12 MHz: CLKDIV=29 -> 400 kHz / 4 (2 low + 2 high) = 100 kHz */
    I2C0_CLKDIV  = 29UL;
    I2C0_MSTTIME = 0x00UL;
    I2C0_CFG     = (1UL << 0); /* MSTEN */
}

static bool i2c0_wait_pending(void)
{
    uint32_t guard = 30000UL;
    while (((I2C0_STAT & (1UL << 0)) == 0UL) && (guard-- > 0UL)) {
        /* Wait for MSTPENDING */
    }
    return (I2C0_STAT & (1UL << 0)) != 0UL;
}

static uint32_t i2c0_mst_state(void)
{
    return (I2C0_STAT >> 1) & 0x7UL;
}

void hal_i2c0_recover(void)
{
    /* Reset I2C0 peripheral and re-initialize */
    I2C0_CFG = 0UL;
    SYSCON_PRESETCTRL &= ~(1UL << 6);
    for (volatile int i = 0; i < 64; i++) {
        __asm volatile ("nop");
    }
    SYSCON_PRESETCTRL |= (1UL << 6);
    hal_i2c0_init();
}

bool hal_i2c0_write(uint8_t addr7, const uint8_t *data, size_t len)
{
    if (!i2c0_wait_pending()) {
        hal_i2c0_recover();
        return false;
    }

    I2C0_MSTDAT = (uint32_t)(addr7 << 1);
    I2C0_MSTCTL = (1UL << 1); /* MSTSTART */

    for (size_t i = 0U; i < len; i++) {
        if (!i2c0_wait_pending() || (i2c0_mst_state() != 2UL)) {
            I2C0_MSTCTL = (1UL << 2); /* MSTSTOP */
            return false;
        }
        I2C0_MSTDAT = data[i];
        I2C0_MSTCTL = (1UL << 0); /* MSTCONTINUE */
    }

    if (!i2c0_wait_pending() || (i2c0_mst_state() != 2UL)) {
        I2C0_MSTCTL = (1UL << 2);
        return false;
    }

    I2C0_MSTCTL = (1UL << 2); /* MSTSTOP */
    (void)i2c0_wait_pending();
    return true;
}

bool hal_i2c0_write_read(uint8_t addr7, const uint8_t *tx, size_t tx_len,
                         uint8_t *rx, size_t rx_len)
{
    if (!i2c0_wait_pending()) {
        hal_i2c0_recover();
        return false;
    }

    /* Write phase */
    I2C0_MSTDAT = (uint32_t)(addr7 << 1);
    I2C0_MSTCTL = (1UL << 1); /* MSTSTART */

    for (size_t i = 0U; i < tx_len; i++) {
        if (!i2c0_wait_pending() || (i2c0_mst_state() != 2UL)) {
            I2C0_MSTCTL = (1UL << 2);
            return false;
        }
        I2C0_MSTDAT = tx[i];
        I2C0_MSTCTL = (1UL << 0); /* MSTCONTINUE */
    }

    if (!i2c0_wait_pending() || (i2c0_mst_state() != 2UL)) {
        I2C0_MSTCTL = (1UL << 2);
        return false;
    }

    /* Repeated START + Read phase */
    I2C0_MSTDAT = (uint32_t)((addr7 << 1) | 1U);
    I2C0_MSTCTL = (1UL << 1); /* MSTSTART */

    for (size_t i = 0U; i < rx_len; i++) {
        if (!i2c0_wait_pending() || (i2c0_mst_state() != 1UL)) {
            I2C0_MSTCTL = (1UL << 2);
            return false;
        }
        rx[i] = (uint8_t)(I2C0_MSTDAT & 0xFFUL);
        if ((i + 1U) < rx_len) {
            I2C0_MSTCTL = (1UL << 0); /* MSTCONTINUE (ACK) */
        } else {
            I2C0_MSTCTL = (1UL << 2); /* MSTSTOP (NACK + STOP) */
        }
    }

    (void)i2c0_wait_pending();
    return true;
}

/* ---------------- 12-bit ADC ---------------- */

static void hal_adc_init(void)
{
    /* Power up ADC (clear ADC_PD bit 4) and enable clock */
    SYSCON_PDRUNCFG &= ~(1UL << 4);
    SYSCON_SYSAHBCLKCTRL |= (1UL << 24);
    SYSCON_PRESETCTRL &= ~(1UL << 24);
    SYSCON_PRESETCTRL |=  (1UL << 24);

    /* Disable internal pull-ups on ADC2 (PIO0_14) and ADC3 (PIO0_23) */
    IOCON_PIO0_14 &= ~IOCON_MODE_MASK;
    IOCON_PIO0_23 &= ~IOCON_MODE_MASK; /* 0x40044064: disable PIO0_23 internal pull-up */

    /* Self-calibration at ~500 kHz (12 MHz / 24 = 500 kHz) */
    ADC_CTRL = (1UL << 30) | 23UL;
    uint32_t guard = 100000UL;
    while (((ADC_CTRL & (1UL << 30)) != 0UL) && (guard-- > 0UL)) {
        /* Wait for CALMODE to clear */
    }

    /* Normal conversion clock: 1 MHz (12 MHz / 12) */
    ADC_CTRL = 11UL;
}

uint16_t hal_adc_read(uint8_t channel)
{
    if (channel > 11U) {
        return 0U;
    }

    /* Two-step SEQA enable then software START per UM10800 21.6.3 */
    ADC_SEQA_CTRL = (1UL << channel) | (1UL << 31);
    ADC_SEQA_CTRL = (1UL << channel) | (1UL << 31) | (1UL << 26);

    uint32_t guard = 20000UL;
    uint32_t gdat = 0UL;
    while (guard-- > 0UL) {
        gdat = ADC_SEQA_GDAT;
        if ((gdat & (1UL << 31)) != 0UL) {
            return (uint16_t)((gdat >> 4) & 0x0FFFUL);
        }
    }
    return 0U;
}

/* ---------------- WWDT ---------------- */

void hal_wwdt_init(uint32_t timeout_ms)
{
    /* Power up WDTOSC (clear bit 6) and enable WWDT clock */
    SYSCON_PDRUNCFG &= ~(1UL << 6);
    /* FREQSEL=1 (0.6 MHz), DIVSEL=29 -> 600 kHz / 60 = 10 kHz -> /4 = 2.5 kHz */
    SYSCON_WDTOSCCTRL = (1UL << 5) | 29UL;
    SYSCON_SYSAHBCLKCTRL |= (1UL << 17);

    uint32_t ticks = (timeout_ms * 5UL) / 2UL; /* 2.5 ticks/ms */
    if (ticks < 0xFFUL) {
        ticks = 0xFFUL;
    }
    if (ticks > 0x00FFFFFFUL) {
        ticks = 0x00FFFFFFUL;
    }

    WWDT_TC  = ticks;
    WWDT_MOD = (1UL << 0) | (1UL << 1); /* WDEN | WDRESET */
    hal_wwdt_feed();
}

void hal_wwdt_feed(void)
{
    __asm volatile ("cpsid i");
    WWDT_FEED = 0xAAUL;
    WWDT_FEED = 0x55UL;
    __asm volatile ("cpsie i");
}

/* ---------------- CRC-32 & Sector 31 Flash Log ---------------- */

uint32_t hal_crc32(const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFUL;
    for (size_t i = 0U; i < len; i++) {
        crc ^= (uint32_t)p[i];
        for (int b = 0; b < 8; b++) {
            uint32_t mask = (uint32_t)(-(int32_t)(crc & 1UL));
            crc = (crc >> 1) ^ (0xEDB88320UL & mask);
        }
    }
    return ~crc;
}

bool hal_flash_log_read(flash_fault_log_t *out)
{
    const flash_fault_log_t *flash_rec = (const flash_fault_log_t *)FLASH_LOG_ADDR;
    if (flash_rec->magic != FLASH_LOG_MAGIC) {
        return false;
    }
    uint32_t expected = hal_crc32(flash_rec, sizeof(flash_fault_log_t) - sizeof(uint32_t));
    if (expected != flash_rec->crc32) {
        return false;
    }
    *out = *flash_rec;
    return true;
}

bool hal_flash_log_write(const flash_fault_log_t *rec)
{
    /* LPC824 IAP copy-RAM-to-Flash requires 256-byte aligned buffer and size */
    static uint8_t page_buf[256] __attribute__((aligned(4)));
    for (size_t i = 0U; i < sizeof(page_buf); i++) {
        page_buf[i] = 0xFFU;
    }

    flash_fault_log_t copy = *rec;
    copy.magic = FLASH_LOG_MAGIC;
    copy.crc32 = hal_crc32(&copy, sizeof(flash_fault_log_t) - sizeof(uint32_t));

    const uint8_t *src = (const uint8_t *)&copy;
    for (size_t i = 0U; i < sizeof(copy); i++) {
        page_buf[i] = src[i];
    }

    const iap_entry_t iap = (const iap_entry_t)IAP_LOCATION;
    uint32_t cmd[5] = {0};
    uint32_t res[4] = {0};

    __asm volatile ("cpsid i");

    /* 1. Prepare Sector 31 */
    cmd[0] = 50UL;
    cmd[1] = FLASH_LOG_SECTOR;
    cmd[2] = FLASH_LOG_SECTOR;
    iap(cmd, res);
    if (res[0] != 0UL) {
        __asm volatile ("cpsie i");
        return false;
    }

    /* 2. Erase Sector 31 */
    cmd[0] = 52UL;
    cmd[1] = FLASH_LOG_SECTOR;
    cmd[2] = FLASH_LOG_SECTOR;
    cmd[3] = SYSCLK_HZ / 1000UL;
    iap(cmd, res);
    if (res[0] != 0UL) {
        __asm volatile ("cpsie i");
        return false;
    }

    /* 3. Prepare Sector 31 again */
    cmd[0] = 50UL;
    cmd[1] = FLASH_LOG_SECTOR;
    cmd[2] = FLASH_LOG_SECTOR;
    iap(cmd, res);
    if (res[0] != 0UL) {
        __asm volatile ("cpsie i");
        return false;
    }

    /* 4. Copy 256 bytes from RAM to 0x00007C00 */
    cmd[0] = 51UL;
    cmd[1] = FLASH_LOG_ADDR;
    cmd[2] = (uint32_t)(uintptr_t)page_buf;
    cmd[3] = 256UL;
    cmd[4] = SYSCLK_HZ / 1000UL;
    iap(cmd, res);

    __asm volatile ("cpsie i");
    return (res[0] == 0UL);
}

/* ---------------- Master HAL Init ---------------- */

void hal_init(void)
{
    /* Enable GPIO, SWM, and IOCON clocks */
    SYSCON_SYSAHBCLKCTRL |= (1UL << 6) | (1UL << 7) | (1UL << 18);

    /* SAFETY FIRST: Force Q12 DSG clamp HIGH (discharge OFF) before configuring anything else! */
    hal_gpio_set_output(PIN_Q12_DSG_CLAMP, true);

    /* Configure SWM:
     * - UART0 TXD -> PIO0_4, RXD -> PIO0_0
     * - Keep SWCLK (bit 4), SWDIO (bit 5), and RESETN (bit 8) ENABLED (0)!
     * - Enable I2C0_SDA (bit 11), I2C0_SCL (bit 12), ADC_2 (bit 15), ADC_3 (bit 16).
     */
    SWM_PINASSIGN0 = (SWM_PINASSIGN0 & 0xFFFF0000UL)
                   | ((uint32_t)PIN_UART0_TXD)
                   | ((uint32_t)PIN_UART0_RXD << 8);

    SWM_PINENABLE0 &= ~((1UL << 4)  | /* SWCLK */
                        (1UL << 5)  | /* SWDIO */
                        (1UL << 8)  | /* RESETN */
                        (1UL << 11) | /* I2C0_SDA */
                        (1UL << 12) | /* I2C0_SCL */
                        (1UL << 15) | /* ADC_2 (RT1) */
                        (1UL << 16)); /* ADC_3 (RT3) */

    /* Fuel-gauge LEDs (active-LOW, start OFF = HIGH) */
    hal_gpio_set_output(PIN_LED1, true);
    hal_gpio_set_output(PIN_LED2, true);
    hal_gpio_set_output(PIN_LED3, true);
    hal_gpio_set_output(PIN_LED4, true);

    /* NTC divider bias enable (drive HIGH to bias RT1/RT3 dividers) */
    hal_gpio_set_output(PIN_NTC_BIAS_EN, true);

    /* SysTick at 1 ms (12 MHz / 1000 = 12000) - needed for the wake pulse delay */
    SYST_RVR = (SYSCLK_HZ / 1000UL) - 1UL;
    SYST_CVR = 0UL;
    SYST_CSR = (1UL << 2) | (1UL << 1) | (1UL << 0); /* CLKSOURCE | TICKINT | ENABLE */

    /* PIO0_9 single-wire comms TX: IOCON inactive, output LOW (reserved) */
    IOCON_PIO0_9 &= ~IOCON_MODE_MASK;
    hal_gpio_set_output(PIN_COMMS_TX, false);

    /* PIO0_24 power enable: IOCON inactive, output HIGH */
    IOCON_PIO0_24 &= ~IOCON_MODE_MASK;
    hal_gpio_set_output(PIN_PWR_EN, true);

    /* PIO0_16 BQ76930 TS1 wake pulse: HIGH 60 ms, then LOW (before I2C0 init) */
    IOCON_PIO0_16 &= ~IOCON_MODE_MASK;
    hal_gpio_set_output(PIN_AFE_WAKE, true);
    hal_delay_ms(AFE_WAKE_PULSE_MS);
    hal_gpio_write(PIN_AFE_WAKE, false);

    /* PIO0_13 fuel-gauge button: input, IOCON inactive (external pull-up), active-LOW */
    hal_gpio_set_input(PIN_BUTTON);
    IOCON_PIO0_13 &= ~IOCON_MODE_MASK;

    /* PIO0_19 BQ76930 ALERT: input, IOCON inactive, active-HIGH */
    hal_gpio_set_input(PIN_AFE_ALERT);
    IOCON_PIO0_19 &= ~IOCON_MODE_MASK;

    /* Sense inputs: PIO0_25, PIO0_8, PIO0_1, IOCON mode inactive (no pull) */
    hal_gpio_set_input(PIN_SENSE_LOAD);
    hal_gpio_set_input(PIN_SENSE_CHARGER);
    hal_gpio_set_input(PIN_SENSE_INTERLOCK);
    IOCON_PIO0_25 &= ~IOCON_MODE_MASK;
    IOCON_PIO0_8  &= ~IOCON_MODE_MASK;
    IOCON_PIO0_1  &= ~IOCON_MODE_MASK;


    hal_uart0_init();
    hal_i2c0_init();
    hal_adc_init();

    /* PIO0_6 biases RT1 (ADC2) divider HIGH */
    hal_gpio_write(PIN_NTC_BIAS_EN, true);
    hal_delay_ms(5);
}

/* Strong override of the BQ76930 driver delay hook */
void bq76930_platform_delay_ms(uint32_t ms)
{
    hal_delay_ms(ms);
}

/* ---------------- Power-Down (NXP UM10800 Rev 1.2, ch. 5, 6, 10, 18; 6.7.6) --------
 * Wake sources:
 *   PININT0 PIO0_13 falling  fuel-gauge button
 *   PININT1 PIO0_8  falling  charger plug-in
 *   PININT2 PIO0_25 rising   4-pin tool plug-in (active-HIGH, idles LOW)
 *   PININT3 PIO0_19 rising   BQ76930 ALERT (hardware fault)
 *   PININT4 PIO0_0  falling  UART0 RXD start bit
 *   WKT     30 s periodic (10 kHz low-power oscillator)
 */
#define SYSCON_PINTSEL0     REG32(0x40048178UL)
#define SYSCON_PINTSEL1     REG32(0x4004817CUL)
#define SYSCON_PINTSEL2     REG32(0x40048180UL)
#define SYSCON_PINTSEL3     REG32(0x40048184UL)
#define SYSCON_PINTSEL4     REG32(0x40048188UL)
#define SYSCON_STARTERP0    REG32(0x40048204UL)
#define SYSCON_STARTERP1    REG32(0x40048214UL)
#define SYSCON_PDSLEEPCFG   REG32(0x40048230UL)
#define SYSCON_PDAWAKECFG   REG32(0x40048234UL)
#define PMU_PCON            REG32(0x40020000UL)
#define PMU_DPDCTRL         REG32(0x40020014UL)
#define WKT_CTRL            REG32(0x40008000UL)
#define WKT_COUNT           REG32(0x4000800CUL)
#define PINT_ISEL           REG32(0xA0004000UL)
#define PINT_IENR           REG32(0xA0004004UL)
#define PINT_SIENR          REG32(0xA0004008UL)
#define PINT_CIENR          REG32(0xA000400CUL)
#define PINT_IENF           REG32(0xA0004010UL)
#define PINT_SIENF          REG32(0xA0004014UL)
#define PINT_CIENF          REG32(0xA0004018UL)
#define PINT_RISE           REG32(0xA000401CUL)
#define PINT_FALL           REG32(0xA0004020UL)
#define PINT_IST            REG32(0xA0004024UL)
#define SCB_SCR             REG32(0xE000ED10UL)

#define SCB_SCR_SLEEPDEEP   (1UL << 2)
#define PMU_PCON_PM_MASK    0x7UL
#define PMU_PCON_SLEEPFLAG  (1UL << 8)
#define PMU_DPDCTRL_LPOSC   0x0DUL       /* WAKEUPHYS | LPOSCEN | LPOSCDPDEN */
#define WKT_CTRL_CLKSEL     (1UL << 0)   /* 1 = 10 kHz low-power clock */
#define WKT_CTRL_ALARMFLAG  (1UL << 1)   /* write 1 to clear */
#define WKT_CTRL_CLEARCTR   (1UL << 2)
#define STARTERP1_WKT       (1UL << 15)
#define PINT_WAKE_MASK      0x1FUL       /* PININT0..4 */
#define WKT_IRQ_NUM         15UL
#define PININT0_IRQ_NUM     24UL
#define WKT_SLEEP_TICKS     300000UL     /* 30 s at 10 kHz (100 us/tick) */

static volatile uint32_t s_wake_flags = 0UL; /* bit0..4 = PININT0..4, bit 8 = WKT */

static void pint_clear_all(void)
{
    PINT_RISE = PINT_WAKE_MASK;
    PINT_FALL = PINT_WAKE_MASK;
    PINT_IST  = PINT_WAKE_MASK;
}

void WKT_IRQHandler(void)
{
    if ((WKT_CTRL & WKT_CTRL_ALARMFLAG) != 0UL) {
        WKT_CTRL |= WKT_CTRL_ALARMFLAG;
        s_wake_flags |= (1UL << 8);
    }
}

void PININT0_IRQHandler(void) { PINT_IST = (1UL << 0); s_wake_flags |= (1UL << 0); }
void PININT1_IRQHandler(void) { PINT_IST = (1UL << 1); s_wake_flags |= (1UL << 1); }
void PININT2_IRQHandler(void) { PINT_IST = (1UL << 2); s_wake_flags |= (1UL << 2); }
void PININT3_IRQHandler(void) { PINT_IST = (1UL << 3); s_wake_flags |= (1UL << 3); }
void PININT4_IRQHandler(void) { PINT_IST = (1UL << 4); s_wake_flags |= (1UL << 4); }

void hal_sleep_init(void)
{
    /* Clocks: GPIO/pin-interrupt block (bit 6) and WKT (bit 9) */
    SYSCON_SYSAHBCLKCTRL |= (1UL << 6) | (1UL << 9);

    SYSCON_PINTSEL0 = PIN_BUTTON;          /* PIO0_13 */
    SYSCON_PINTSEL1 = PIN_SENSE_CHARGER;   /* PIO0_8  */
    SYSCON_PINTSEL2 = PIN_SENSE_LOAD;      /* PIO0_25 */
    SYSCON_PINTSEL3 = PIN_AFE_ALERT;       /* PIO0_19 */
    SYSCON_PINTSEL4 = PIN_UART0_RXD;       /* PIO0_0  */

    PINT_ISEL = 0UL;                       /* all edge-sensitive */
    PINT_CIENR = PINT_WAKE_MASK;
    PINT_CIENF = PINT_WAKE_MASK;
    PINT_SIENF = (1UL << 0) | (1UL << 1) | (1UL << 4);               /* falling: BTN, CHG, UART */
    PINT_SIENR = (1UL << 2) | (1UL << 3);                            /* rising: TOOL (PIO0_25), ALERT */
    pint_clear_all();

    /* Low-power oscillator for the WKT */
    PMU_DPDCTRL |= PMU_DPDCTRL_LPOSC;
    WKT_CTRL = WKT_CTRL_CLKSEL | WKT_CTRL_ALARMFLAG | WKT_CTRL_CLEARCTR;

    NVIC_ICPR0 = (1UL << WKT_IRQ_NUM) | (PINT_WAKE_MASK << PININT0_IRQ_NUM);
    NVIC_ISER0 = (1UL << WKT_IRQ_NUM) | (PINT_WAKE_MASK << PININT0_IRQ_NUM);
}

uint32_t hal_deep_sleep(void)
{
    uint32_t syst_csr_saved = SYST_CSR;
    uint32_t pdruncfg = SYSCON_PDRUNCFG;

    /* Board outputs: NTC bias off, LEDs off (active-LOW), comms TX LOW, MRT stopped.
     * PIO0_24, Q12 (PIO0_15) and the BQ76930 FET state are deliberately untouched. */
    hal_gpio_write(PIN_NTC_BIAS_EN, false);
    hal_leds_set_mask(0x00U);
    MRT_INTVAL0 = (1UL << 31);   /* LOAD=1, value 0 -> halt channel 0 */
    MRT_CTRL0 = 0UL;
    hal_gpio_write(PIN_COMMS_TX, false);

    /* Wait for UART0 TX idle so the "# SLEEP" line is fully shifted out */
    {
        uint32_t guard = 200000UL;
        while (((UART0_STAT & (1UL << 3)) == 0UL) && (guard-- > 0UL)) {
        }
    }

    SYST_CSR = 0UL;

    /* Arm wake sources */
    s_wake_flags = 0UL;
    pint_clear_all();
    WKT_CTRL = WKT_CTRL_CLKSEL | WKT_CTRL_ALARMFLAG | WKT_CTRL_CLEARCTR;
    WKT_COUNT = WKT_SLEEP_TICKS;
    SYSCON_STARTERP0 |= PINT_WAKE_MASK;
    SYSCON_STARTERP1 |= STARTERP1_WKT;
    NVIC_ICPR0 = (1UL << WKT_IRQ_NUM) | (PINT_WAKE_MASK << PININT0_IRQ_NUM);
    NVIC_ISER0 = (1UL << WKT_IRQ_NUM) | (PINT_WAKE_MASK << PININT0_IRQ_NUM);

    /* UM10800 6.7.6.2 Power-down: PCON PM=2, PDSLEEPCFG, PDAWAKECFG, wake-up enables,
     * SLEEPDEEP, WFI. PDSLEEPCFG: BOD and WDTOSC powered down (only configurable bits).
     * See UM10800 section 6.7.6.2 for the Power-down entry sequence. */
    PMU_PCON = (PMU_PCON & ~PMU_PCON_PM_MASK) | 0x2UL;
    SYSCON_PDSLEEPCFG = 0x0000FFFFUL;
    SYSCON_PDAWAKECFG = pdruncfg;
    SCB_SCR |= SCB_SCR_SLEEPDEEP;

    hal_wwdt_feed();
    __asm volatile ("dsb" ::: "memory");
    __asm volatile ("wfi");
    __asm volatile ("isb" ::: "memory");

    /* ---- woke up ---- */
    SCB_SCR &= ~SCB_SCR_SLEEPDEEP;
    PMU_PCON = (PMU_PCON & ~PMU_PCON_PM_MASK) | PMU_PCON_SLEEPFLAG; /* PM=0, clear SLEEPFLAG */
    WKT_CTRL = WKT_CTRL_CLKSEL | WKT_CTRL_ALARMFLAG | WKT_CTRL_CLEARCTR;
    pint_clear_all();
    NVIC_ICPR0 = (1UL << WKT_IRQ_NUM) | (PINT_WAKE_MASK << PININT0_IRQ_NUM);

    SYST_CSR = syst_csr_saved;
    hal_wwdt_feed();

    /* NTC bias back on, 2 ms settle before sampling */
    hal_gpio_write(PIN_NTC_BIAS_EN, true);
    hal_delay_ms(2UL);

    /* Restart MRT0 100 us tick for the charger transmitter */
    MRT_STAT0   = 1UL;
    MRT_CTRL0   = 1UL;
    MRT_INTVAL0 = (1UL << 31) | (SYSCLK_HZ / (1000000UL / RYOBI_TICK_US));

    return s_wake_flags;
}
