/*
 * Clean-room Cortex-M0+ startup and vector table for NXP LPC824M201JHI33.
 * Based strictly on NXP UM10800 (LPC82x User Manual).
 */

#include <stdint.h>

extern uint32_t _estack;
extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;
extern uint32_t _sbss;
extern uint32_t _ebss;

extern int main(void);

void Reset_Handler(void);
void Default_Handler(void);
void NMI_Handler(void)        __attribute__((weak, alias("Default_Handler")));
void HardFault_Handler(void)  __attribute__((weak, alias("Default_Handler")));
void SVC_Handler(void)        __attribute__((weak, alias("Default_Handler")));
void PendSV_Handler(void)     __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler(void)    __attribute__((weak, alias("Default_Handler")));
void MRT_IRQHandler(void)     __attribute__((weak, alias("Default_Handler")));
void WKT_IRQHandler(void)     __attribute__((weak, alias("Default_Handler")));
void PININT0_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void PININT1_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void PININT2_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void PININT3_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));
void PININT4_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));

/* CRP word at 0x000002FC: ALWAYS unlocked (0xFFFFFFFF) so SWD/ISP remain open. */
__attribute__((section(".crp"), used))
const uint32_t g_crp_word = 0xFFFFFFFFUL;

/* Cortex-M0+ Vector Table (16 core + 32 LPC824 peripheral IRQs) */
__attribute__((section(".isr_vector"), used))
const uint32_t g_vectors[48] = {
    (uint32_t)&_estack,         /* 0:  Initial Stack Pointer */
    (uint32_t)Reset_Handler,    /* 1:  Reset */
    (uint32_t)NMI_Handler,      /* 2:  NMI */
    (uint32_t)HardFault_Handler,/* 3:  HardFault */
    0UL,                        /* 4:  Reserved */
    0UL,                        /* 5:  Reserved */
    0UL,                        /* 6:  Reserved */
    0UL,                        /* 7:  NXP Vector Checksum (patched by tools/patch_checksum.py) */
    0UL,                        /* 8:  Reserved */
    0UL,                        /* 9:  Reserved */
    0UL,                        /* 10: Reserved */
    (uint32_t)SVC_Handler,      /* 11: SVCall */
    0UL,                        /* 12: Reserved */
    0UL,                        /* 13: Reserved */
    (uint32_t)PendSV_Handler,   /* 14: PendSV */
    (uint32_t)SysTick_Handler,  /* 15: SysTick */
    /* LPC824 IRQs 0..31 (IRQ 10 = MRT per NXP UM10800 Table 52) */
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, /* 0..1 */
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, /* 2..3 */
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, /* 4..5 */
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, /* 6..7 */
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, /* 8..9 */
    (uint32_t)MRT_IRQHandler,  (uint32_t)Default_Handler, /* 10 (MRT), 11 */
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, /* 12, 13 */
    (uint32_t)Default_Handler, (uint32_t)WKT_IRQHandler,  /* 14, 15 (WKT) */
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)PININT0_IRQHandler, (uint32_t)PININT1_IRQHandler, /* 24, 25 */
    (uint32_t)PININT2_IRQHandler, (uint32_t)PININT3_IRQHandler, /* 26, 27 */
    (uint32_t)PININT4_IRQHandler, (uint32_t)Default_Handler,    /* 28, 29 */
    (uint32_t)Default_Handler, (uint32_t)Default_Handler        /* 30, 31 */
};

void Reset_Handler(void)
{
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) {
        *dst++ = *src++;
    }

    dst = &_sbss;
    while (dst < &_ebss) {
        *dst++ = 0UL;
    }

    (void)main();

    while (1) {
        __asm volatile ("wfi");
    }
}

void Default_Handler(void)
{
    /* Fail-safe: force PIO0_15 (Q12 DSG clamp) HIGH before halting if GPIO clock is on. */
    volatile uint32_t *gpio_dir0 = (volatile uint32_t *)0xA0002000UL;
    volatile uint32_t *gpio_set0 = (volatile uint32_t *)0xA0002200UL;
    *gpio_dir0 |= (1UL << 15);
    *gpio_set0  = (1UL << 15);

    while (1) {
        /* Let WWDT reset the MCU */
    }
}
