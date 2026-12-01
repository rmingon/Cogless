/* SPDX-License-Identifier: GPL-3.0-only OR LicenseRef-Cogless-Commercial
 * Copyright (c) 2026 Ronan Mingon */
/*
 * rc_input.c - servo PWM capture on PA1, see rc_input.h.
 * EXTI on both edges, time-stamped by SysTick (free-running, HCLK/8,
 * started by Delay_Init). TIM3 cannot do it: it has no prescaler (48 MHz,
 * 16 bit: wraps every 1.4 ms) and its counter is TIM3_CNT, not CNT.
 */
#include "rc_input.h"
#include "board.h"
#include "foc.h"

static volatile uint16_t rc_pulse;
static volatile uint32_t rc_last_ms;
static volatile uint8_t  rc_seen;
static volatile uint32_t rc_rise_ts;
/* The edges are time-stamped in this interrupt, which the control loop
 * delays by up to ~40 us: the raw width jitters by that much. The throttle
 * uses the median of the last three pulses, low-passed (1/4 per pulse). */
static uint16_t rc_raw[2];
static uint16_t rc_filt_x4;

#define RC_TICKS_PER_US  (BOARD_SYSCLK_HZ / 8U / 1000000U)   /* 6 */

void EXTI7_0_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));

void EXTI7_0_IRQHandler(void)
{
    if (EXTI->INTFR & EXTI_Line1)
    {
        uint32_t now = SysTick->CNT;
        EXTI->INTFR = EXTI_Line1;                       /* write 1 clears */
        if (GPIO_ReadInputDataBit(BOARD_RC_PORT, BOARD_RC_PIN))
        {
            rc_rise_ts = now;                           /* rising edge */
        }
        else
        {
            uint32_t width = (now - rc_rise_ts) / RC_TICKS_PER_US;  /* falling edge */
            if (width >= RC_PULSE_MIN_US && width <= RC_PULSE_MAX_US)
            {
                uint16_t w = (uint16_t)width, a = rc_raw[0], b = rc_raw[1];
                uint16_t lo = a < b ? a : b, hi = a < b ? b : a;
                uint16_t med = w < lo ? lo : (w > hi ? hi : w);

                if (!rc_seen || (w <= RC_THROTTLE_LOW_US && a <= RC_THROTTLE_LOW_US))
                {
                    rc_filt_x4 = (uint16_t)(w << 2);        /* first pulse, or zero throttle: at once */
                }
                else
                {
                    rc_filt_x4 = (uint16_t)(rc_filt_x4 + med - (rc_filt_x4 >> 2));
                }
                rc_raw[1]  = a;
                rc_raw[0]  = w;
                rc_pulse   = (uint16_t)(rc_filt_x4 >> 2);
                rc_last_ms = foc_millis();
                rc_seen    = 1;
            }
        }
    }
    else
    {
        EXTI->INTFR = 0xFF;
    }
}

void rc_init(void)
{
    GPIO_InitTypeDef g = {0};
    EXTI_InitTypeDef e = {0};

    RCC_PB2PeriphClockCmd(RCC_PB2Periph_AFIO | RCC_PB2Periph_GPIOA, ENABLE);

    g.GPIO_Pin   = BOARD_RC_PIN;
    g.GPIO_Mode  = GPIO_Mode_IPD;                          /* open input reads low */
    g.GPIO_Speed = GPIO_Speed_30MHz;
    GPIO_Init(BOARD_RC_PORT, &g);

    /* EXTI line 1 on PA1, both edges. */
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource1);
    e.EXTI_Line    = EXTI_Line1;
    e.EXTI_Mode    = EXTI_Mode_Interrupt;
    e.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
    e.EXTI_LineCmd = ENABLE;
    EXTI_Init(&e);
    EXTI_ClearITPendingBit(EXTI_Line1);
    NVIC_SetPriority(EXTI7_0_IRQn, 0x80);
    NVIC_EnableIRQ(EXTI7_0_IRQn);
}

uint8_t rc_valid(void)
{
    if (!rc_seen)
    {
        return 0;
    }
    return (foc_millis() - rc_last_ms) <= RC_TIMEOUT_MS;
}

uint16_t rc_pulse_us(void)
{
    return rc_pulse;
}

uint16_t rc_throttle(void)
{
    uint16_t p;

    if (!rc_valid())
    {
        return 0;
    }
    p = rc_pulse;
    if (p <= RC_THROTTLE_LOW_US)  return 0;
    if (p >= RC_THROTTLE_HIGH_US) return 1000;
    return (uint16_t)(((uint32_t)(p - RC_THROTTLE_LOW_US) * 1000U)
                      / (RC_THROTTLE_HIGH_US - RC_THROTTLE_LOW_US));
}
