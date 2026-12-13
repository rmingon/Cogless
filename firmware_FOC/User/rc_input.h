/* SPDX-License-Identifier: GPL-3.0-only OR LicenseRef-Cogless-Commercial
 * Copyright (c) 2026 Ronan Mingon */
/*
 * rc_input.h - servo PWM (1000..2000 us) throttle input on J2.3 (PA1).
 *
 * EXTI interrupt on both edges of PA1, time-stamped by SysTick, which
 * Delay_Init() starts as a free 32-bit counter at HCLK/8 (6 MHz). TIM2 is
 * not available here: the FOC loop uses it as a slave of TIM1 for the
 * second shunt sample. TIM3 has no prescaler (48 MHz, 16 bit), too short
 * for a 2 ms pulse. No TIM2 remap either:
 * TIM2 remaps 5/6 would steal PA0/PA2/PA3 from the TIM1 gate driver.
 * Anything outside 800..2300 us is ignored. A missing signal for
 * RC_TIMEOUT_MS invalidates the input (failsafe).
 */
#ifndef RC_INPUT_H
#define RC_INPUT_H

#include <stdint.h>

#define RC_PULSE_MIN_US       800U
#define RC_PULSE_MAX_US       2300U
#define RC_THROTTLE_LOW_US    1050U    /* at or below: throttle 0, arming level */
#define RC_THROTTLE_HIGH_US   1950U    /* at or above: throttle 100 %           */
#define RC_TIMEOUT_MS         100U
#define RC_ARM_TIME_MS        1000U    /* zero throttle held this long to arm   */

/* 1: DShot300 instead of servo PWM. The line is sampled by DMA at 2.4 MHz,
 * paced by TIM3 (DMA channels 1 and 4). Not run on hardware: the DMA takes
 * bus cycles from the control interrupt, check isr_max with the bridge off
 * before any motor test. No bidirectional DShot, commands 1..47 read as
 * zero throttle. Needs FOC_TRACE_LEN 0: there is no RAM for both. */
#ifndef RC_INPUT_DSHOT300
#define RC_INPUT_DSHOT300     0
#endif

void     rc_init(void);
#if RC_INPUT_DSHOT300
void     rc_poll(void);               /* main loop, every pass          */
#else
#define  rc_poll()            ((void)0)
#endif
uint8_t  rc_valid(void);              /* pulses arriving, not timed out */
uint16_t rc_pulse_us(void);           /* last pulse width, or DShot value */
uint16_t rc_throttle(void);           /* 0..1000, 0 when invalid        */

#endif /* RC_INPUT_H */
