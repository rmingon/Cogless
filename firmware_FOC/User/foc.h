/* SPDX-License-Identifier: GPL-3.0-only OR LicenseRef-Cogless-Commercial
 * Copyright (c) 2026 Ronan Mingon */
/*
 * foc.h - sensorless field-oriented control for the Cogless ESC
 * (CH32M007G8R6 with integrated 3-phase gate driver, single shunt).
 *
 * Control tick = one PWM period, or two (PWM_PERIODS_PER_TICK: 40 kHz PWM
 * with a 20 kHz loop), in the TIM1 update interrupt at the bottom of the
 * centre-aligned count:
 *   - two mirrored shunt samples per period (TIM2 CC3 on the up-count,
 *     CC1 on the down-count) give one phase current free of ripple, two
 *     consecutive periods give two phases, the third is the negated sum
 *   - Clarke / Park, flux observer + PLL (angle, speed), PI on d and q,
 *     inverse Park, min/max injection SVM, sampling windows
 *   - I/f start-up, speed ceiling, current fold-back, faults
 * Hardware over-current: PGA -> CMP2 -> TIM1 break.
 *
 * The control loop runs in interrupt context; the init, command and
 * status functions are called from main().
 */
#ifndef FOC_H
#define FOC_H

#include <stdint.h>

typedef enum
{
    FOC_STOPPED = 0,   /* bridge off (MOE = 0), rotor coasting             */
    FOC_PRECHARGE,     /* all low sides on: bootstrap capacitors fill       */
    FOC_ALIGN,         /* current vector held still, rotor parks            */
    FOC_RAMP,          /* current vector accelerated, observer converging   */
    FOC_RUN,           /* closed loop on the observer angle                 */
    FOC_BEEP,          /* tone: square current on the d axis, rotor still   */
    FOC_FAULT,         /* bridge off, see foc_fault()                       */
} foc_state_t;

typedef enum
{
    FOC_FAULT_NONE = 0,
    FOC_FAULT_HW_OVERCURRENT,  /* CMP2 tripped the TIM1 break input          */
    FOC_FAULT_SW_OVERCURRENT,  /* shunt sample or filtered d/q current above I_SW_FAULT_MA */
    FOC_FAULT_DESYNC,          /* observer lost the flux while running        */
    FOC_FAULT_STALL,           /* start-up never handed off, or speed collapsed */
    FOC_FAULT_UNDERVOLTAGE,    /* bus sag, or raised by main() from the cells  */
    FOC_FAULT_OVERTEMP,        /* raised by main() from the NTC               */
    FOC_FAULT_OVERRUN,         /* control loop too late for too long          */
    FOC_FAULT_SAMPLE,          /* shunt samples missing (ADC trigger problem)  */
    FOC_FAULT_OVERSPEED,       /* speed stayed 50 % above the ceiling           */
} foc_fault_t;

/* Returns 0 when the control loop is running and the shunt offset is
 * calibrated, 1 if the loop never ran or if the ADC triggers do not fire at
 * the TIM2 compare match (see foc_trig_selftest): the caller must not start
 * the motor. */
uint8_t       foc_init(void);
/* TIM2 count when the regular [0] and injected [1] conversions of the boot
 * self-test ended: about 20050 and 40320 when the triggers are right, a few
 * hundred when they fire at the TIM2 reset, 0xFFFF when nothing converted. */
extern volatile uint16_t foc_trig_selftest[2];
/* Shunt zero at boot with the bridge off, raw LSB: [0] regular group,
 * [1] injected group. foc_init() returns 1 when they differ by more than 40 LSB (1.6 A) or
 * sit more than 150 LSB from mid-scale. */
extern volatile uint16_t foc_zero_selftest[2];

/* Call once per millisecond from main(): the few divisions of the
 * controller (Vbus scaling, speed in rpm) live here, not in the loop. */
void          foc_slow_update(void);

/* Commands (main context) */
void          foc_start(void);                      /* STOPPED -> PRECHARGE -> ALIGN -> RAMP -> RUN */
void          foc_stop(void);                       /* coast                     */
void          foc_set_throttle(uint16_t permille);  /* 0..1000 -> q current      */
void          foc_set_direction(uint8_t reverse);   /* only while STOPPED        */
void          foc_set_current_limit(uint16_t permille); /* thermal / voltage derating of I_MAX_MA */
void          foc_raise_fault(foc_fault_t fault);
void          foc_clear_fault(void);                /* FAULT -> STOPPED          */
/* Tone through the windings, only from STOPPED. Non-blocking. */
void          foc_beep(uint16_t freq_hz, uint16_t ms);
uint8_t       foc_beep_busy(void);

/* Status */
foc_state_t   foc_state(void);
foc_fault_t   foc_fault(void);
uint32_t      foc_fault_time_ms(void);
int32_t       foc_erpm(void);              /* signed electrical rpm, from foc_slow_update() */
int32_t       foc_iq_ma(void);             /* filtered q current             */
int32_t       foc_id_ma(void);             /* filtered d current             */
uint16_t      foc_vbus_mv(void);           /* filtered bus voltage           */
uint16_t      foc_ntc_raw(void);           /* last NTC conversion (raw LSB)  */
uint16_t      foc_throttle(void);          /* last commanded, 0..1000        */
uint32_t      foc_millis(void);            /* ms since boot (control tick)   */

typedef struct
{
    uint16_t isr_max_ticks;   /* longest control interrupt, TIM1 ticks (a tick lasts CLK / CTRL_TICK_HZ = 2400) */
    uint16_t overrun;         /* control ticks lost since foc_init            */
    uint16_t sample_miss;     /* ticks without both shunt samples             */
    uint16_t sample_invalid;  /* ticks with no vector wide enough to sample   */
    uint16_t phase_err;       /* update interrupts not at the bottom          */
    int16_t  flux_err_q14;    /* observer radius error, 0 = on the circle     */
    int32_t  i_a_ma;          /* last shunt sample on the up-count, mA        */
    int32_t  i_b_ma;          /* last shunt sample on the down-count, mA      */
    int32_t  i_offset_lsb;    /* PGA output at zero current                   */
    uint8_t  fault_state;     /* foc_state_t when the last fault was raised   */
    int32_t  fault_i_ma;      /* largest phase current at the last fault      */
    int32_t  omega_q16;       /* observer speed, angle units per tick, Q16    */
} foc_diag_t;
void          foc_get_diag(foc_diag_t *d);

#endif /* FOC_H */
