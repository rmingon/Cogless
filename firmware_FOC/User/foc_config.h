/* SPDX-License-Identifier: GPL-3.0-only OR LicenseRef-Cogless-Commercial
 * Copyright (c) 2026 Ronan Mingon */
/*
 * foc_config.h - tunable parameters of the sensorless FOC controller.
 * Hardware facts (pins, dividers, shunt) live in board.h, motor parameters
 * in motor_params.h. Every constant below is folded at compile time; the
 * control loop itself has no division and no floating point.
 */
#ifndef FOC_CONFIG_H
#define FOC_CONFIG_H

#include "board.h"
#include "motor_params.h"

/* ------------------------------------------------------------------ PWM */
/* The control path takes up to 1950 timer ticks (41 us): it fits a 20 kHz
 * period (2400 ticks), not a shorter one. PWM_PERIODS_PER_TICK 2 runs it on
 * every other PWM period: 40 kHz PWM, 20 kHz loop, and the measurement
 * pattern rings at 20 kHz instead of 10 kHz.
 * Supported pairs: 20000 / 1 and 40000 / 2. */
#define PWM_FREQ_HZ              40000U
#define PWM_PERIODS_PER_TICK     2U
/* centre-aligned: 0 -> ARR -> 0 in one PWM period */
#define PWM_PERIOD_TICKS         (BOARD_TIM1_CLK_HZ / (2U * PWM_FREQ_HZ))
#define PWM_DEAD_TIME_NS         400U
#define PWM_DEAD_TIME_TICKS      ((PWM_DEAD_TIME_NS * (BOARD_TIM1_CLK_HZ / 1000000U)) / 1000U)
/* highest compare value: the high side must switch off every period so
 * the bootstrap capacitor recharges */
#define PWM_CCR_MAX              (PWM_PERIOD_TICKS * 95U / 100U)
/* lowest compare value. One PWM period per tick: the B trigger
 * (c_lo + delay) must fire after the interrupt has read the previous result
 * (it enters ~46 ticks after the bottom). */
#define PWM_CCR_MIN              70U

/* ------------------------------------------------ single-shunt sampling
 * One active vector is read per period, twice: on the up-count of TIM1 and
 * at the mirrored instant on the down-count. TIM2 is reset by TIM1 at every
 * bottom and carries both triggers:
 *   up:   TIM2 CC3 -> injected group (then Vbus, NTC)
 *   down: TIM2 CC1 -> regular group
 * The vector is either the one where one high side conducts (i_dc = +i of
 * the phase with the longest pulse) or the one where two conduct (i_dc = -i
 * of the phase with the shortest); consecutive periods read different
 * phases, the third current is the negated sum.
 * Why twice: the ripple is antisymmetric around the top of the count, so
 * the mean of two mirrored samples is the mean current. A single sample
 * sits on the slope of the ripple (amps of error on a 3 uH motor).
 * Windows shorter than SHUNT_MIN_WINDOW_TICKS are stretched by a pattern
 * whose volt-seconds are given back (see modulate() in foc.c).
 */
/* edge -> ADC trigger: dead time + switching ringing + PGA settling, ~1 us */
#define SHUNT_TRIG_DELAY_TICKS   48U
/* shortest active vector that yields a clean sample: trigger delay, ADC
 * sampling window and a margin. Keep it short: at low modulation the outer
 * phases are pushed apart by this much. */
#define SHUNT_MIN_WINDOW_TICKS   96U
/* One PWM period per tick only.
 * 1: push W - d: the sampled vector is exactly W wide, the odd period is
 *    not sampled (foc_diag.sample_invalid counts it, not a warning sign).
 * 0: push W + d: both periods sampled, up to three times the ripple. */
#define SHUNT_PATTERN_MINIMAL    1
/* TIM2 CNT minus TIM1 CNT during the up-count (reset latency) */
#define TIM2_SKEW_TICKS          (-8)
#define ADC_SHUNT_SAMPLE         ADC_SampleTime_CyclesMode2   /* 11.5 ADC clocks = 23 ticks */
/* length of that sampling window in timer ticks: the down-count trigger
 * fires this much earlier so the two windows mirror each other */
#define SHUNT_SAMPLE_TICKS       23U
/* added to the down-count trigger, ticks. 0 = exact mirror of the up-count
 * one. Trim: with the rotor held still in ALIGN the q voltage
 * (m.al_vq_min / max) must sit near 0. */
#define SHUNT_DOWN_SKEW_TICKS    0
/* injected sequence (shunt 24 ADC clocks, then two slow channels of 68):
 * 160 ADC clocks = 320 ticks. The down-count trigger must come after it. */
#define ADC_INJ_SEQ_TICKS        320U
#define ADC_SLOW_SAMPLE          ADC_SampleTime_CyclesMode5   /* 33k/8.2k dividers, NTC    */
/* +1: the PGA output rises when current flows from the low sides to the
 * battery minus. Set to -1 if the samples come out negative during the
 * alignment (foc_diag.i_a_ma). */
#define SHUNT_SIGN               1
/* The shunt path reads high while the current ramps in the sampled vector
 * (sample later than its nominal instant, shunt inductance): by this many
 * mA per mV of voltage across the phase inductance, Q10. 0 disables.
 * Trim: FOC_PROBE_ALIGN_MV 1 (no voltage, no current) must read id near 0. */
#define SHUNT_RAMP_COMP_Q10      195

/* ---------------------------------------------------------- control tick */
#define CTRL_TICK_HZ             (PWM_FREQ_HZ / PWM_PERIODS_PER_TICK)
#define CTRL_DT_US               (1000000U / CTRL_TICK_HZ)
#define MS_TO_TICKS(ms)          ((uint32_t)(ms) * CTRL_TICK_HZ / 1000U)
/* electrical rpm -> rotor speed in angle units (65536 = one electrical
 * turn) per control tick, with 16 fractional bits */
#define WQ16_PER_ERPM            ((uint32_t)(4294967296.0 / (60.0 * CTRL_TICK_HZ) + 0.5))
#define ERPM_TO_WQ16(erpm)       ((int32_t)((erpm) * WQ16_PER_ERPM))
/* 1: control interrupt code in RAM (flash needs 2 wait states at 48 MHz) */
#define FOC_ISR_IN_RAM           1

/* --------------------------------------------------------- current loop
 * PI on d and q, gains from the motor model: Kp = L wc, Ki = R wc. */
/* 300 Hz: the d/q estimate needs a few phase samples to settle */
#define CC_BW_HZ                 300U
#define CC_W_RAD                 (6.283185307 * CC_BW_HZ)
#define CC_KP_Q16                ((int32_t)(MOTOR_L_UH * 1e-6 * CC_W_RAD * 65536.0 + 0.5))        /* mV per mA, Q16 */
#define CC_KI_Q16                ((int32_t)(MOTOR_R_MOHM * 1e-3 * CC_W_RAD * 65536.0 / CTRL_TICK_HZ + 0.5))
/* voltage vector limit as a fraction of Vbus: linear SVM range (1/sqrt 3)
 * reduced by the bootstrap cap, one sampling window, and what the compare
 * range leaves on each side of the middle */
#define V_SPAN_A_TICKS           (PWM_CCR_MAX - SHUNT_MIN_WINDOW_TICKS)
#define V_SPAN_B_TICKS           (2U * (PWM_PERIOD_TICKS / 2U - PWM_CCR_MIN))
#define V_SPAN_C_TICKS           (2U * (PWM_CCR_MAX - PWM_PERIOD_TICKS / 2U))
#define V_SPAN_AB_TICKS          (V_SPAN_A_TICKS < V_SPAN_B_TICKS ? V_SPAN_A_TICKS : V_SPAN_B_TICKS)
#define V_SPAN_TICKS             (V_SPAN_AB_TICKS < V_SPAN_C_TICKS ? V_SPAN_AB_TICKS : V_SPAN_C_TICKS)
#define V_LIM_Q16                ((int32_t)(0.57735 * (double)V_SPAN_TICKS / PWM_PERIOD_TICKS * 65536.0))
/* d-axis share of the limit (3/8); q gets sqrt(1 - (3/8)^2) = 0.927 */
#define VD_LIM_SHIFT_NUM         3
#define VQ_LIM_Q14               15186

/* --------------------------------------------------------- flux observer
 * Flux linkage in Q14 per unit (16384 = MOTOR_FLUX_NWB). Each tick:
 *   psi += (v - R i) dt  +  gain * (psi - L i) * (1 - |psi - L i|^2)
 * then a PLL tracks the angle of (psi - L i). */
#define K_EMF_Q10                ((int32_t)(((uint64_t)CTRL_DT_US * 16384U * 1024U) / MOTOR_FLUX_NWB))
#define K_LI_Q10                 ((int32_t)(((uint64_t)MOTOR_L_UH * 16384U * 1024U) / MOTOR_FLUX_NWB))
#define R_Q16                    ((int32_t)(((uint32_t)MOTOR_R_MOHM * 65536U) / 1000U))
#define OBS_ONE_Q14              16384
#define OBS_ONE_SQ_Q28           (OBS_ONE_Q14 * OBS_ONE_Q14)
#define OBS_PSI_CLAMP_Q14        24000             /* keeps the squares inside 32 bits */
#define OBS_GAIN_SHIFT           5U                /* radius correction = error / 32 per tick */
/* PLL: natural frequency and damping */
#define PLL_BW_HZ                150U
#define PLL_ZETA                 0.707
#define PLL_WN                   (6.283185307 * PLL_BW_HZ)
#define PLL_DT                   (1.0 / CTRL_TICK_HZ)
/* 0.63662 = (65536 / 2 pi) / 16384: Q14 sine of the error -> angle units */
#define PLL_KP_Q16               ((int32_t)(2.0 * PLL_ZETA * PLL_WN * PLL_DT * 0.63662 * 65536.0 + 0.5))
#define PLL_KI_Q20               ((int32_t)(PLL_WN * PLL_WN * PLL_DT * PLL_DT * 0.63662 * 1048576.0 + 0.5))
/* angle advance applied to the estimate, in quarter control ticks: the
 * estimate is the angle at the bottom of tick k, its voltage is centred on
 * the middle of tick k+1, 1.5 ticks later. Check: the d voltage at speed
 * (m.run_vd_mv) must stay near 0; positive = frame leading the rotor. */
#define FOC_ANGLE_ADV_Q2         6
/* age of the measured phase current, in quarter control ticks, counted
 * back from the middle of the tick being computed: sampled at the top of
 * the previous period (2 ticks), or of the second period of the previous
 * tick (1.75 ticks) */
#if PWM_PERIODS_PER_TICK == 2U
#define FOC_ANGLE_ADV_I_Q2       7
#else
#define FOC_ANGLE_ADV_I_Q2       8
#endif
/* observer radius error (Q14, 8192 = 50 %) tolerated in closed loop */
#define OBS_FLUX_ERR_MAX_Q14     8192
#define OBS_DESYNC_MS            200U

/* --------------------------------------------------------- start-up (I/f)
 * Current vector forced along an open-loop angle: held still (alignment),
 * then accelerated; the observer runs alongside and takes over once its
 * speed agrees with the forced one. */
#define PRECHARGE_MS             10U       /* all low sides on: bootstraps */
#define START_I_MA               4000
#define START_I_RAMP_MS          100U      /* 0 -> START_I_MA */
#define START_ALIGN_MS           300U
/* Forced acceleration. The rotor on the forced field is a spring with no
 * damper: a slow ramp dwells on its resonance and the rotor drops out.
 * With a large propeller this may have to come down. */
#define START_ACCEL_ERPM_PER_S   20000U
/* the forced speed stops rising here and holds until the hand-off or the
 * time-out */
#define START_OL_MAX_ERPM        12000U
#define START_ACCEL_WQ16_PER_TICK ((int32_t)((double)START_ACCEL_ERPM_PER_S * WQ16_PER_ERPM / CTRL_TICK_HZ + 0.5))
#define START_HANDOFF_ERPM       5000U
#define START_HANDOFF_TOL_SHIFT  2U        /* |w_obs - w_ol| < w_ol / 4 */
#define START_HANDOFF_MS         100U
#define START_TIMEOUT_MS         2000U     /* RAMP longer than this: STALL */

/* ------------------------------------------------------------- closed loop */
#define I_MAX_MA                 20000     /* q current at full throttle */
#define IQ_SLEW_MA_PER_MS        100
#define IQ_SLEW_MA_PER_TICK      ((int32_t)((IQ_SLEW_MA_PER_MS * 1000L) / (long)CTRL_TICK_HZ))
/* speed ceiling: the loop needs ~10 samples per electrical period. Above
 * ERPM_MAX the q reference is folded back. */
#define ERPM_MAX                 ((CTRL_TICK_HZ / 10U) * 60U)   /* 120 000 at 20 kHz */
#define ERPM_MIN_RUN             1500U     /* below this in RUN for STALL_MS: stall */
/* low-speed floor: with the throttle applied the q current is at least
 * START_I_MA below RUN_FLOOR_ERPM, fading to 0 at twice that speed. The
 * observer is weak at low speed; this sets the idle speed. */
#define RUN_FLOOR_ERPM           8000U
#define STALL_MS                 300U
#define STOP_THROTTLE_MS         300U      /* zero throttle this long: outputs off (coast) */
#define GOV_STEP_MA              20        /* fold-back slope, mA per tick */
/* speed ceiling: q current it may apply against the rotation, and how far
 * the bus may rise above its value at the start before it stops braking */
#define GOV_BRAKE_MA             2000
#define GOV_BRAKE_DV_MV          500U
#define OVERSPEED_MS             50U       /* this long 50 % above the ceiling: fault, coast */

/* ------------------------------------------------------------ protection */
/* PGA -> CMP2 -> TIM1 break. Keep it at 1: its trips are real current. */
#define HW_OC_BREAK_ENABLE       1
#define I_SW_FAULT_MA            35000     /* I_SW_FAULT_SAMPLES samples above -> fault */
#define I_SW_FAULT_SAMPLES       3U
#define I_FOLD_MA                25000     /* phase current above this: q reference folded */
#define I_FILTER_SHIFT           4U
#define VBUS_FILTER_SHIFT        4U
#define VBUS_MIN_STARTUP_MV      6000      /* below this: no pack, no arming */
/* bench build: catches a current-limited supply folding back before the
 * MCU supply and the debug link go down */
#define VBUS_SAG_FAULT_MV        (TEST_AUTORUN ? 8500 : 6000)
#define VBUS_SAG_SAMPLES         4U
#define CELL_MV_WARN             3300      /* per cell: fold back */
#define CELL_MV_CUTOFF           3000      /* per cell: stop */
#define NTC_PRESENT              1
#define TEMP_DERATE_START_C      80
#define TEMP_CUTOFF_C            100
/* more than OVR_WINDOW_MAX lost control ticks within OVR_WINDOW_TICKS
 * (power of two, ~200 ms) with the bridge on: overrun fault */
#define OVR_WINDOW_TICKS         4096U
#define OVR_WINDOW_MAX           32U
/* consecutive ticks without both shunt samples while the bridge is on */
#define SAMPLE_MISS_MAX          8U

/* ----------------------------------------------------------------- beeps */
#define BEEP_ENABLE              1
#define BEEP_I_MA                1500      /* square current on the d axis */

/* ------------------------------------------------------------ diagnostics */
#ifndef FOC_TRACE_LEN
#define FOC_TRACE_LEN            16        /* entries, 0 disables (RAM is short: the interrupt code lives there too) */
#endif
#define FOC_TRACE_DIV_SHIFT      3U        /* one entry every 8 ticks */

/* --------------------------------------------------------------- tests
 * FOC_PROBE_ALIGN_MV != 0: current-path probe. ALIGN ramps a d-axis voltage
 * at angle 0 (U positive, V and W return) up to this value, PI bypassed,
 * and never leaves ALIGN; it ends when the throttle returns to 0.
 * Read m.id_filt_x16 / 16 (mA): positive (negative = SHUNT_SIGN -1), held
 * near FOC_PROBE_I_MAX_MA. The supply ammeter shows input power / bus
 * voltage, not the phase current: it must rise by a few tens of mA only.
 * Supply limited to ~3 A, no propeller. 0 = normal firmware. */
#define FOC_PROBE_ALIGN_MV       0
/* the ramp holds once the measured phase current reaches this value. It
 * relies on the measurement under test: keep the supply limit below it. */
#define FOC_PROBE_I_MAX_MA       5000
/* ramp rate, Q8 mV per tick (1 = 78 mV/s at 20 kHz) */
#define FOC_PROBE_RAMP_Q8        1
/* TEST_AUTORUN 1: no RC input, arms after TEST_AUTORUN_DELAY_MS and holds
 * TEST_AUTORUN_THROTTLE. Keep 0 in a committed build: the motor must
 * never run without a throttle source. */
#define TEST_AUTORUN             0
/* 1: the test also starts after a debugger or software reset (keeps the
 * debug session alive, no battery re-plug needed). 0: power-on reset only. */
#define TEST_AUTORUN_ANY_RESET   1
#define TEST_AUTORUN_DELAY_MS    3000U
#define TEST_AUTORUN_THROTTLE    150U
/* speed ceiling of the autorun build */
#define TEST_AUTORUN_ERPM_MAX    30000U
/* filtered d or q current above this in the autorun build: SW over-current
 * fault. Not applied to the single samples: they carry the ripple of the
 * measurement pattern. */
#define TEST_AUTORUN_I_TRIP_MA   12000
/* single shunt sample above this in the autorun build: same fault */
#define TEST_AUTORUN_I_RAW_TRIP_MA 25000
#define TEST_AUTORUN_ON_MS       10000U
#define TEST_AUTORUN_OFF_MS      15000U    /* an unloaded rotor needs more than 8 s to coast to a stop */

/* ------------------------------------------------------------ sanity */
#if PWM_PERIODS_PER_TICK != 1U && PWM_PERIODS_PER_TICK != 2U
#error "PWM_PERIODS_PER_TICK must be 1 or 2"
#endif
#if PWM_PERIODS_PER_TICK == 2U && !SHUNT_PATTERN_MINIMAL
#error "two PWM periods per tick: only the minimal measurement pattern is implemented"
#endif
#if (2U * SHUNT_MIN_WINDOW_TICKS + SHUNT_TRIG_DELAY_TICKS) > PWM_CCR_MAX / 2U
#error "sampling windows too long for this PWM period"
#endif
#if (2U * (SHUNT_TRIG_DELAY_TICKS + SHUNT_SAMPLE_TICKS)) > (PWM_PERIOD_TICKS - ADC_INJ_SEQ_TICKS)
#error "no room for the injected sequence between the two shunt samples"
#endif
#if I_FOLD_MA >= I_SW_FAULT_MA
#error "I_FOLD_MA must stay below I_SW_FAULT_MA"
#endif
#if I_MAX_MA > I_FOLD_MA
#error "I_MAX_MA must stay at or below I_FOLD_MA"
#endif
#if TEST_AUTORUN || FOC_PROBE_ALIGN_MV
#warning "test build (TEST_AUTORUN / FOC_PROBE_ALIGN_MV): current-limited supply only, never on a battery"
#endif
/* the CMP2 break is the only protection that acts without software */
#if !HW_OC_BREAK_ENABLE
#error "HW_OC_BREAK_ENABLE must stay 1"
#endif

#endif /* FOC_CONFIG_H */
