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
/* The full control path takes up to 1850 timer ticks in RUN (38 us, read
 * on the board): it fits a 20 kHz period (2400 ticks), not a shorter one.
 * PWM_PERIODS_PER_TICK 2 runs the control loop on every other PWM period
 * instead: 40 kHz PWM with the same 20 kHz loop. The two periods of a
 * control tick carry the same nominal voltage; the measurement pattern
 * (see the sampling section) is added in the second one, which is the one
 * sampled, and taken back in the first one, so it rings at the control
 * rate (20 kHz) instead of half of it (10 kHz, audible).
 * Validated pairs: 20000 / 1 and 40000 / 2. */
#define PWM_FREQ_HZ              40000U
#define PWM_PERIODS_PER_TICK     2U
/* centre-aligned: 0 -> ARR -> 0 in one PWM period */
#define PWM_PERIOD_TICKS         (BOARD_TIM1_CLK_HZ / (2U * PWM_FREQ_HZ))
#define PWM_DEAD_TIME_NS         400U
#define PWM_DEAD_TIME_TICKS      ((PWM_DEAD_TIME_NS * (BOARD_TIM1_CLK_HZ / 1000000U)) / 1000U)
/* highest compare value: the high side must switch off every period so
 * the bootstrap capacitor recharges */
#define PWM_CCR_MAX              (PWM_PERIOD_TICKS * 95U / 100U)
/* lowest compare value: the B trigger (c_lo + delay) must fire late enough
 * for the interrupt (entered ~46 ticks after the bottom) to have read the
 * previous period's result before the new conversion ends */
#define PWM_CCR_MIN              70U

/* ------------------------------------------------ single-shunt sampling
 * One active vector is read per period, twice: on the up-count of TIM1 and
 * at the mirrored instant on the down-count. TIM2 is reset by TIM1 at every
 * bottom and carries both triggers:
 *   up:   TIM2 CC3 -> injected group (then Vbus, NTC)
 *   down: TIM2 CC1 -> regular group
 * The vector is either the one where one high side conducts
 * (i_dc = +i of the phase with the longest pulse) or the one where two
 * conduct (i_dc = -i of the phase with the shortest pulse); consecutive
 * periods read different phases, the third current is the negated sum.
 * Why twice: the PWM voltage of a period is symmetric around the top of
 * the count, so the current ripple is antisymmetric around it and the mean
 * of two mirrored samples is the current at the top, which is the mean
 * current. A single sample sits on the slope of the ripple instead: on
 * this 3 uH motor that was about 2 A of error, turning with the sector
 * (2026-11-13: at standstill the regulator needed 99 mV on d and 140 mV on
 * q to "hold 4 A on d", i.e. the real current vector was about 55 degrees
 * away from the measured one, and the forced start failed one time in
 * three).
 * Both windows are still stretched to SHUNT_MIN_WINDOW_TICKS when the
 * modulation makes them shorter; the volt-seconds are given back next
 * period.
 */
/* edge -> ADC trigger: dead time + switching ringing + PGA settling, ~1 us */
#define SHUNT_TRIG_DELAY_TICKS   48U
/* shortest active vector that yields a clean sample: the trigger delay,
 * the ADC sampling window (7.5 ADC clocks = 15 ticks) and a margin.
 * Keep it as short as possible: at low modulation the outer phases are
 * pushed apart by this much (about 0.8 V on 12 V) and the ticks given back
 * next period, which rings the windings at fPWM / 2. */
#define SHUNT_MIN_WINDOW_TICKS   96U
/* 1: smallest pattern (push W - d): the sampled vector is exactly W wide,
 * the shunt is read on one period out of two while a pattern runs, and
 * foc_diag.sample_invalid counts every odd period (not a warning sign).
 * 0: push W + d, both periods sampled, but the even vector grows to W + 2 d
 * and with it the ripple: up to three times W just before the pattern
 * stops. On the 3 uH motor that was 17.8 A between the two samples of one
 * vector during the forced ramp (2026-11-13), and in simulation the rotor
 * swings +/- 50 degrees around the forced field instead of 15. */
#define SHUNT_PATTERN_MINIMAL    1
/* TIM2 CNT minus TIM1 CNT during the up-count (reset latency). Measured
 * 2026-10-02: TIM2 33 / TIM1 46 at the interrupt entry, minus ~5 ticks
 * between the two reads */
#define TIM2_SKEW_TICKS          (-8)
#define ADC_SHUNT_SAMPLE         ADC_SampleTime_CyclesMode2   /* 11.5 ADC clocks = 23 ticks, as validated on the six-step firmware */
/* length of that sampling window in timer ticks: the down-count trigger
 * fires this much earlier so the two windows mirror each other */
#define SHUNT_SAMPLE_TICKS       23U
/* added to the down-count trigger, ticks. 0 = exact mirror of the up-count
 * one around the top of the count. Bench trim: with the rotor held still in
 * ALIGN the q voltage (m.al_vq_min / max) must sit near 0. */
#define SHUNT_DOWN_SKEW_TICKS    0
/* injected sequence (shunt 24 ADC clocks, then two slow channels of 68):
 * 160 ADC clocks = 320 ticks. The down-count trigger must come after it. */
#define ADC_INJ_SEQ_TICKS        320U
#define ADC_SLOW_SAMPLE          ADC_SampleTime_CyclesMode5   /* 33k/8.2k dividers, NTC    */
/* +1: the PGA output rises when current flows from the low sides to the
 * battery minus (motoring current on the sampled phase reads positive).
 * Check at the bench and set to -1 if the i_dc samples come out negative
 * during the alignment (foc_diag.i_a_ma). */
#define SHUNT_SIGN               1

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
/* 300 Hz: with a pattern running a phase current arrives every other
 * period and the d/q estimate needs a few of them */
#define CC_BW_HZ                 300U
#define CC_W_RAD                 (6.283185307 * CC_BW_HZ)
#define CC_KP_Q16                ((int32_t)(MOTOR_L_UH * 1e-6 * CC_W_RAD * 65536.0 + 0.5))        /* mV per mA, Q16 */
#define CC_KI_Q16                ((int32_t)(MOTOR_R_MOHM * 1e-3 * CC_W_RAD * 65536.0 / CTRL_TICK_HZ + 0.5))
/* voltage vector limit as a fraction of Vbus: linear SVM range (1/sqrt 3)
 * reduced by the bootstrap cap and one sampling window, and by what the
 * compare range leaves on each side of the middle (the lower bound is a
 * fixed number of ticks, it weighs more on a short period) */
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
/* angle advance applied to the estimate, in quarter PWM periods. The
 * estimate made in the interrupt at the bottom of period k is the angle at
 * that instant, and its voltage set is centred on the top of period k+1:
 * 1.5 periods. Read on the board, 2026-12-01 (A2212, 12.5 V, no load): with
 * 9 (2.25 periods) the d voltage grew as the square of the speed (270, 576,
 * 1005 mV at 29 400, 44 200, 59 000 eRPM), a frame leading the rotor by
 * 0.78 period (13 degrees at 59 000 eRPM); with 6 it reads 10 mV at
 * 59 100 eRPM (m.run_vd_mv). */
#define FOC_ANGLE_ADV_Q2         6
/* age of the measured phase current, in quarter control ticks, counted
 * back from the middle of the tick being computed. One PWM period per tick:
 * the sample is the one at the top of the previous period, 2 ticks. Two
 * PWM periods per tick: it is taken at the top of the second period of the
 * previous tick, a quarter tick before the interrupt: 1.75 ticks. */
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
 * damper (about 35 to 55 Hz electrical with 4 A on a bare 2205 rotor, my
 * estimate): a slow ramp dwells on that resonance and on its 2x and 6x
 * crossings, and the rotor drops out before 2000 eRPM about one start in
 * two (seen 2026-11-13 at 4000 eRPM/s). 20 000 eRPM/s crosses them five
 * times faster and still asks under 1 mN.m of a bare rotor; with a large
 * propeller this may have to come down. */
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
#define ERPM_MAX                 ((CTRL_TICK_HZ / 10U) * 60U)   /* 96 000 at 16 kHz, 120 000 at 20 kHz */
#define ERPM_MIN_RUN             1500U     /* below this in RUN for STALL_MS: stall */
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
/* bench build: a current-limited supply that folds back is caught here,
 * bridge off and snapshot kept, before the MCU supply and the debug link
 * go down with it */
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
#define FOC_TRACE_LEN            16        /* entries, 0 disables (RAM is short: the interrupt code lives there too) */
#define FOC_TRACE_DIV_SHIFT      3U        /* one entry every 8 ticks */

/* --------------------------------------------------------------- tests
 * FOC_PROBE_ALIGN_MV != 0: current-path probe. ALIGN applies this fixed
 * d-axis voltage at angle 0 (U positive, V and W return) with the PI
 * bypassed and never leaves ALIGN. Read m.id_filt_x16 / 16 (mA): positive
 * (negative = SHUNT_SIGN -1) and held near FOC_PROBE_I_MAX_MA at the end of
 * the ramp. The supply ammeter does NOT show the phase current: it shows
 * input power / bus voltage, a few tens of mA above idle for several amps
 * in the phases (simulated on the 8 uH / 15 mohm motor). That is the check:
 * a supply current rising by more than ~0.3 A, or hitting its limit, while
 * the firmware reads a few amps means the measurement is wrong.
 * m.probe_ia_avg / probe_ib_avg are raw averages of the up-count and
 * down-count shunt samples over all periods: the phase and the sign they
 * read alternate from one period to the next, so they mean little alone.
 * Phase current ~ (V - dead-time loss) / (1.5 R): on a 15 mohm motor the
 * full 600 mV would be about 27 A, so this value is only the ceiling of
 * the ramp below. Limit the supply to ~3 A, no propeller. The probe ends
 * when the throttle returns to 0. 0 = normal firmware. */
#define FOC_PROBE_ALIGN_MV       0
/* the ramp stops rising once the measured phase current reaches this value.
 * It relies on the measurement under test, so it comes on top of the supply
 * current limit, not instead of it: keep the supply limit below it. */
#define FOC_PROBE_I_MAX_MA       5000
/* the probe voltage ramps from 0 at this rate (Q8 mV per tick: 1 = 78 mV/s
 * at 20 kHz) up to FOC_PROBE_ALIGN_MV. Set the supply current limit to a
 * known value: when it collapses the bus (UNDERVOLTAGE fault) the supply
 * delivers exactly that input current (not the phase current, which is
 * much larger at low voltage), and the fault snapshot keeps fault_vd_mv
 * (dead-time threshold + R i) and fault_id_ma (what the shunt path read). */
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
/* speed ceiling of the autorun build: an unloaded motor reaches the voltage
 * limit at any positive q current, the first spins stay slow instead */
#define TEST_AUTORUN_ERPM_MAX    30000U
/* filtered d or q current above this in the autorun build: SW over-current
 * fault. The bench runs at 3 to 4 A, 12 A on the filtered value (0.8 ms) is
 * a loss of control. It is no longer applied to the single samples: they
 * carry the ripple of the measurement pattern, 15 to 18 A at the peaks on
 * the 3 uH motor with 4 A of mean current (simulated, and 17.8 A between
 * two samples was read on the board). */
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
/* the CMP2 break is the only protection that acts without software: a 1503
 * burned on 2026-09-30 while it was off */
#if !HW_OC_BREAK_ENABLE
#error "HW_OC_BREAK_ENABLE must stay 1"
#endif

#endif /* FOC_CONFIG_H */
