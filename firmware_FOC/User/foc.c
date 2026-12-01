/* SPDX-License-Identifier: GPL-3.0-only OR LicenseRef-Cogless-Commercial
 * Copyright (c) 2026 Ronan Mingon */
/*
 * foc.c - sensorless single-shunt FOC, see foc.h.
 *
 * Timing in one PWM period (TIM1 centre-aligned, counting 0 -> ARR -> 0;
 * TIM2 is reset by TIM1 at the bottom and carries both ADC triggers):
 *
 *   bottom          c_lo        c_mid        c_hi      top
 *     |--- V7 -------|--- Vb -----|--- Va -----|-- V0 --|-- (mirror) --|
 *     UEV, ISR k     ^ +delay: B  ^ +delay: A, Vbus, NTC
 *                    (TIM2 CC1)   (TIM2 CC3)
 *
 * ISR k (at the bottom) reads the samples of period k-1, computes the
 * voltages of period k+1 and writes them to the preloaded compare
 * registers, which latch at the next update event. The sampled period's
 * phase order and applied voltage are kept in a two-entry ring.
 *
 * With PWM_PERIODS_PER_TICK 2 a control tick spans two PWM periods and the
 * update interrupt fires at both bottoms:
 *
 *   bottom k,0           bottom k,1            bottom k+1,0
 *     |--- first period ---|--- second period ---|
 *     control interrupt    short interrupt       control interrupt
 *
 * The control interrupt of tick k reads the samples of tick k-1, computes
 * the voltage of tick k+1 and stages two sets of compare values for it:
 * nominal - pattern for the first period, nominal + pattern and the two
 * ADC triggers for the second one, the only one sampled. The registers
 * are preloaded and latch at each bottom, so the sets are written at two
 * instants: the short interrupt (after bottom k,1) writes the first-period
 * set of tick k+1 with no trigger, the control interrupt of tick k+1
 * writes the second-period set as it enters. Which bottom starts a tick is
 * a software convention: after a lost update the two roles simply swap.
 *
 * Units: currents mA, voltages mV, flux Q14 per unit (16384 = rotor flux),
 * angles uint16 (65536 = one electrical turn), speeds in angle units per
 * tick with 16 fractional bits. No division in the interrupt path.
 */
#include "foc.h"
#include "foc_config.h"
#include "foc_math.h"
#include "debug.h"

#if FOC_ISR_IN_RAM
#define RAMFUNC __attribute__((section(".ramfunc")))   /* inside .data, see Ld/Link.ld */
#else
#define RAMFUNC
#endif

enum { PH_U = 0, PH_V = 1, PH_W = 2 };

/* ------------------------------------------------------- derived limits */
/* precharge: an OCREF pulse shorter than the dead time is swallowed by the
 * dead-time generator, so only the low sides conduct, yet OCxN sees an
 * edge every period */
#define PRECHARGE_CCR          (PWM_DEAD_TIME_TICKS / 4U + 1U)
#define TRIG_A_DEFAULT         (PWM_PERIOD_TICKS / 2U + TIM2_SKEW_TICKS)
#define TRIG_B_DEFAULT         (SHUNT_TRIG_DELAY_TICKS + TIM2_SKEW_TICKS)
#define I_MA_Q10               ((int32_t)(((uint32_t)BOARD_I_MA_PER_LSB_NUM * 1024U) / BOARD_I_MA_PER_LSB_DEN))
#define VBUS_MV_Q10            ((uint32_t)(((uint32_t)BOARD_VBUS_MV_NUM * 1024U) / BOARD_VBUS_MV_DEN))
#define W_HANDOFF              ERPM_TO_WQ16(START_HANDOFF_ERPM)
#if TEST_AUTORUN
#define W_MAX                  ERPM_TO_WQ16(TEST_AUTORUN_ERPM_MAX)
#else
#define W_MAX                  ERPM_TO_WQ16(ERPM_MAX)
#endif
#define W_MIN_RUN              ERPM_TO_WQ16(ERPM_MIN_RUN)
#define W_OL_MAX               ERPM_TO_WQ16(START_OL_MAX_ERPM)
#define ALIGN_SWEEP_TICKS      (MS_TO_TICKS(START_ALIGN_MS) / 3U)
#define ALIGN_SWEEP_STEP_Q16   (0x40000000UL / ALIGN_SWEEP_TICKS)
/* one foc_ramplog row every 2000 eRPM of forced speed */
#define RL_TICKS               ((uint16_t)((2000UL * CTRL_TICK_HZ) / START_ACCEL_ERPM_PER_S))
/* speed ceiling: q current per unit of (W_MAX - speed) >> 10, Q8; full
 * current a quarter of the range below the ceiling */
#define GOV_W_K_Q8             ((int32_t)(((int64_t)I_MAX_MA * 256) / (((int32_t)W_MAX >> 2) >> 10)))
/* software over-current: on each shunt sample, and on the filtered d/q
 * currents (the bench build is tighter on both) */
#if TEST_AUTORUN
#define I_TRIP_MA              TEST_AUTORUN_I_RAW_TRIP_MA
#define I_FILT_TRIP_MA         TEST_AUTORUN_I_TRIP_MA
#else
#define I_TRIP_MA              I_SW_FAULT_MA
#define I_FILT_TRIP_MA         I_SW_FAULT_MA
#endif
#define START_I_STEP_MA        ((((int32_t)START_I_MA * 1000L) / ((long)START_I_RAMP_MS * (long)CTRL_TICK_HZ)) + 1)
#define CAL_TICKS              128U                               /* 2 samples per tick -> 256 samples */
#define CAL_SHIFT              8U
#define I_CLAMP_MA             32000                              /* keeps the Clarke products inside 32 bits */
/* The shunt sample is the value held at the END of the ADC sampling window.
 * On the up-count that instant sits SHUNT_A_MAX_TICKS after the edge that
 * opens the vector, or in the middle of the vector when it is shorter than
 * twice that; the down-count sample is its mirror around the top. */
#define SHUNT_A_MAX_TICKS      ((int32_t)(SHUNT_TRIG_DELAY_TICKS + SHUNT_SAMPLE_TICKS))
/* highest opening edge of a sampled vector: above it the down-count
 * trigger would fall inside the injected sequence started on the up-count
 * (the ADC then delays it, and the sample lands outside the vector) */
#define SHUNT_UP_CCR_MAX       ((int32_t)PWM_PERIOD_TICKS - (int32_t)((ADC_INJ_SEQ_TICKS + 16U) / 2U) - SHUNT_A_MAX_TICKS)
#define SAMP_PH_NONE           3U

typedef struct
{
    uint8_t ph;         /* phase read by the two shunt samples of that period         */
    uint8_t neg;        /* 0: one high side conducts, shunt = +i(ph)                  */
                        /* 1: two high sides conduct, shunt = -i(ph)                  */
    uint8_t valid;      /* the sampled vector is at least SHUNT_MIN_WINDOW_TICKS wide */
    uint8_t bridge;     /* bridge was on during that period                           */
    int16_t va_mv;      /* alpha / beta voltage applied in that period, after the     */
    int16_t vb_mv;      /* window stretching and clamping (observer input)            */
} sample_desc_t;

typedef struct
{
    int32_t integ_q16;
} pi_t;

typedef struct
{
    volatile foc_state_t state;
    volatile foc_fault_t fault;
    volatile uint32_t fault_ms;

    /* time */
    volatile uint32_t tick;
    volatile uint32_t ms;
    uint16_t ms_acc;
    uint32_t state_ticks;
    uint8_t  reverse;

    /* commands from main */
    volatile int32_t  iq_target_ma;
    volatile uint16_t throttle;
    volatile uint16_t i_limit_pm;
    /* scaling from main (divisions live there) */
    volatile int32_t  k_tick_per_mv_q16;   /* PWM ticks per mV                */
    volatile int32_t  k_mv_per_tick_q12;   /* mV per PWM tick                 */

    /* measurements */
    int32_t  i_offset_lsb;
    uint32_t cal_sum_a;                    /* sample A alone, for the zero self-test */
    uint32_t cal_sum;
    volatile uint16_t cal_count;
    int32_t  i_ph[3];                      /* phase currents, mA              */
    int32_t  i_a_ma, i_b_ma;               /* last shunt samples, mA: up-count, down-count */
    uint8_t  samp_ph;                      /* phase of the last valid sample, SAMP_PH_NONE after a stop */
    int32_t  i_meas;                       /* that phase current, mA          */
    uint8_t  mod_ph;                       /* phase picked for the period computed last */
    int32_t  ia, ib;                       /* alpha / beta, mA                */
    int32_t  id, iq;                       /* d / q, mA                       */
    int32_t  id_prev, iq_prev;             /* previous tick, for the two-period mean */
    int32_t  id_filt_x16, iq_filt_x16;
    uint16_t vbus_raw;
    uint32_t vbus_filt_x16;
    volatile uint16_t vbus_mv;
    volatile uint16_t ntc_raw;
    uint8_t  cur_ok;                       /* this tick's currents are fresh  */

    /* observer */
    int32_t  psi_a, psi_b;                 /* stator flux, Q14 per unit       */
    volatile int32_t omega_q16;            /* angle units per tick, Q16       */
    uint32_t theta_acc;                    /* angle, 16 fractional bits       */
    uint16_t theta_hat;
    int16_t  flux_err_q14;

    /* open loop */
    uint32_t theta_ol_acc;
    int32_t  omega_ol_q16;
    uint16_t handoff_cnt;

    /* regulators */
    int32_t  id_ref, iq_ref;
    int32_t  iq_cap_ma;                    /* governor: speed / current fold-back */
    pi_t     pi_d, pi_q;
    int32_t  vd, vq;
    uint16_t theta_used;
    int16_t  pat[3];                       /* measurement pattern, negated every other tick */
    int16_t  nom_hold[3];                  /* nominal compare values of the even tick */
    sample_desc_t desc[2];
#if PWM_PERIODS_PER_TICK == 2U
    /* compare values staged by the control interrupt for the tick that
     * follows: st_o for its first PWM period (pattern taken back, no
     * sample), st_s and the two triggers for its second one (pattern added,
     * sampled) */
    uint16_t st_o[3], st_s[3];
    uint16_t st_ta, st_tb;
    uint8_t  half;                         /* 1: the next update is the middle of the tick */
    uint32_t isr_t0;                       /* SysTick count when the last control interrupt entered */
#endif

    /* protections */
    uint8_t  oc_count;
    uint8_t  sag_count;
    uint8_t  miss_run;
    uint16_t stall_ticks;
    uint16_t desync_ticks;
    uint16_t stop_ticks;
    uint16_t ovr_win;

    /* beep */
    uint16_t beep_half;
    uint16_t beep_cnt;
    uint32_t beep_left;
    uint8_t  beep_pol;

    /* diagnostics */
#if FOC_PROBE_ALIGN_MV
    int32_t  probe_sum_a, probe_sum_b;
    uint16_t probe_n;
    volatile int32_t probe_ia_avg, probe_ib_avg;   /* mA, last 1024 ticks */
    int32_t  probe_vd_q8;                          /* ramped probe voltage */
#endif
    int32_t  fault_vd_mv;      /* d voltage when the last fault was raised */
    /* kept after foc_clear_fault(): which fault came last, how many since
     * boot, the speed and q values it found */
    uint8_t  fault_last;
    uint16_t fault_n;
    int32_t  fault_omega_q16, fault_vq_mv, fault_iq_ma;
    /* last RUN tick with throttle applied: read these after the stop, do
     * not halt the core while the motor turns (the PWM would freeze) */
    int32_t  run_omega_q16, run_vd_mv, run_vq_mv, run_id_ma, run_iq_ma, run_iq_ref_ma;
    int32_t  vd_filt_x64, vq_filt_x64;     /* RAMP only, for foc_ramplog */
    int32_t  off_x256;                     /* shunt zero, tracked while the bridge is off */
    uint16_t off_ticks;                    /* periods since the bridge went off */
    uint16_t ovs_ticks;                    /* periods above the overspeed limit */
    uint16_t vbus_start_mv;                /* bus voltage when this run started */
    uint16_t rl_cnt;
    uint8_t  rl_row;
    /* same log as plain fields, readable in a watch of m without unfolding:
     * q voltage (mV) and observer speed (omega_q16 >> 12, x 1.1445 = eRPM)
     * at 2000, 4000, 6000 and 8000 eRPM of forced speed. A rotor that follows shows about 84, 168,
     * 251 and 335 mV with a 400 uWb motor. */
    int16_t  rl_vq_2k, rl_vq_4k, rl_vq_6k, rl_vq_8k;
    int16_t  rl_w_2k, rl_w_4k, rl_w_6k, rl_w_8k;
    /* mean phase currents (mA) and d voltage (mV) over the last 51 ms of
     * ALIGN: about +I, -I/2, -I/2 when the three phases conduct */
    int32_t  al_sum[3];
    int16_t  al_iu, al_iv, al_iw, al_vd;
    /* extremes of the q voltage while the vector is held still in ALIGN
     * (mV). A rotor at rest leaves them within a few tens of mV; a rotor
     * still turning sweeps its back-EMF through them (about 40 mV per
     * 1000 eRPM with a 400 uWb motor). */
    int16_t  al_vq_min, al_vq_max;
    /* shunt samples over the same 51 ms, mA, as read (before the sign of
     * the vector): up-count and down-count, even and odd periods, and what
     * each period read (bits 0-1 phase, bit 2 set = two high sides, -i).
     * (down - up) / 2 is the ripple the single sample used to sit on. */
    int32_t  al_ud[4];
    int16_t  al_up_e, al_dn_e, al_up_o, al_dn_o;
    uint8_t  al_ph_e, al_ph_o;
    int32_t  ud_max;                       /* largest |up - down| of this run, mA */
    uint32_t al_sweep_q16;                 /* angle still to give back in the ALIGN sweep */
    /* this RUN: ticks since the hand-off, highest observer speed, and the
     * picture at the last time the flux error left its band (dsy_n times) */
    uint32_t run_ticks;
    int32_t  run_omega_max_q16;
    uint16_t dsy_n;
    uint32_t dsy_run_ticks;
    int32_t  dsy_omega_q16, dsy_vd_mv, dsy_vq_mv, dsy_id_ma, dsy_iq_ma, dsy_iq_ref_ma;
    int32_t  fault_id_ma;      /* filtered d current at the last fault */
    uint16_t fault_vbus_mv;
    uint16_t isr_max;
    uint16_t overrun;
    uint16_t sample_miss;
    uint16_t sample_invalid;
    uint16_t phase_err;
    /* trigger diagnostics (debugger): STATR bits ever seen at the ISR entry
     * (0x02 EOC, 0x04 JEOC, 0x08 JSTRT, 0x10 STRT), ticks with both samples,
     * TIM2 count at the ISR entry (small if TIM2 is reset at the bottom) */
    uint32_t stat_seen;
    uint32_t sample_ok;
    uint16_t tim2_cnt_at_isr;
    uint16_t tim1_cnt_at_isr;
    uint8_t  fault_state;
    int32_t  fault_i_ma;
    volatile uint8_t loop_alive;
    /* zero monitor (debugger): the two shunt samples with the bridge off,
     * raw LSB. zm_a / zm_b: filtered up-count (injected) and regular sample,
     * x256. zm_dmin / zm_dmax: extremes of A - B over the last window of
     * 65536 ticks; the _hi pair only counts periods with the RC input (PA1)
     * high, 32767 / -32768 when there was none. zm_w*: window in progress. */
    int32_t  zm_a_x256, zm_b_x256;
    int16_t  zm_dmin, zm_dmax, zm_dmin_hi, zm_dmax_hi;
    int16_t  zm_wmin, zm_wmax, zm_wmin_hi, zm_wmax_hi;
    uint16_t zm_n;
    uint8_t  zm_pa1_prev;
} foc_t;

static foc_t m;

/* ADC self-test at init (debugger): software conversions, one channel at a
 * time, long sample time. [0] phase U divider (0 V at rest -> ~0),
 * [1] battery divider, [2] NTC, [3] PGA output (~2048 at zero current).
 * Three equal values mean the channel selection is not effective. */
volatile uint16_t adc_selftest[4];
/* Shunt zero at boot, bridge off: [0] regular group, [1] injected group,
 * raw LSB. Both read the same idle amplifier: they must
 * agree and sit near mid-scale. A difference means current in the shunt, or
 * a disturbed amplifier, with the bridge off: the board must not be driven. */
#define ZERO_TEST_DIFF_LSB   40      /* 1.6 A */
#define START_ZERO_DIFF_MA   1500
#define ZERO_TEST_RANGE_LSB  150     /* around BOARD_I_ZERO_EXPECTED */
volatile uint16_t foc_zero_selftest[2];

/* History of the last FOC_HIST_LEN driven periods, one row per period. It
 * stops when the bridge goes off, so after a fault it shows the lead-up.
 * Row: [0] shunt sample on the up-count, mA  [1] on the down-count, mA
 *      [2] flags: bits 0-1 phase read, 0x04 two high sides (shunt = -i),
 *          0x10 vector wide enough, 0x20 both conversions done, 0x40 odd
 *          period
 *      [3] id  [4] iq (mA, as computed one period earlier)
 *      [5] vd  [6] vq (mV, commanded one period earlier)   [7] tick
 * The newest row is (foc_hist_n - 1) % FOC_HIST_LEN.
 * gdb: x/256hd foc_hist prints one period per line. */
/* Log of the forced acceleration, one row every 2000 eRPM of forced speed
 * (0.1 s at 20 000 eRPM/s; same pace once the forced speed holds), cleared
 * at each start:
 *   [0] forced speed   [1] observer speed  (x 1.1445 = eRPM at 20 kHz)
 *   [2] vd  [3] vq (mV, averaged over about 3 ms)   [4] id  [5] iq (mA)
 * vq follows the forced speed while the rotor follows the field (back-EMF)
 * and stays near zero when it does not. */
#define FOC_RAMPLOG_LEN 8U
volatile int16_t foc_ramplog[FOC_RAMPLOG_LEN][6];
#define FOC_HIST_LEN 32U
volatile int16_t  foc_hist[FOC_HIST_LEN][8];
volatile uint16_t foc_hist_n;

#if FOC_TRACE_LEN > 0
typedef struct
{
    uint16_t theta_hat;
    uint16_t theta_used;
    int16_t  omega_x256;    /* omega_q16 >> 8 */
    int16_t  id, iq;        /* mA */
    int16_t  vd, vq;        /* mV */
    int16_t  flux_err;      /* Q14 */
} foc_trace_t;
volatile foc_trace_t foc_trace[FOC_TRACE_LEN];
volatile uint16_t    foc_trace_n;
#endif

/* ------------------------------------------------------------- helpers */
RAMFUNC static inline void outputs_enable(void)
{
    TIM1->BDTR |= TIM_MOE;
}

RAMFUNC static inline void outputs_disable(void)
{
    TIM1->BDTR &= (uint16_t)~TIM_MOE;
}

#if PWM_PERIODS_PER_TICK == 2U
/* compare value TIM2 never reaches (TIM1 resets it every PWM period): its
 * output stays low and the ADC sees no rising edge */
#define TRIG_NONE              0xFFFFU
/* SysTick counts HCLK / 8 (Delay_Init): timer ticks per SysTick count */
#define SYSTICK_TO_TIM_TICKS   8U
/* SysTick counts between two control interrupts above which one was lost */
#define ISR_GAP_MAX            ((3U * PWM_PERIODS_PER_TICK * 2U * PWM_PERIOD_TICKS) / (2U * SYSTICK_TO_TIM_TICKS))

/* o: first PWM period of the next tick, s: second (sampled) one */
RAMFUNC static inline void stage_regs(uint32_t ou, uint32_t ov, uint32_t ow,
                                      uint32_t su, uint32_t sv, uint32_t sw,
                                      uint32_t trig_a, uint32_t trig_b)
{
    m.st_o[0] = (uint16_t)ou;
    m.st_o[1] = (uint16_t)ov;
    m.st_o[2] = (uint16_t)ow;
    m.st_s[0] = (uint16_t)su;
    m.st_s[1] = (uint16_t)sv;
    m.st_s[2] = (uint16_t)sw;
    m.st_ta   = (uint16_t)trig_a;
    m.st_tb   = (uint16_t)trig_b;
}

RAMFUNC static inline void write_regs(uint32_t cu, uint32_t cv, uint32_t cw, uint32_t trig_a, uint32_t trig_b)
{
    stage_regs(cu, cv, cw, cu, cv, cw, trig_a, trig_b);
}
#else
RAMFUNC static inline void write_regs(uint32_t cu, uint32_t cv, uint32_t cw, uint32_t trig_a, uint32_t trig_b)
{
    TIM1->CH1CVR = cu;
    TIM1->CH2CVR = cv;
    TIM1->CH3CVR = cw;
    TIM2->CH3CVR = trig_a;     /* injected group: shunt on the up-count, Vbus, NTC */
    TIM2->CH1CVR = trig_b;     /* regular group: shunt on the down-count           */
}
#endif

RAMFUNC static inline int32_t raw_to_ma(uint16_t raw)
{
    int32_t d = (int32_t)raw - m.i_offset_lsb;
#if SHUNT_SIGN < 0
    d = -d;
#endif
    return (d * I_MA_Q10) >> 10;
}

RAMFUNC static void reset_regulators(void)
{
    m.pi_d.integ_q16 = 0;
    m.pi_q.integ_q16 = 0;
    m.id_ref = 0;
    m.iq_ref = 0;
    m.vd = 0;
    m.vq = 0;
    m.pat[0] = m.pat[1] = m.pat[2] = 0;
    m.desc[0].valid = 0;
    m.desc[1].valid = 0;
    m.desc[0].bridge = 0;
    m.desc[1].bridge = 0;
}

RAMFUNC static void enter_fault(foc_fault_t f)
{
    int32_t imax = foc_abs(m.i_ph[0]);
    if (foc_abs(m.i_ph[1]) > imax) imax = foc_abs(m.i_ph[1]);
    if (foc_abs(m.i_ph[2]) > imax) imax = foc_abs(m.i_ph[2]);

    outputs_disable();
    if (m.state != FOC_FAULT)
    {
        m.fault_state   = (uint8_t)m.state;
        m.fault_i_ma    = imax;
        m.fault_vd_mv   = m.vd;
        m.fault_id_ma   = m.id_filt_x16 >> I_FILTER_SHIFT;
        m.fault_vbus_mv = m.vbus_mv;
        m.fault_last    = (uint8_t)f;
        m.fault_n++;
        m.fault_omega_q16 = m.omega_q16;
        m.fault_vq_mv   = m.vq;
        m.fault_iq_ma   = m.iq_filt_x16 >> I_FILTER_SHIFT;
    }
    m.state    = FOC_FAULT;
    m.fault    = f;
    m.fault_ms = m.ms;
    reset_regulators();
}

RAMFUNC static void go_stopped(void)
{
    outputs_disable();
    m.state       = FOC_STOPPED;
    m.state_ticks = 0;
    m.beep_left   = 0;
    reset_regulators();
}

RAMFUNC static inline int32_t pi_step(pi_t *p, int32_t err, int32_t lim)
{
    int32_t out;

    err = foc_clamp(err, -32767, 32767);
    out = ((err * CC_KP_Q16) >> 16) + (p->integ_q16 >> 16);
    if (out > lim)
    {
        out = lim;
        if (err < 0) p->integ_q16 += err * CC_KI_Q16;   /* only unwind */
    }
    else if (out < -lim)
    {
        out = -lim;
        if (err > 0) p->integ_q16 += err * CC_KI_Q16;
    }
    else
    {
        p->integ_q16 += err * CC_KI_Q16;
    }
    p->integ_q16 = foc_clamp(p->integ_q16, -(lim << 16), lim << 16);
    return out;
}

/* ------------------------------------------------------------ observer
 * Ortega-style flux observer on the stator flux (psi_a, psi_b), the rotor
 * flux estimate is psi - L i. The radius is pulled to 1.0 pu each tick,
 * a quadrature PLL on (psi - L i) gives the angle and the speed. */
RAMFUNC static inline void observer_step(int32_t va_mv, int32_t vb_mv, int32_t ia_ma, int32_t ib_ma)
{
    int32_t ea  = va_mv - ((ia_ma * R_Q16) >> 16);
    int32_t eb  = vb_mv - ((ib_ma * R_Q16) >> 16);
    int32_t pca = foc_clamp(m.psi_a - ((ia_ma * K_LI_Q10) >> 10), -OBS_PSI_CLAMP_Q14, OBS_PSI_CLAMP_Q14);
    int32_t pcb = foc_clamp(m.psi_b - ((ib_ma * K_LI_Q10) >> 10), -OBS_PSI_CLAMP_Q14, OBS_PSI_CLAMP_Q14);
    int32_t e   = (OBS_ONE_SQ_Q28 - (pca * pca + pcb * pcb)) >> 14;    /* 1 - |psi_r|^2, Q14 */
    int32_t s, c, err;

    e = foc_clamp(e, -OBS_ONE_Q14, OBS_ONE_Q14);
    m.psi_a += ((ea * K_EMF_Q10) >> 10) + ((pca * e) >> (14 + OBS_GAIN_SHIFT));
    m.psi_b += ((eb * K_EMF_Q10) >> 10) + ((pcb * e) >> (14 + OBS_GAIN_SHIFT));
    m.psi_a = foc_clamp(m.psi_a, -OBS_PSI_CLAMP_Q14, OBS_PSI_CLAMP_Q14);
    m.psi_b = foc_clamp(m.psi_b, -OBS_PSI_CLAMP_Q14, OBS_PSI_CLAMP_Q14);
    m.flux_err_q14 = (int16_t)e;

    /* PLL: err = sin(theta - theta_hat) * |psi_r|, Q14 */
    s   = foc_sin(m.theta_hat);
    c   = foc_cos(m.theta_hat);
    err = (pcb * c - pca * s) >> 15;
    m.omega_q16 += (err * PLL_KI_Q20) >> 4;
    m.theta_acc += (uint32_t)(m.omega_q16 + err * PLL_KP_Q16);
    m.theta_hat  = (uint16_t)(m.theta_acc >> 16);
}

RAMFUNC static inline void observer_reset(uint16_t theta)
{
    m.psi_a       = (foc_cos(theta) * OBS_ONE_Q14) >> 15;
    m.psi_b       = (foc_sin(theta) * OBS_ONE_Q14) >> 15;
    m.theta_acc   = (uint32_t)theta << 16;
    m.theta_hat   = theta;
    m.omega_q16   = 0;
    m.flux_err_q14 = 0;
}

/* ---------------------------------------------------------- modulation
 * vd/vq (mV) -> three compare values + the two sampling triggers.
 * Fills the descriptor of the period these registers will drive.
 *
 * Sampling. One vector per period is read, on the up-count and at the
 * mirrored instant on the down-count (see foc_config.h): Va = [c_mid, c_hi]
 * gives +i of the phase with the longest pulse, Vb = [c_lo, c_mid] gives -i
 * of the one with the shortest. The vector is chosen so that consecutive
 * periods read different phases.
 *
 * Windows. On the up-count, Vb = [c_lo, c_mid] and Va = [c_mid,
 * c_hi] are both kept at least SHUNT_MIN_WINDOW_TICKS (W) wide. When they are
 * not, a measurement pattern p is added to the nominal compare values:
 * on an even tick p is computed from the nominal order (lo pushed down by
 * W + d1, hi pushed up by W + d2, only for the short windows), on the odd
 * tick the same pattern is applied negated. Every phase therefore gets
 * +s then -s: the average voltage of each phase over two periods is
 * exactly the nominal one, whatever the order of the phases. In the even
 * period the windows are W + 2 d, in the odd one the two pushed phases
 * swap sides around the middle one and the windows are W. The odd period
 * reuses the nominal values of the even one, so this geometry is exact.
 * SHUNT_PATTERN_MINIMAL pushes by W - d instead of W + d: the even period
 * gets exactly W, the odd one is not measurable (currents held, sampling
 * at half the PWM rate while a pattern runs). The pattern then fades out
 * as the windows open instead of jumping from 2 W to nothing, and its
 * amplitude over an electrical turn drops to about a third once the motor
 * turns; at standstill both schemes push by W.
 * (A per-phase "pay back next period" scheme was tried first: with three
 * nearly equal voltages the pushed phases swap roles every period and the
 * DC voltage is lost; the controller then sees nothing below ~1 V.)
 *
 * Two PWM periods per tick. The pattern is computed on every tick, added
 * in the second (sampled) period and taken back in the first one, around
 * the same nominal values: each phase keeps its nominal mean over the
 * tick, every tick is sampled, and the pattern rings at the control rate.
 * The shunt samples sit in the middle of the second period, where the
 * current excursion of the pattern equals its mean over the tick. */
RAMFUNC static void modulate(uint16_t theta, sample_desc_t *d)
{
    int32_t s = foc_sin(theta), c = foc_cos(theta);
    int32_t va = (m.vd * c - m.vq * s) >> 15;
    int32_t vb = (m.vd * s + m.vq * c) >> 15;
    int32_t vb3 = (vb * FOC_SQRT3_Q14) >> 14;
    int32_t v[3], nom[3], cc[3];
#if PWM_PERIODS_PER_TICK == 2U
    int32_t cq[3];              /* compare values of the period that is not sampled */
#endif
    int32_t vmax, vmin, off, k;
    uint8_t lo, mid, hi, t;
    int32_t d1, d2;
    uint8_t valid = 1;

    v[PH_U] = va;
    v[PH_V] = (-va + vb3) >> 1;
    v[PH_W] = (-va - vb3) >> 1;

    /* min/max injection: centres the three voltages in the bus */
    vmax = v[0]; vmin = v[0];
    if (v[1] > vmax) vmax = v[1];
    if (v[2] > vmax) vmax = v[2];
    if (v[1] < vmin) vmin = v[1];
    if (v[2] < vmin) vmin = v[2];
    off = -((vmax + vmin) >> 1);

    k = m.k_tick_per_mv_q16;
    for (t = 0; t < 3; t++)
    {
        nom[t] = (int32_t)(PWM_PERIOD_TICKS / 2U) + (((v[t] + off) * k) >> 16);
        nom[t] = foc_clamp(nom[t], (int32_t)PWM_CCR_MIN, (int32_t)PWM_CCR_MAX);
    }

#if PWM_PERIODS_PER_TICK == 2U
    /* pattern of this tick, from the nominal order: just enough to open
     * both windows to W in the sampled period */
    lo = 0; mid = 1; hi = 2;
    if (nom[lo] > nom[mid]) { t = lo; lo = mid; mid = t; }
    if (nom[mid] > nom[hi]) { t = mid; mid = hi; hi = t; }
    if (nom[lo] > nom[mid]) { t = lo; lo = mid; mid = t; }
    d1 = nom[mid] - nom[lo];
    d2 = nom[hi] - nom[mid];
    m.pat[0] = m.pat[1] = m.pat[2] = 0;
    if (d1 < (int32_t)SHUNT_MIN_WINDOW_TICKS)
    {
        m.pat[lo] = (int16_t)-((int32_t)SHUNT_MIN_WINDOW_TICKS - d1);
    }
    if (d2 < (int32_t)SHUNT_MIN_WINDOW_TICKS)
    {
        m.pat[hi] = (int16_t)((int32_t)SHUNT_MIN_WINDOW_TICKS - d2);
    }
#else
    if ((m.tick & 1U) == 0U)
    {
        /* even tick: new measurement pattern from the nominal order */
        lo = 0; mid = 1; hi = 2;
        if (nom[lo] > nom[mid]) { t = lo; lo = mid; mid = t; }
        if (nom[mid] > nom[hi]) { t = mid; mid = hi; hi = t; }
        if (nom[lo] > nom[mid]) { t = lo; lo = mid; mid = t; }
        d1 = nom[mid] - nom[lo];
        d2 = nom[hi] - nom[mid];
        m.pat[0] = m.pat[1] = m.pat[2] = 0;
#if SHUNT_PATTERN_MINIMAL
        /* just enough to open both windows to W on this period; the odd
         * period pays it back and is usually not measurable */
        if (d1 < (int32_t)SHUNT_MIN_WINDOW_TICKS)
        {
            m.pat[lo] = (int16_t)-((int32_t)SHUNT_MIN_WINDOW_TICKS - d1);
        }
        if (d2 < (int32_t)SHUNT_MIN_WINDOW_TICKS)
        {
            m.pat[hi] = (int16_t)((int32_t)SHUNT_MIN_WINDOW_TICKS - d2);
        }
#else
        if (d1 < (int32_t)SHUNT_MIN_WINDOW_TICKS)
        {
            m.pat[lo] = (int16_t)-((int32_t)SHUNT_MIN_WINDOW_TICKS + d1);
        }
        if (d2 < (int32_t)SHUNT_MIN_WINDOW_TICKS)
        {
            m.pat[hi] = (int16_t)((int32_t)SHUNT_MIN_WINDOW_TICKS + d2);
        }
#endif
        m.nom_hold[0] = (int16_t)nom[0];
        m.nom_hold[1] = (int16_t)nom[1];
        m.nom_hold[2] = (int16_t)nom[2];
    }
    else
    {
        /* odd tick: same pattern negated, zero mean over the pair. The
         * pattern is only the mirror of the even one around the SAME nominal
         * values: with fresh ones (rotation, or the PI answering the pattern
         * ripple) the windows of the odd period shrink by the drift and the
         * period is lost. So while a pattern runs the voltage is updated
         * every other period. The minimal pattern does not sample the odd
         * period: it keeps the fresh values. */
#if !SHUNT_PATTERN_MINIMAL
        if (m.pat[0] | m.pat[1] | m.pat[2])
        {
            nom[0] = m.nom_hold[0];
            nom[1] = m.nom_hold[1];
            nom[2] = m.nom_hold[2];
        }
#endif
        m.pat[0] = (int16_t)-m.pat[0];
        m.pat[1] = (int16_t)-m.pat[1];
        m.pat[2] = (int16_t)-m.pat[2];
    }
#endif

    for (t = 0; t < 3; t++)
    {
        cc[t] = nom[t] + m.pat[t];
        if (cc[t] < (int32_t)PWM_CCR_MIN || cc[t] > (int32_t)PWM_CCR_MAX)
        {
            cc[t] = foc_clamp(cc[t], (int32_t)PWM_CCR_MIN, (int32_t)PWM_CCR_MAX);
            valid = 0;                           /* pattern clipped: windows and mean both off */
        }
#if PWM_PERIODS_PER_TICK == 2U
        /* the other period gives the pattern back; clipped, only the mean
         * voltage is off, and the observer is told (see below) */
        cq[t] = foc_clamp(nom[t] - m.pat[t], (int32_t)PWM_CCR_MIN, (int32_t)PWM_CCR_MAX);
#endif
    }

    /* actual order decides which phase each sample belongs to */
    lo = 0; mid = 1; hi = 2;
    if (cc[lo] > cc[mid]) { t = lo; lo = mid; mid = t; }
    if (cc[mid] > cc[hi]) { t = mid; mid = hi; hi = t; }
    if (cc[lo] > cc[mid]) { t = lo; lo = mid; mid = t; }
    d1 = cc[mid] - cc[lo];
    d2 = cc[hi] - cc[mid];
    {
        /* which vector to read: one that is wide enough, and whose phase is
         * not the one read in the previous period when there is a choice */
        uint8_t ok_a  = (uint8_t)(d2 >= (int32_t)SHUNT_MIN_WINDOW_TICKS - 2 && cc[mid] <= SHUNT_UP_CCR_MAX);
        uint8_t ok_b  = (uint8_t)(d1 >= (int32_t)SHUNT_MIN_WINDOW_TICKS - 2 && cc[lo]  <= SHUNT_UP_CCR_MAX);
        uint8_t use_a = (uint8_t)(ok_a && (!ok_b || hi != m.mod_ph));
        int32_t cx    = use_a ? cc[mid] : cc[lo];        /* edge that opens the vector on the up-count */
        int32_t a     = (use_a ? d2 : d1) >> 1;          /* sampling instant after that edge           */

        if (!ok_a && !ok_b)
        {
            valid = 0;                           /* no vector wide enough this period */
            a     = (int32_t)SHUNT_MIN_WINDOW_TICKS / 2;
        }
        if (a > SHUNT_A_MAX_TICKS) a = SHUNT_A_MAX_TICKS;
        d->ph    = use_a ? hi : lo;
        d->neg   = use_a ? 0U : 1U;
        if (valid) m.mod_ph = d->ph;             /* last phase really read */

        /* both triggers open a sampling window that ENDS at the wanted
         * instant: cx + a on the up-count, its mirror around the top on the
         * down-count */
#if PWM_PERIODS_PER_TICK == 2U
        stage_regs((uint32_t)cq[PH_U], (uint32_t)cq[PH_V], (uint32_t)cq[PH_W],
                   (uint32_t)cc[PH_U], (uint32_t)cc[PH_V], (uint32_t)cc[PH_W],
                   (uint32_t)(cx + a - (int32_t)SHUNT_SAMPLE_TICKS + TIM2_SKEW_TICKS),
                   (uint32_t)(2 * (int32_t)PWM_PERIOD_TICKS - cx - a - (int32_t)SHUNT_SAMPLE_TICKS
                              + TIM2_SKEW_TICKS + SHUNT_DOWN_SKEW_TICKS));
#else
        write_regs((uint32_t)cc[PH_U], (uint32_t)cc[PH_V], (uint32_t)cc[PH_W],
                   (uint32_t)(cx + a - (int32_t)SHUNT_SAMPLE_TICKS + TIM2_SKEW_TICKS),
                   (uint32_t)(2 * (int32_t)PWM_PERIOD_TICKS - cx - a - (int32_t)SHUNT_SAMPLE_TICKS
                              + TIM2_SKEW_TICKS + SHUNT_DOWN_SKEW_TICKS));
#endif
    }

    /* voltage really applied (observer input): Clarke of the compare values */
    {
#if PWM_PERIODS_PER_TICK == 2U
        /* mean of the two periods of the tick (sums: one more bit to drop) */
        int32_t su = cc[PH_U] + cq[PH_U], sv = cc[PH_V] + cq[PH_V], sw = cc[PH_W] + cq[PH_W];
        int32_t ta = ((2 * su - sv - sw) * 21845) >> 17;                      /* / 3      */
        int32_t tb = ((sv - sw) * 37837) >> 17;                               /* / sqrt 3 */
#else
        int32_t ta = ((2 * cc[PH_U] - cc[PH_V] - cc[PH_W]) * 21845) >> 16;    /* / 3      */
        int32_t tb = ((cc[PH_V] - cc[PH_W]) * 37837) >> 16;                   /* / sqrt 3 */
#endif
        int32_t kv = m.k_mv_per_tick_q12;
        d->va_mv = (int16_t)foc_clamp((ta * kv) >> 12, -32767, 32767);
        d->vb_mv = (int16_t)foc_clamp((tb * kv) >> 12, -32767, 32767);
    }
    d->valid  = valid;
    d->bridge = 1;
    if (!valid) m.sample_invalid++;
}

/* ------------------------------------------------------ control tick */
RAMFUNC static void control(uint16_t raw_a, uint16_t raw_b, uint8_t both_ok)
{
    sample_desc_t *d = &m.desc[m.tick & 1U];
    uint8_t  bridge_on;
    uint16_t theta = 0;
    int32_t  adv_i = 0;      /* angle travelled between the shunt samples and the period being computed */
    int32_t  vlim, vbus;

    /* ---- measurements of the period that just ended ---- */
    vbus = (int32_t)(((uint32_t)m.vbus_raw * VBUS_MV_Q10) >> 10);
    m.vbus_filt_x16 += (uint32_t)vbus - (m.vbus_filt_x16 >> VBUS_FILTER_SHIFT);
    m.vbus_mv = (uint16_t)(m.vbus_filt_x16 >> VBUS_FILTER_SHIFT);

    m.cur_ok = 0;
    if (d->bridge)
    {
        m.off_ticks = 0;
        {
            volatile int16_t *h = foc_hist[foc_hist_n % FOC_HIST_LEN];
            h[0] = (int16_t)foc_clamp(raw_to_ma(raw_a), -32767, 32767);
            h[1] = (int16_t)foc_clamp(raw_to_ma(raw_b), -32767, 32767);
            h[2] = (int16_t)(d->ph | (d->neg << 2) | (d->valid ? 0x10 : 0)
                             | (both_ok ? 0x20 : 0) | ((m.tick & 1U) ? 0x40 : 0));
            h[3] = (int16_t)foc_clamp(m.id, -32767, 32767);
            h[4] = (int16_t)foc_clamp(m.iq, -32767, 32767);
            h[5] = (int16_t)foc_clamp(m.vd, -32767, 32767);
            h[6] = (int16_t)foc_clamp(m.vq, -32767, 32767);
            h[7] = (int16_t)m.tick;
            foc_hist_n++;
        }
        if (both_ok && d->valid)
        {
            /* same vector read on the up-count (injected group) and on the
             * down-count (regular group): their mean is the current at the
             * top of the period, free of the PWM ripple */
            int32_t ia_ma = raw_to_ma(raw_a);
            int32_t ib_ma = raw_to_ma(raw_b);
            int32_t i     = (ia_ma + ib_ma) >> 1;
            int32_t ud    = foc_abs(ia_ma - ib_ma);

            if (d->neg) i = -i;
            m.i_a_ma = ia_ma;
            m.i_b_ma = ib_ma;
            if (ud > m.ud_max) m.ud_max = ud;
            m.i_ph[d->ph] = i;
            m.i_meas      = foc_clamp(i, -I_CLAMP_MA, I_CLAMP_MA);
            if (m.samp_ph != SAMP_PH_NONE && m.samp_ph != d->ph)
            {
                /* the other measured phase is one period old, the third one
                 * is the negated sum */
                m.i_ph[3U - d->ph - m.samp_ph] = -(i + m.i_ph[m.samp_ph]);
            }
            m.samp_ph  = d->ph;
            m.miss_run = 0;
            m.cur_ok   = 1;
            if (m.state == FOC_ALIGN)
            {
                uint8_t k = (uint8_t)((m.tick & 1U) << 1);
                uint8_t f = (uint8_t)(d->ph | (d->neg << 2));

                m.al_ud[k]      += ia_ma;
                m.al_ud[k + 1U] += ib_ma;
                if (k) m.al_ph_o = f; else m.al_ph_e = f;
            }

            /* One phase is read per period: a phase that is too high shows
             * every other period at worst. The count therefore goes up by 2
             * on a high sample and down by 1 on a normal one, instead of
             * being cleared: I_SW_FAULT_SAMPLES high samples in a row trip
             * as before, one phase high out of two trips a few periods
             * later. */
            if (foc_abs(ia_ma) > I_TRIP_MA || foc_abs(ib_ma) > I_TRIP_MA)
            {
                m.oc_count = (uint8_t)(m.oc_count + 2U);
                if (m.oc_count >= 2U * I_SW_FAULT_SAMPLES)
                {
                    enter_fault(FOC_FAULT_SW_OVERCURRENT);
                }
            }
            else if (m.oc_count)
            {
                m.oc_count--;
            }
        }
        else if (!both_ok)
        {
            m.sample_miss++;
            if (++m.miss_run > SAMPLE_MISS_MAX && m.state != FOC_PRECHARGE)
            {
                enter_fault(FOC_FAULT_SAMPLE);
            }
        }
        /* bus sag while driving */
        if (vbus < VBUS_SAG_FAULT_MV)
        {
            if (++m.sag_count >= VBUS_SAG_SAMPLES) enter_fault(FOC_FAULT_UNDERVOLTAGE);
        }
        else
        {
            m.sag_count = 0;
        }
    }
    else
    {
        m.i_ph[0] = m.i_ph[1] = m.i_ph[2] = 0;
        m.samp_ph = SAMP_PH_NONE;
        m.i_a_ma  = raw_to_ma(raw_a);
        m.i_b_ma  = raw_to_ma(raw_b);
        m.sag_count = 0;
        if (m.cal_count)
        {
            m.cal_sum += raw_a + raw_b;
            m.cal_sum_a += raw_a;
            m.cal_count--;
            if (m.cal_count == 0)
            {
                m.i_offset_lsb = (int32_t)(m.cal_sum >> CAL_SHIFT);
                m.off_x256     = m.i_offset_lsb << 8;
                m.off_ticks    = 0;
            }
        }
        else if (m.state == FOC_STOPPED || m.state == FOC_FAULT)
        {
            /* The zero of the PGA moves with temperature (seen 2026-11-13:
             * 0.5 A between the boot calibration and the end of a run). With
             * the bridge off the shunt carries nothing, so the zero is
             * followed here, 100 ms after the last driven period, and each
             * start uses a fresh value. */
            if (m.off_ticks < MS_TO_TICKS(100U))
            {
                m.off_ticks++;
            }
            else
            {
                int32_t z = (int32_t)((raw_a + raw_b) >> 1);

                if (both_ok)
                {
                    /* zero monitor, see foc_t */
                    int32_t dz = (int32_t)raw_a - (int32_t)raw_b;
                    uint8_t hi = (uint8_t)((BOARD_RC_PORT->INDR & BOARD_RC_PIN) != 0U);

                    m.zm_a_x256 += (int32_t)raw_a - (m.zm_a_x256 >> 8);
                    m.zm_b_x256 += (int32_t)raw_b - (m.zm_b_x256 >> 8);
                    if (dz < m.zm_wmin) m.zm_wmin = (int16_t)dz;
                    if (dz > m.zm_wmax) m.zm_wmax = (int16_t)dz;
                    if (hi && m.zm_pa1_prev)
                    {
                        if (dz < m.zm_wmin_hi) m.zm_wmin_hi = (int16_t)dz;
                        if (dz > m.zm_wmax_hi) m.zm_wmax_hi = (int16_t)dz;
                    }
                    m.zm_pa1_prev = hi;
                    if (++m.zm_n == 0U)
                    {
                        m.zm_dmin    = m.zm_wmin;    m.zm_dmax    = m.zm_wmax;
                        m.zm_dmin_hi = m.zm_wmin_hi; m.zm_dmax_hi = m.zm_wmax_hi;
                        m.zm_wmin = m.zm_wmin_hi = 32767;
                        m.zm_wmax = m.zm_wmax_hi = -32768;
                    }
                }
                /* only when both samples agree: with the bridge off they
                 * read the same idle amplifier */
                if (foc_abs(z - BOARD_I_ZERO_EXPECTED) < ZERO_TEST_RANGE_LSB
                    && foc_abs((int32_t)raw_a - (int32_t)raw_b) < ZERO_TEST_DIFF_LSB)
                {
                    m.off_x256    += z - (m.off_x256 >> 8);
                    m.i_offset_lsb = m.off_x256 >> 8;
                }
            }
        }
    }

    /* Clarke (amplitude invariant) */
    {
        int32_t iu = foc_clamp(m.i_ph[PH_U], -I_CLAMP_MA, I_CLAMP_MA);
        int32_t iv = foc_clamp(m.i_ph[PH_V], -I_CLAMP_MA, I_CLAMP_MA);
        m.ia = iu;
        m.ib = ((iu + 2 * iv) * FOC_INV_SQRT3_Q15) >> 15;
    }

    /* observer on the sampled period (voltage and current of the same
     * period). It runs on every driven period: when the samples of a period
     * are unusable the currents of the previous one stand in. Skipping it
     * instead stalls the PLL angle for a period, and the speed estimate
     * grows by the ratio of skipped periods (seen 2026-11-13: twice the
     * forced speed with every other period invalid, no hand-off). */
    if (d->bridge && (m.state == FOC_ALIGN || m.state == FOC_RAMP || m.state == FOC_RUN))
    {
        observer_step(d->va_mv, d->vb_mv, m.ia, m.ib);
    }

    /* ---- state machine: angle and current references for period k+1 ---- */
    bridge_on = 1;
    switch (m.state)
    {
    case FOC_PRECHARGE:
        if (m.state_ticks == 0)
        {
            outputs_enable();
        }
        write_regs(PRECHARGE_CCR, PRECHARGE_CCR, PRECHARGE_CCR, TRIG_A_DEFAULT, TRIG_B_DEFAULT);
        d->bridge = 0;                          /* no window to sample */
        d->valid  = 0;
        if (++m.state_ticks >= MS_TO_TICKS(PRECHARGE_MS))
        {
            m.state         = m.beep_left ? FOC_BEEP : FOC_ALIGN;
            m.state_ticks   = 0;
            m.theta_ol_acc  = 0;
            m.omega_ol_q16  = 0;
            m.handoff_cnt   = 0;
            m.iq_cap_ma     = I_MAX_MA;
            m.vbus_start_mv = m.vbus_mv;
            m.ovs_ticks     = 0;
            m.al_sweep_q16  = 0x40000000UL;
            m.ud_max        = 0;
            m.mod_ph        = SAMP_PH_NONE;
            m.pat[0] = m.pat[1] = m.pat[2] = 0;
            m.id            = 0;                /* d/q estimate: built up from the first samples */
            m.iq            = 0;
            m.id_filt_x16   = 0;                /* else the filtered trip would see the last run */
            m.iq_filt_x16   = 0;
            m.id_prev       = 0;
            m.iq_prev       = 0;
#if FOC_PROBE_ALIGN_MV
            m.probe_vd_q8   = 0;
#endif
            reset_regulators();
            observer_reset(0);
        }
        return;

    case FOC_ALIGN:
        if (m.throttle == 0U)
        {
            go_stopped();                       /* throttle released during the start: coast */
            bridge_on = 0;
            break;
        }
        theta    = (uint16_t)(m.theta_ol_acc >> 16);
#if !FOC_PROBE_ALIGN_MV
        /* A rotor resting half a turn (electrical) away from the alignment
         * angle feels no torque and may stay there. The vector therefore
         * starts a quarter turn ahead and comes back to its angle over the
         * first third of ALIGN: wherever the rotor is, it gets pulled. */
        if (m.state_ticks < ALIGN_SWEEP_TICKS)
        {
            /* counted down, not divided: the core has no divider and the
             * helper would run from flash inside the interrupt */
            theta = (uint16_t)(theta + (m.al_sweep_q16 >> 16));
            m.al_sweep_q16 -= ALIGN_SWEEP_STEP_Q16;
        }
#endif
        m.iq_ref = 0;
        if (m.id_ref < START_I_MA) m.id_ref += START_I_STEP_MA;
#if FOC_PROBE_ALIGN_MV
        if (m.cur_ok)
        {
            m.probe_sum_a += m.i_a_ma;
            m.probe_sum_b += m.i_b_ma;
            if (++m.probe_n >= 1024U)
            {
                m.probe_ia_avg = m.probe_sum_a >> 10;
                m.probe_ib_avg = m.probe_sum_b >> 10;
                m.probe_sum_a  = 0;
                m.probe_sum_b  = 0;
                m.probe_n      = 0;
            }
        }
        m.state_ticks++;                        /* probe: stay here */
        if (0)
#else
        if (m.state_ticks + 1024U == MS_TO_TICKS(START_ALIGN_MS))
        {
            m.al_sum[0] = m.al_sum[1] = m.al_sum[2] = 0;
            m.al_ud[0] = m.al_ud[1] = m.al_ud[2] = m.al_ud[3] = 0;
        }
        if (m.state_ticks == ALIGN_SWEEP_TICKS)
        {
            m.al_vq_min = 32767;
            m.al_vq_max = -32767;
        }
        else if (m.state_ticks > ALIGN_SWEEP_TICKS)
        {
            int16_t vqf = (int16_t)(m.vq_filt_x64 >> 6);
            if (vqf < m.al_vq_min) m.al_vq_min = vqf;
            if (vqf > m.al_vq_max) m.al_vq_max = vqf;
        }
        m.vq_filt_x64 += m.vq - (m.vq_filt_x64 >> 6);
        m.al_sum[0] += m.i_ph[0];
        m.al_sum[1] += m.i_ph[1];
        m.al_sum[2] += m.i_ph[2];
        if (++m.state_ticks >= MS_TO_TICKS(START_ALIGN_MS))
#endif
        {
            m.state       = FOC_RAMP;
            m.state_ticks = 0;
            m.id_ref      = START_I_MA;
            m.vd_filt_x64 = 0;
            m.vq_filt_x64 = 0;
            m.rl_cnt      = 0;
            m.rl_row      = 0;
            m.rl_vq_2k = m.rl_vq_4k = m.rl_vq_6k = m.rl_vq_8k = 0;
            m.rl_w_2k  = m.rl_w_4k  = m.rl_w_6k  = m.rl_w_8k  = 0;
            m.al_iu = (int16_t)(m.al_sum[0] >> 10);
            m.al_iv = (int16_t)(m.al_sum[1] >> 10);
            m.al_iw = (int16_t)(m.al_sum[2] >> 10);
            m.al_vd = (int16_t)m.vd;
            m.al_up_e = (int16_t)(m.al_ud[0] >> 9);
            m.al_dn_e = (int16_t)(m.al_ud[1] >> 9);
            m.al_up_o = (int16_t)(m.al_ud[2] >> 9);
            m.al_dn_o = (int16_t)(m.al_ud[3] >> 9);
            {
                uint8_t r, c;
                for (r = 0; r < FOC_RAMPLOG_LEN; r++)
                    for (c = 0; c < 6U; c++) foc_ramplog[r][c] = 0;
            }
        }
        break;

    case FOC_RAMP:
    {
        int32_t w_ol_abs, diff;

        if (m.throttle == 0U)
        {
            go_stopped();                       /* throttle released during the start: coast */
            bridge_on = 0;
            break;
        }
        if (foc_abs(m.omega_ol_q16) < W_OL_MAX)
        {
            m.omega_ol_q16 += m.reverse ? -START_ACCEL_WQ16_PER_TICK : START_ACCEL_WQ16_PER_TICK;
        }
        m.theta_ol_acc += (uint32_t)m.omega_ol_q16;
        theta    = (uint16_t)(m.theta_ol_acc >> 16);
        adv_i    = ((m.omega_ol_q16 >> 4) * FOC_ANGLE_ADV_I_Q2) >> 14;
        m.id_ref = START_I_MA;
        m.iq_ref = 0;

        m.vd_filt_x64 += m.vd - (m.vd_filt_x64 >> 6);
        m.vq_filt_x64 += m.vq - (m.vq_filt_x64 >> 6);
        if (++m.rl_cnt >= RL_TICKS)             /* no division in the interrupt */
        {
            m.rl_cnt = 0;
            if (m.rl_row < FOC_RAMPLOG_LEN)
            {
                volatile int16_t *r = foc_ramplog[m.rl_row];
                int16_t vqf = (int16_t)(m.vq_filt_x64 >> 6);
                int16_t wf  = (int16_t)foc_clamp(m.omega_q16 >> 12, -32767, 32767);

                switch (m.rl_row)
                {
                case 0:  m.rl_vq_2k = vqf; m.rl_w_2k = wf; break;
                case 1:  m.rl_vq_4k = vqf; m.rl_w_4k = wf; break;
                case 2:  m.rl_vq_6k = vqf; m.rl_w_6k = wf; break;
                case 3:  m.rl_vq_8k = vqf; m.rl_w_8k = wf; break;
                default: break;
                }
                m.rl_row++;
                r[0] = (int16_t)foc_clamp(m.omega_ol_q16 >> 12, -32767, 32767);
                r[1] = wf;
                r[2] = (int16_t)(m.vd_filt_x64 >> 6);
                r[3] = (int16_t)(m.vq_filt_x64 >> 6);
                r[4] = (int16_t)(m.id_filt_x16 >> I_FILTER_SHIFT);
                r[5] = (int16_t)(m.iq_filt_x16 >> I_FILTER_SHIFT);
            }
        }

        w_ol_abs = foc_abs(m.omega_ol_q16);
        diff     = foc_abs(m.omega_q16 - m.omega_ol_q16);
        if (w_ol_abs >= W_HANDOFF && diff < (w_ol_abs >> START_HANDOFF_TOL_SHIFT))
        {
            if (++m.handoff_cnt >= MS_TO_TICKS(START_HANDOFF_MS))
            {
                /* the rotor follows the forced vector: hand over to the observer */
                m.state         = FOC_RUN;
                m.state_ticks   = 0;
                m.stall_ticks   = 0;
                m.desync_ticks  = 0;
                m.stop_ticks    = 0;
                m.run_ticks     = 0;
                m.run_omega_max_q16 = 0;
                m.dsy_n         = 0;
                m.id_ref        = 0;
                m.iq_ref        = m.reverse ? -START_I_MA : START_I_MA;
                /* the voltage was on the forced d axis, close to the real q axis */
                m.pi_q.integ_q16 = m.reverse ? -m.pi_d.integ_q16 : m.pi_d.integ_q16;
                m.pi_d.integ_q16 = 0;
                theta = m.theta_hat;
                adv_i = 0;
            }
        }
        else
        {
            m.handoff_cnt = 0;
        }
        if (++m.state_ticks > MS_TO_TICKS(START_TIMEOUT_MS))
        {
            enter_fault(FOC_FAULT_STALL);
            return;
        }
        break;
    }

    case FOC_RUN:
    {
        int32_t spd = foc_abs(m.omega_q16);
        int32_t target, imax, wcap;
        int32_t adv = ((m.omega_q16 >> 4) * FOC_ANGLE_ADV_Q2) >> 14;

        theta    = (uint16_t)(m.theta_hat + adv);
        adv_i    = ((m.omega_q16 >> 4) * FOC_ANGLE_ADV_I_Q2) >> 14;
        m.id_ref = 0;

        /* governor, phase-current fold-back: slow, down to zero */
        imax = foc_abs(m.i_ph[0]);
        if (foc_abs(m.i_ph[1]) > imax) imax = foc_abs(m.i_ph[1]);
        if (foc_abs(m.i_ph[2]) > imax) imax = foc_abs(m.i_ph[2]);
        if (imax > I_FOLD_MA)
        {
            m.iq_cap_ma -= GOV_STEP_MA;
            if (m.iq_cap_ma < 0) m.iq_cap_ma = 0;
        }
        else if (m.iq_cap_ma < I_MAX_MA)
        {
            m.iq_cap_ma += GOV_STEP_MA;
        }
        /* governor, speed ceiling: the allowed q current falls linearly over
         * the last quarter of the speed range, is zero at W_MAX and goes
         * negative above it. It acts on the reference at once: the former
         * integrating cap needed 40 ms to come down from I_MAX_MA and an
         * unloaded motor went through the ceiling meanwhile (65 000 eRPM
         * for 30 000 on 2026-11-13).
         * Zero is not enough as a floor: the shunt path is off by up to an
         * amp at light load, and with a reference of 0 the motor kept
         * accelerating (78 700 eRPM the same day). The ceiling may therefore
         * brake, by GOV_BRAKE_MA at most, and only while the bus stays close
         * to its value at the start: a lab supply does not absorb the
         * energy a braking motor sends back. */
        {
            int32_t brake = (m.vbus_mv > (uint32_t)m.vbus_start_mv + GOV_BRAKE_DV_MV) ? 0 : GOV_BRAKE_MA;

            wcap = (((W_MAX - spd) >> 10) * GOV_W_K_Q8) >> 8;
            if (wcap > I_MAX_MA) wcap = I_MAX_MA;
            if (wcap < -brake)   wcap = -brake;
            if (wcap > m.iq_cap_ma) wcap = m.iq_cap_ma;
        }
        target = m.iq_target_ma;
        if (target > wcap) target = wcap;
        if (m.reverse)
        {
            target = -target;
            if (m.iq_ref < -wcap) m.iq_ref = -wcap;    /* no slew on the way down */
        }
        else
        {
            if (m.iq_ref > wcap) m.iq_ref = wcap;
        }
        if (m.iq_ref < target)
        {
            m.iq_ref += IQ_SLEW_MA_PER_TICK;
            if (m.iq_ref > target) m.iq_ref = target;
        }
        else if (m.iq_ref > target)
        {
            m.iq_ref -= IQ_SLEW_MA_PER_TICK;
            if (m.iq_ref < target) m.iq_ref = target;
        }

        /* supervision */
        if (spd > W_MAX + (W_MAX >> 1))
        {
            /* the ceiling did not hold: coast rather than run blind */
            if (++m.ovs_ticks > MS_TO_TICKS(OVERSPEED_MS))
            {
                enter_fault(FOC_FAULT_OVERSPEED);
                return;
            }
        }
        else
        {
            m.ovs_ticks = 0;
        }
        if (spd < W_MIN_RUN)
        {
            if (++m.stall_ticks > MS_TO_TICKS(STALL_MS))
            {
                enter_fault(FOC_FAULT_STALL);
                return;
            }
        }
        else
        {
            m.stall_ticks = 0;
        }
        m.run_ticks++;
        if (spd > m.run_omega_max_q16) m.run_omega_max_q16 = spd;
        if (foc_abs(m.flux_err_q14) > OBS_FLUX_ERR_MAX_Q14)
        {
            if (m.desync_ticks == 0U)
            {
                m.dsy_n++;
                m.dsy_run_ticks = m.run_ticks;
                m.dsy_omega_q16 = m.omega_q16;
                m.dsy_vd_mv     = m.vd;
                m.dsy_vq_mv     = m.vq;
                m.dsy_id_ma     = m.id_filt_x16 >> I_FILTER_SHIFT;
                m.dsy_iq_ma     = m.iq_filt_x16 >> I_FILTER_SHIFT;
                m.dsy_iq_ref_ma = m.iq_ref;
            }
            if (++m.desync_ticks > MS_TO_TICKS(OBS_DESYNC_MS))
            {
                enter_fault(FOC_FAULT_DESYNC);
                return;
            }
        }
        else
        {
            m.desync_ticks = 0;
        }
        if (m.throttle == 0U)
        {
            if (++m.stop_ticks >= MS_TO_TICKS(STOP_THROTTLE_MS))
            {
                go_stopped();
                bridge_on = 0;
            }
        }
        else
        {
            m.stop_ticks = 0;
            m.run_omega_q16 = m.omega_q16;
            m.run_vd_mv     = m.vd;
            m.run_vq_mv     = m.vq;
            m.run_id_ma     = m.id_filt_x16 >> I_FILTER_SHIFT;
            m.run_iq_ma     = m.iq_filt_x16 >> I_FILTER_SHIFT;
            m.run_iq_ref_ma = m.iq_ref;
        }
        break;
    }

    case FOC_BEEP:
        theta    = 0;
        m.iq_ref = 0;
        if (++m.beep_cnt >= m.beep_half)
        {
            m.beep_cnt = 0;
            m.beep_pol ^= 1U;
        }
        m.id_ref = m.beep_pol ? BEEP_I_MA : -BEEP_I_MA;
        if (m.beep_left == 0U || --m.beep_left == 0U)
        {
            go_stopped();
            bridge_on = 0;
        }
        break;

    case FOC_STOPPED:
    case FOC_FAULT:
    default:
        bridge_on = 0;
        break;
    }

    if (!bridge_on)
    {
        /* bridge off: keep the default triggers so the offset can be read */
        write_regs(PWM_CCR_MIN, PWM_CCR_MIN, PWM_CCR_MIN, TRIG_A_DEFAULT, TRIG_B_DEFAULT);
        d->bridge = 0;
        d->valid  = 0;
        return;
    }

    /* ---- Park, regulators, modulation ---- */
    {
        /* Each period brings ONE phase current, taken at the top of the
         * previous period, FOC_ANGLE_ADV_I_Q2 / 4 periods before the middle
         * of the one being computed. The d/q estimate is corrected along the
         * axis of that phase, seen from the frame at that instant:
         *   i_ph = id cos(theta_m - ph 120) - iq sin(theta_m - ph 120)
         * Two consecutive periods read different phases, so the estimate
         * closes in by half the error per period, and a constant d/q
         * current is exact at any speed. (A Clarke of two phase currents
         * taken one period apart is 6 % off at 30 000 eRPM and 25 % at
         * 120 000; and with theta instead of the sampling angle the measured
         * vector is turned by the advance, 44 degrees at 65 000 eRPM, and
         * the two regulators fight.) Without a fresh sample the estimate is
         * held. */
        if (m.cur_ok)
        {
            uint16_t th_p = (uint16_t)(theta - adv_i - (int32_t)d->ph * 21845);
            int32_t  s = foc_sin(th_p), c = foc_cos(th_p);
            int32_t  e = m.i_meas - (((m.id >> 1) * c - (m.iq >> 1) * s) >> 14);

            e    = foc_clamp(e, -I_CLAMP_MA, I_CLAMP_MA);
            m.id = foc_clamp(m.id + (((e >> 1) * c) >> 14), -I_CLAMP_MA, I_CLAMP_MA);
            m.iq = foc_clamp(m.iq - (((e >> 1) * s) >> 14), -I_CLAMP_MA, I_CLAMP_MA);
        }
    }
    m.id_filt_x16 += m.id - (m.id_filt_x16 >> I_FILTER_SHIFT);
    m.iq_filt_x16 += m.iq - (m.iq_filt_x16 >> I_FILTER_SHIFT);
    if (foc_abs(m.id_filt_x16 >> I_FILTER_SHIFT) > I_FILT_TRIP_MA
        || foc_abs(m.iq_filt_x16 >> I_FILTER_SHIFT) > I_FILT_TRIP_MA)
    {
        enter_fault(FOC_FAULT_SW_OVERCURRENT);
        return;
    }

    vlim = ((int32_t)m.vbus_mv * V_LIM_Q16) >> 16;
#if FOC_PROBE_ALIGN_MV
    if (m.state == FOC_ALIGN)
    {
        /* open loop, PI bypassed, voltage ramped from 0. The ramp holds once
         * the measured current reaches FOC_PROBE_I_MAX_MA (theta = 0: the d
         * current is the phase U current) */
        if (m.probe_vd_q8 < (FOC_PROBE_ALIGN_MV << 8)
            && foc_abs(m.id_filt_x16 >> I_FILTER_SHIFT) < FOC_PROBE_I_MAX_MA)
        {
            m.probe_vd_q8 += FOC_PROBE_RAMP_Q8;
        }
        m.vd = m.probe_vd_q8 >> 8;
        m.vq = 0;
    }
    else
#endif
    {
        /* mean of two periods: what is left of the pattern ripple reaches
         * the estimate with opposite signs on even and odd periods, the
         * mean keeps that 10 kHz component out of the loop */
        int32_t id_avg = (m.id + m.id_prev) >> 1;
        int32_t iq_avg = (m.iq + m.iq_prev) >> 1;
        m.vd = pi_step(&m.pi_d, m.id_ref - id_avg, (vlim * VD_LIM_SHIFT_NUM) >> 3);
        m.vq = pi_step(&m.pi_q, m.iq_ref - iq_avg, (vlim * VQ_LIM_Q14) >> 14);
    }
    m.id_prev = m.id;
    m.iq_prev = m.iq;
    m.theta_used = theta;
    modulate(theta, d);

#if FOC_TRACE_LEN > 0
    if ((m.tick & ((1U << FOC_TRACE_DIV_SHIFT) - 1U)) == 0U && m.state != FOC_BEEP)
    {
        volatile foc_trace_t *e = &foc_trace[foc_trace_n % FOC_TRACE_LEN];
        e->theta_hat  = m.theta_hat;
        e->theta_used = theta;
        e->omega_x256 = (int16_t)foc_clamp(m.omega_q16 >> 8, -32767, 32767);
        e->id         = (int16_t)foc_clamp(m.id, -32767, 32767);
        e->iq         = (int16_t)foc_clamp(m.iq, -32767, 32767);
        e->vd         = (int16_t)m.vd;
        e->vq         = (int16_t)m.vq;
        e->flux_err   = m.flux_err_q14;
        foc_trace_n++;
    }
#endif
}

/* ------------------------------------------------------------ interrupts */
void TIM1_UP_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void TIM1_BRK_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));

RAMFUNC void TIM1_UP_IRQHandler(void)
{
    uint32_t stat;
    uint16_t raw_a, raw_b, t;
    uint8_t  both_ok;
#if PWM_PERIODS_PER_TICK == 2U
    uint32_t t0;
#endif

    TIM1->INTFR = (uint16_t)~TIM_UIF;
#if PWM_PERIODS_PER_TICK == 2U
    if (m.half)
    {
        /* middle of the tick (or later, when the control interrupt ran
         * past it): the first period of the next tick, staged by the
         * control interrupt that just ended. No shunt sample in it. */
        m.half = 0;
        TIM1->CH1CVR = m.st_o[0];
        TIM1->CH2CVR = m.st_o[1];
        TIM1->CH3CVR = m.st_o[2];
        TIM2->CH3CVR = TRIG_NONE;
        TIM2->CH1CVR = TRIG_NONE;
        return;
    }
#endif
    if (TIM1->CTLR1 & TIM_DIR)
    {
        /* Update event at the top: the repetition counter is out of phase
         * (seen once right after the start). With the bridge off, restart
         * the count at the bottom; with the bridge on the samples would land
         * in the wrong vectors, so stop. */
        m.phase_err++;
        if (m.state == FOC_STOPPED || m.state == FOC_FAULT)
        {
            TIM1->SWEVGR = TIM_UG;          /* CNT = 0, counting up, RPTCR reloaded */
        }
        else
        {
            enter_fault(FOC_FAULT_SAMPLE);
        }
        return;
    }
#if PWM_PERIODS_PER_TICK == 2U
    /* second period of this tick, staged one tick ago: it latches at the
     * next bottom, with the two triggers of its shunt samples */
    m.half = 1;
    TIM1->CH1CVR = m.st_s[0];
    TIM1->CH2CVR = m.st_s[1];
    TIM1->CH3CVR = m.st_s[2];
    TIM2->CH3CVR = m.st_ta;
    TIM2->CH1CVR = m.st_tb;
    /* a lost tick shows as a gap between two control interrupts */
    t0 = SysTick->CNT;
    if (m.tick != 0U && (uint32_t)(t0 - m.isr_t0) > ISR_GAP_MAX)
    {
        m.overrun++;
        m.ovr_win++;
    }
    m.isr_t0 = t0;
#endif

    /* samples of the period that just ended */
    m.tim2_cnt_at_isr = (uint16_t)TIM2->CNT;
    m.tim1_cnt_at_isr = (uint16_t)TIM1->CNT;
    stat       = ADC1->STATR;
    m.stat_seen |= stat;
    raw_a      = (uint16_t)ADC1->IDATAR1;
    m.vbus_raw = (uint16_t)ADC1->IDATAR2;
    m.ntc_raw  = (uint16_t)ADC1->IDATAR3;
    raw_b      = (uint16_t)ADC1->RDATAR;
    ADC1->STATR = ~(uint32_t)(ADC_EOC | ADC_JEOC | ADC_JSTRT | ADC_STRT);
    both_ok    = (uint8_t)(((stat & ADC_JEOC) != 0U) && ((stat & ADC_EOC) != 0U));
    if (both_ok) m.sample_ok++;

    m.loop_alive = 1;
    if (++m.ms_acc >= (CTRL_TICK_HZ / 1000U))
    {
        m.ms_acc = 0;
        m.ms++;
    }

    control(raw_a, raw_b, both_ok);

    /* overrun accounting: a lost tick shows as a pending update flag */
    m.tick++;
    if ((m.tick & (OVR_WINDOW_TICKS - 1U)) == 0U)
    {
        if (m.ovr_win > OVR_WINDOW_MAX && m.state != FOC_STOPPED && m.state != FOC_FAULT)
        {
            enter_fault(FOC_FAULT_OVERRUN);
        }
        m.ovr_win = 0;
    }
#if PWM_PERIODS_PER_TICK == 2U
    /* the update flag of the middle of the tick is normally pending here:
     * the duration comes from SysTick, in timer ticks */
    t = (uint16_t)((SysTick->CNT - t0) * SYSTICK_TO_TIM_TICKS);
    if (t > m.isr_max) m.isr_max = t;
#else
    t = TIM1->CNT;
    if (TIM1->CTLR1 & TIM_DIR) t = (uint16_t)(2U * PWM_PERIOD_TICKS - t);
    if (t > m.isr_max) m.isr_max = t;
    if (TIM1->INTFR & TIM_UIF)
    {
        m.overrun++;
        m.ovr_win++;
    }
#endif
}

void TIM1_BRK_IRQHandler(void)
{
    TIM1->INTFR = (uint16_t)~TIM_FLAG_Break;
    /* MOE is already cleared by hardware; record it. */
    enter_fault(FOC_FAULT_HW_OVERCURRENT);
}

/* ---------------------------------------------------------- init blocks */
static void gpio_init(void)
{
    GPIO_InitTypeDef g = {0};

    RCC_PB2PeriphClockCmd(RCC_PB2Periph_AFIO | RCC_PB2Periph_GPIOA | RCC_PB2Periph_GPIOB
                          | RCC_PB2Periph_GPIOC | RCC_PB2Periph_GPIOD, ENABLE);

    /* Gate driver: the internal pre-driver inputs are the GPIO pads
     * PA0/PA2/PD0 (LIN) and PA3/PB0/PB1 (HIN): TIM1 alternate-function
     * push-pull outputs, remap 0100b. */
    GPIO_PinRemapConfig(BOARD_TIM1_REMAP, ENABLE);
    g.GPIO_Mode  = GPIO_Mode_AF_PP;
    g.GPIO_Speed = GPIO_Speed_30MHz;
    g.GPIO_Pin = BOARD_HS_U_PIN; GPIO_Init(BOARD_HS_U_PORT, &g);
    g.GPIO_Pin = BOARD_HS_V_PIN; GPIO_Init(BOARD_HS_V_PORT, &g);
    g.GPIO_Pin = BOARD_HS_W_PIN; GPIO_Init(BOARD_HS_W_PORT, &g);
    g.GPIO_Pin = BOARD_LS_U_PIN; GPIO_Init(BOARD_LS_U_PORT, &g);
    g.GPIO_Pin = BOARD_LS_V_PIN; GPIO_Init(BOARD_LS_V_PORT, &g);
    g.GPIO_Pin = BOARD_LS_W_PIN; GPIO_Init(BOARD_LS_W_PORT, &g);

    /* Break pin PB3 is unconnected; the brake source is internal (CMP2). */
    g.GPIO_Mode = GPIO_Mode_IPD;
    g.GPIO_Pin  = BOARD_BKIN_PIN; GPIO_Init(BOARD_BKIN_PORT, &g);

    /* Analog inputs (the BEMF dividers are unused by the FOC but must not float as digital inputs) */
    g.GPIO_Mode = GPIO_Mode_AIN;
    g.GPIO_Pin = BOARD_BEMF_U_PIN;  GPIO_Init(BOARD_BEMF_U_PORT, &g);
    g.GPIO_Pin = BOARD_BEMF_V_PIN;  GPIO_Init(BOARD_BEMF_V_PORT, &g);
    g.GPIO_Pin = BOARD_BEMF_W_PIN;  GPIO_Init(BOARD_BEMF_W_PORT, &g);
    g.GPIO_Pin = BOARD_VBAT_PIN;    GPIO_Init(BOARD_VBAT_PORT, &g);
    g.GPIO_Pin = BOARD_NTC_PIN;     GPIO_Init(BOARD_NTC_PORT, &g);
    g.GPIO_Pin = BOARD_SHUNT_P_PIN; GPIO_Init(BOARD_SHUNT_P_PORT, &g);
    g.GPIO_Pin = BOARD_SHUNT_N_PIN; GPIO_Init(BOARD_SHUNT_N_PORT, &g);
}

static void pga_init(void)
{
    OPA_InitTypeDef o;

    OPA_StructInit(&o);
    o.Mode      = OUT_CMP2_ONLY;        /* MODE1 = 11b: output stays internal (ADC IN9 + CMP2),
                                           PD4 remains a free ADC input        */
    o.PSEL      = CHP1;                 /* OPA_P1 = PD7 = shunt +              */
    o.NSEL      = CHN_PGA_16xIN;        /* differential PGA, gain 16           */
    o.FB        = FB_ON;                /* internal feedback network           */
    o.PGADIF    = PGADIF_ON;            /* N input = OPA_N2 = PA4 = shunt -    */
    o.PGA_VBEN  = PGA_VBEN_ON;          /* output biased to VDD/2: bipolar     */
    o.PGA_VBSEL = PGA_VBSEL_VDD_DIV2;
    o.VBCMPSEL  = VBCMPSEL_Mode_0;      /* CMP2 threshold about VDD*30/33      */
    o.OPA_HS    = HS_ON;                /* fast settling for PWM-rate sampling */

    OPA_Unlock();
    OPA_Init(&o);
    OPA_Cmd(ENABLE);

    /* CMP2 compares the PGA output with its internal reference and feeds the
     * TIM1 break input directly: hardware over-current, about 66 A. */
    OPA_CMP_Unlock();
#if HW_OC_BREAK_ENABLE
    OPA_CMP_FILT_LEN_Config(CMP_FILT_Len_1);
    OPA_CMP_FILT_Cmd(ENABLE);
    OPA_CMP_TIM1_BKINConfig(TIM1_Brake_Source_CMP2);
    OPA_CMP_Cmd(CMP2, ENABLE);
#else
#error "HW_OC_BREAK_ENABLE must stay 1 (a motor burned with it off)"
#endif
}

static void tim1_init(void)
{
    TIM_TimeBaseInitTypeDef tb  = {0};
    TIM_OCInitTypeDef       oc  = {0};
    TIM_BDTRInitTypeDef     bd  = {0};

    RCC_PB2PeriphClockCmd(RCC_PB2Periph_TIM1, ENABLE);

    tb.TIM_Prescaler         = 0;
    tb.TIM_CounterMode       = TIM_CounterMode_CenterAligned2;
    tb.TIM_Period            = PWM_PERIOD_TICKS;
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    /* one update event per PWM period (every second over/underflow), at the bottom */
    tb.TIM_RepetitionCounter = 1;
    TIM_TimeBaseInit(TIM1, &tb);

    oc.TIM_OCMode       = TIM_OCMode_PWM1;
    oc.TIM_OutputState  = TIM_OutputState_Enable;
    oc.TIM_OutputNState = TIM_OutputNState_Enable;
    oc.TIM_Pulse        = PWM_CCR_MIN;
    oc.TIM_OCPolarity   = TIM_OCPolarity_High;
    oc.TIM_OCNPolarity  = TIM_OCNPolarity_High;
    oc.TIM_OCIdleState  = TIM_OCIdleState_Reset;
    oc.TIM_OCNIdleState = TIM_OCNIdleState_Reset;
    TIM_OC1Init(TIM1, &oc);
    TIM_OC2Init(TIM1, &oc);
    TIM_OC3Init(TIM1, &oc);
    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(TIM1, TIM_OCPreload_Enable);

    /* CH4 is left unused: with remap 4 it lands on PD1 = SWIO. Both ADC
     * triggers come from TIM2 (see tim2_init). */

    bd.TIM_OSSRState       = TIM_OSSRState_Enable;
    bd.TIM_OSSIState       = TIM_OSSIState_Enable;    /* MOE = 0: outputs driven to idle (low) */
    bd.TIM_LOCKLevel       = TIM_LOCKLevel_OFF;
    bd.TIM_DeadTime        = PWM_DEAD_TIME_TICKS;
    bd.TIM_Break           = TIM_Break_Enable;
    bd.TIM_BreakPolarity   = TIM_BreakPolarity_High;  /* CMP2 output high = over-current */
    bd.TIM_AutomaticOutput = TIM_AutomaticOutput_Disable;
    TIM_BDTRConfig(TIM1, &bd);

    /* TRGO = update: resets TIM2 at every bottom */
    TIM_SelectOutputTrigger(TIM1, TIM_TRGOSource_Update);
    TIM_SelectMasterSlaveMode(TIM1, TIM_MasterSlaveMode_Enable);
    TIM_ARRPreloadConfig(TIM1, ENABLE);

    TIM_ClearFlag(TIM1, TIM_FLAG_Break | TIM_FLAG_Update);
    TIM_ITConfig(TIM1, TIM_IT_Break, ENABLE);
    TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE);
    /* bit 7 = preemption (nesting enabled in the startup code): the control
     * loop preempts everything else, break and RC input do not preempt it */
    NVIC_SetPriority(TIM1_UP_IRQn, 0x00);
    NVIC_SetPriority(TIM1_BRK_IRQn, 0x80);
    NVIC_EnableIRQ(TIM1_BRK_IRQn);
    NVIC_EnableIRQ(TIM1_UP_IRQn);

    outputs_disable();
    /* the counter is started by foc_init() once TIM2 and the ADC are ready */
}

static void tim2_init(void)
{
    TIM_TimeBaseInitTypeDef tb = {0};
    TIM_OCInitTypeDef       oc = {0};

    RCC_PB1PeriphClockCmd(RCC_PB1Periph_TIM2, ENABLE);

    /* free up-counter, same clock as TIM1, reset by TIM1 TRGO (ITR0) at
     * every bottom: TIM2 CNT = time since the bottom. No remap, no pin. */
    tb.TIM_Prescaler     = 0;
    tb.TIM_CounterMode   = TIM_CounterMode_Up;
    tb.TIM_Period        = 0xFFFF;
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM2, &tb);
    TIM_SelectInputTrigger(TIM2, TIM_TS_ITR0);
    TIM_SelectSlaveMode(TIM2, TIM_SlaveMode_Reset);

    /* CH1: ADC regular trigger (shunt on the down-count), CH3: ADC injected
     * trigger (shunt on the up-count, Vbus, NTC). The compare event only reaches the ADC trigger
     * input when the channel output is enabled (CCxE = 1, as on the STM32F1
     * timers this one is modelled on). No pin is in alternate-function mode
     * for TIM2, so nothing is driven outside the chip.
     * PWM mode 2: the ADC starts on the RISING edge of the trigger only
     * (RM 9.2.3). In mode 2 the output is low from the TIM2 reset up to the
     * compare value and rises at the match. Mode 1 is the opposite: its only
     * rising edge is at the reset, i.e. at the bottom of TIM1 inside V7,
     * where the shunt carries no current whatever the compare values.
     * adc_trigger_selftest() checks the instant at every boot. */
    oc.TIM_OCMode      = TIM_OCMode_PWM2;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    oc.TIM_Pulse       = TRIG_B_DEFAULT;
    TIM_OC1Init(TIM2, &oc);
    oc.TIM_Pulse       = TRIG_A_DEFAULT;
    TIM_OC3Init(TIM2, &oc);
    TIM_OC1PreloadConfig(TIM2, TIM_OCPreload_Enable);   /* latched by the reset (update) */
    TIM_OC3PreloadConfig(TIM2, TIM_OCPreload_Enable);
    TIM_Cmd(TIM2, ENABLE);
}

static void adc_init(void)
{
    ADC_InitTypeDef a = {0};

    RCC_PB2PeriphClockCmd(RCC_PB2Periph_ADC1, ENABLE);
    RCC_ADCCLKConfig(RCC_PCLK2_Div2);     /* 24 MHz */

    a.ADC_Mode               = ADC_Mode_Independent;
    a.ADC_ScanConvMode       = ENABLE;
    a.ADC_ContinuousConvMode = DISABLE;
    a.ADC_ExternalTrigConv   = ADC_ExternalTrigConv_T2_CC1;   /* shunt on the down-count */
    a.ADC_DataAlign          = ADC_DataAlign_Right;
    a.ADC_NbrOfChannel       = 1;
    ADC_Init(ADC1, &a);

    /* regular group: the shunt alone */
    ADC_RegularChannelConfig(ADC1, BOARD_SHUNT_ADC_CH, 1, ADC_SHUNT_SAMPLE);
    ADC_ExternalTrigConvCmd(ADC1, ENABLE);

    /* injected group, TIM2 CC3:
     *   1: shunt (up-count)   2: bus voltage   3: NTC
     * sample times are per channel and must be set for every channel used */
    ADC_InjectedSequencerLengthConfig(ADC1, 3);
    ADC_InjectedChannelConfig(ADC1, BOARD_SHUNT_ADC_CH, 1, ADC_SHUNT_SAMPLE);
    ADC_InjectedChannelConfig(ADC1, BOARD_VBAT_ADC_CH,  2, ADC_SLOW_SAMPLE);
    ADC_InjectedChannelConfig(ADC1, BOARD_NTC_ADC_CH,   3, ADC_SLOW_SAMPLE);
    ADC_ExternalTrigInjectedConvConfig(ADC1, ADC_ExternalTrigInjecConv_T2_CC3);
    ADC_ExternalTrigInjectedConvCmd(ADC1, ENABLE);

    ADC_ClearFlag(ADC1, ADC_FLAG_JEOC | ADC_FLAG_EOC);
    /* normal mode: the reset default (low power) is meant for < 1 Msps */
    ADC1->CTLR3 &= ~ADC_LP;
    ADC_Cmd(ADC1, ENABLE);
    Delay_Us(20);                          /* tSTAB after power-up */
}

static void adc_selftest_run(void)
{
    static const uint8_t ch[4] = { BOARD_BEMF_U_ADC_CH, BOARD_VBAT_ADC_CH, BOARD_NTC_ADC_CH, BOARD_SHUNT_ADC_CH };
    /* The sample time is per channel and shared by the regular and the
     * injected group: the long one used here must not stay on Vbus and NTC,
     * or the injected sequence of the control loop lasts 1056 ticks instead
     * of 320. */
    uint32_t samptr = ADC1->SAMPTR2;
    uint8_t i;

    for (i = 0; i < 4; i++)
    {
        uint32_t guard = 100000;
        ADC_RegularChannelConfig(ADC1, ch[i], 1, ADC_SampleTime_CyclesMode7);
        Delay_Us(50);
        ADC_ClearFlag(ADC1, ADC_FLAG_EOC);
        ADC_SoftwareStartConvCmd(ADC1, ENABLE);
        while (ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC) == RESET && --guard) { }
        adc_selftest[i] = (uint16_t)ADC1->RDATAR;
        ADC_ClearFlag(ADC1, ADC_FLAG_EOC);
    }
    /* back to the regular group and the sample times of the control loop */
    ADC1->SAMPTR2 = samptr;
    ADC_RegularChannelConfig(ADC1, BOARD_SHUNT_ADC_CH, 1, ADC_SHUNT_SAMPLE);
}

/* ADC trigger self-test at init: do the two hardware triggers fire at the
 * TIM2 compare match, or at the TIM2 reset? TIM1 is not running yet, so
 * TIM2 counts freely (one wrap every 65536 ticks). Both compare values are
 * moved far from 0 and far from each other, then TIM2 CNT is read when each
 * end-of-conversion flag rises:
 *   [0] regular group  (sample B): expected TRIG_TEST_B_TICKS + ~50
 *   [1] injected group (sample A): expected TRIG_TEST_A_TICKS + ~320
 * A small value (a few hundred) means the trigger fires at the reset: the
 * shunt would be sampled in the zero vector and the current loop would be
 * blind. 0xFFFF means no conversion at all. Returns 0 when both are in
 * their window.
 * EOC rises at the end of a regular AND of an injected sequence (RM 9.3.1),
 * so the two triggers are kept 20000 ticks apart: an EOC in the B window can
 * only be the regular group. The settle time covers the longest sequence
 * that may already be under way when the test starts (three conversions at
 * the longest sample time, 1512 ticks): the first version waited 1000 ticks
 * and timed the end of such a sequence instead of the trigger. */
#define TRIG_TEST_B_TICKS      20000U
#define TRIG_TEST_A_TICKS      40000U
#define TRIG_TEST_TOL_TICKS    600U     /* conversion time + polling latency */
#define TRIG_TEST_SETTLE_TICKS 8000U    /* longer than any conversion already under way */
#define TRIG_TEST_FLAGS        (ADC_EOC | ADC_JEOC | ADC_JSTRT | ADC_STRT)
volatile uint16_t foc_trig_selftest[2];

static uint16_t trig_wait_flag(uint32_t flag)
{
    uint32_t guard = 200000;            /* several TIM2 wraps */

    while ((ADC1->STATR & flag) == 0U)
    {
        if (--guard == 0U) return 0xFFFF;
    }
    return (uint16_t)TIM2->CNT;
}

static uint8_t adc_trigger_selftest(void)
{
    uint32_t guard = 200000;
    uint16_t tb, ta;

    TIM2->CH1CVR = TRIG_TEST_B_TICKS;
    TIM2->CH3CVR = TRIG_TEST_A_TICKS;
    TIM2->SWEVGR = TIM_UG;              /* CNT = 0, compare values latched */
    /* let a conversion started before the update finish, then drop its flags */
    while ((uint16_t)TIM2->CNT < TRIG_TEST_SETTLE_TICKS && --guard) { }
    ADC1->STATR = ~(uint32_t)TRIG_TEST_FLAGS;

    tb = trig_wait_flag(ADC_EOC);
    ADC1->STATR = ~(uint32_t)TRIG_TEST_FLAGS;
    ta = trig_wait_flag(ADC_JEOC);
    foc_trig_selftest[0] = tb;
    foc_trig_selftest[1] = ta;

    /* back to the triggers of the control loop */
    TIM2->CH1CVR = TRIG_B_DEFAULT;
    TIM2->CH3CVR = TRIG_A_DEFAULT;
    TIM2->SWEVGR = TIM_UG;
    ADC1->STATR = ~(uint32_t)TRIG_TEST_FLAGS;

    if (tb < TRIG_TEST_B_TICKS || tb > TRIG_TEST_B_TICKS + TRIG_TEST_TOL_TICKS) return 1;
    if (ta < TRIG_TEST_A_TICKS || ta > TRIG_TEST_A_TICKS + TRIG_TEST_TOL_TICKS) return 1;
    return 0;
}

/* ---------------------------------------------------------------- API */
uint8_t foc_init(void)
{
    uint16_t wait_ms;

    m.state        = FOC_STOPPED;
    m.fault        = FOC_FAULT_NONE;
    m.i_limit_pm   = 1000;
    m.i_offset_lsb = BOARD_I_ZERO_EXPECTED;
    m.iq_cap_ma    = I_MAX_MA;
    m.desc[0].bridge = 0;
    m.desc[1].bridge = 0;
    m.zm_wmin = m.zm_wmin_hi = 32767;
    m.zm_wmax = m.zm_wmax_hi = -32768;
#if PWM_PERIODS_PER_TICK == 2U
    m.half = 0;
    write_regs(PWM_CCR_MIN, PWM_CCR_MIN, PWM_CCR_MIN, TRIG_A_DEFAULT, TRIG_B_DEFAULT);
#endif

    gpio_init();
    pga_init();
    tim1_init();
    tim2_init();
    adc_init();
    adc_selftest_run();
    if (adc_trigger_selftest())
    {
        outputs_disable();
        return 1;                          /* shunt samples would land outside their vectors */
    }
    TIM_Cmd(TIM1, ENABLE);                 /* control loop starts here */

    /* Zero-current calibration of the PGA output: 256 samples with the
     * bridge off. The loop is already running at this point. */
    Delay_Ms(20);
    m.cal_sum   = 0;
    m.cal_sum_a = 0;
    m.cal_count = CAL_TICKS;
    for (wait_ms = 0; wait_ms < 200 && m.cal_count; wait_ms++)
    {
        Delay_Ms(1);                       /* normally done in about 7 ms */
    }
    if (m.cal_count || !m.loop_alive)
    {
        outputs_disable();
        return 1;                          /* control loop is not running */
    }
    {
        int32_t za = (int32_t)(m.cal_sum_a / CAL_TICKS);
        int32_t zb = (int32_t)((m.cal_sum - m.cal_sum_a) / CAL_TICKS);

        foc_zero_selftest[0] = (uint16_t)zb;
        foc_zero_selftest[1] = (uint16_t)za;
        if (foc_abs(za - zb) > ZERO_TEST_DIFF_LSB
            || foc_abs(((za + zb) >> 1) - BOARD_I_ZERO_EXPECTED) > ZERO_TEST_RANGE_LSB)
        {
            outputs_disable();
            return 1;                      /* the shunt path does not read zero with the bridge off */
        }
    }
    m.vbus_filt_x16 = (((uint32_t)m.vbus_raw * VBUS_MV_Q10) >> 10) << VBUS_FILTER_SHIFT;
    foc_slow_update();
    return 0;
}

void foc_slow_update(void)
{
    uint32_t vbus = m.vbus_mv;

    if (vbus < 3000U) vbus = 3000U;        /* keeps the scaling finite with no pack */
    m.k_tick_per_mv_q16 = (int32_t)(((uint32_t)PWM_PERIOD_TICKS << 16) / vbus);
    m.k_mv_per_tick_q12 = (int32_t)((vbus << 12) / PWM_PERIOD_TICKS);
}

void foc_start(void)
{
    __disable_irq();
    if (m.state == FOC_STOPPED && m.k_tick_per_mv_q16 != 0 && m.vbus_mv >= VBUS_MIN_STARTUP_MV)
    {
        /* bridge off: the two shunt samples must agree. If they do not,
         * current flows where none should, or the amplifier is disturbed:
         * no start. */
        if (foc_abs(m.i_a_ma - m.i_b_ma) > START_ZERO_DIFF_MA)
        {
            enter_fault(FOC_FAULT_SAMPLE);
        }
        else
        {
            m.state       = FOC_PRECHARGE;
            m.state_ticks = 0;
            m.oc_count    = 0;
            m.miss_run    = 0;
            m.sag_count   = 0;
            m.ovr_win     = 0;
        }
    }
    __enable_irq();
}

void foc_stop(void)
{
    __disable_irq();
    if (m.state != FOC_FAULT)
    {
        go_stopped();
    }
    __enable_irq();
}

void foc_set_throttle(uint16_t permille)
{
    uint32_t lim;

    if (permille > 1000U) permille = 1000U;
    m.throttle = permille;
    lim = ((uint32_t)I_MAX_MA * m.i_limit_pm) / 1000U;
    m.iq_target_ma = (int32_t)(((uint32_t)permille * lim) / 1000U);
}

void foc_set_direction(uint8_t reverse)
{
    if (m.state == FOC_STOPPED)
    {
        m.reverse = reverse ? 1U : 0U;
    }
}

void foc_set_current_limit(uint16_t permille)
{
    if (permille > 1000U) permille = 1000U;
    m.i_limit_pm = permille;
    foc_set_throttle(m.throttle);
}

void foc_raise_fault(foc_fault_t fault)
{
    __disable_irq();
    enter_fault(fault);
    __enable_irq();
}

void foc_clear_fault(void)
{
    __disable_irq();
    if (m.state == FOC_FAULT)
    {
        m.fault = FOC_FAULT_NONE;
        go_stopped();
    }
    __enable_irq();
}

void foc_beep(uint16_t freq_hz, uint16_t ms)
{
#if BEEP_ENABLE
    if (freq_hz < 100U) freq_hz = 100U;
    __disable_irq();
    if (m.state == FOC_STOPPED && m.k_tick_per_mv_q16 != 0 && m.vbus_mv >= VBUS_MIN_STARTUP_MV)
    {
        m.beep_half = (uint16_t)(CTRL_TICK_HZ / (2U * freq_hz));
        m.beep_cnt  = 0;
        m.beep_pol  = 0;
        m.beep_left = MS_TO_TICKS(ms);
        reset_regulators();
        m.state_ticks = 0;
        /* beep goes through the precharge too: bootstraps must be charged */
        m.state = FOC_PRECHARGE;
    }
    __enable_irq();
#else
    (void)freq_hz; (void)ms;
#endif
}

uint8_t foc_beep_busy(void)
{
    return (m.state == FOC_BEEP || (m.state == FOC_PRECHARGE && m.beep_left != 0U)) ? 1U : 0U;
}

foc_state_t foc_state(void)          { return m.state; }
foc_fault_t foc_fault(void)          { return m.fault; }
uint32_t    foc_fault_time_ms(void)  { return m.fault_ms; }
uint32_t    foc_millis(void)         { return m.ms; }
uint16_t    foc_throttle(void)       { return m.throttle; }
uint16_t    foc_vbus_mv(void)        { return m.vbus_mv; }
uint16_t    foc_ntc_raw(void)        { return m.ntc_raw; }
int32_t     foc_iq_ma(void)          { return m.iq_filt_x16 >> I_FILTER_SHIFT; }
int32_t     foc_id_ma(void)          { return m.id_filt_x16 >> I_FILTER_SHIFT; }

int32_t foc_erpm(void)
{
    int32_t w = m.omega_q16;
    return w / (int32_t)WQ16_PER_ERPM;
}

void foc_get_diag(foc_diag_t *d)
{
    d->isr_max_ticks  = m.isr_max;
    d->overrun        = m.overrun;
    d->sample_miss    = m.sample_miss;
    d->sample_invalid = m.sample_invalid;
    d->phase_err      = m.phase_err;
    d->flux_err_q14   = m.flux_err_q14;
    d->i_a_ma         = m.i_a_ma;
    d->i_b_ma         = m.i_b_ma;
    d->i_offset_lsb   = m.i_offset_lsb;
    d->fault_state    = m.fault_state;
    d->fault_i_ma     = m.fault_i_ma;
    d->omega_q16      = m.omega_q16;
}
