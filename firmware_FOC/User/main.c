/* SPDX-License-Identifier: GPL-3.0-only OR LicenseRef-Cogless-Commercial
 * Copyright (c) 2026 Ronan Mingon */
/*
 * main.c - Cogless ESC firmware (CH32M007G8R6, integrated 3-phase gate
 * driver): sensorless field-oriented control, single shunt.
 *
 *   board.h         pin map and hardware scaling
 *   motor_params.h  R, L, KV, pole pairs of the connected motor
 *   foc_config.h    tunables: PWM, sampling, loops, start-up, limits
 *   foc.c           20 kHz control loop: currents, observer, PI, SVM
 *   foc_math.c      sine table, fixed-point helpers
 *   rc_input.c      servo PWM throttle on J2 (PA1), SysTick time base
 *   telemetry.c     SDI text output (safe without a debugger)
 *
 * Power-up: shunt offset calibration, beeps, then the 1 ms loop: arming,
 * voltage and temperature derating, LED, telemetry, watchdog.
 * Arming: valid throttle at minimum for 1 s, battery present.
 * Stall and desync retry after 500 ms at zero throttle; the other faults
 * need the throttle held low for 2 s.
 */

#include "debug.h"
#include "board.h"
#include "foc.h"
#include "foc_config.h"
#include "rc_input.h"
#include "telemetry.h"

#ifndef MOTOR_REVERSE
#define MOTOR_REVERSE        0
#endif

#define HARD_FAULT_CLEAR_MS  2000U
#define SOFT_FAULT_CLEAR_MS  500U
#define TELEMETRY_PERIOD_MS  200U
#define NTC_PERIOD_MS        100U
#define LED_SLOT_MS          125U      /* 16 slots = 2 s pattern */

/* why the chip restarted (debugger): RCC RSTSCKR bits 31..24,
 * 0x04 reset pin / debugger, 0x08 power-on or brown-out, 0x10 software,
 * 0x20 independent watchdog, 0x40 window watchdog */
volatile uint8_t reset_cause;
volatile foc_diag_t foc_diag;        /* refreshed every 100 ms for the debugger */

/* ------------------------------------------------------------------ LED */
static void led_init(void)
{
    GPIO_InitTypeDef g = {0};

    RCC_PB2PeriphClockCmd(RCC_PB2Periph_GPIOC, ENABLE);
    g.GPIO_Pin   = BOARD_LED_PIN;
    g.GPIO_Mode  = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_30MHz;
    GPIO_Init(BOARD_LED_PORT, &g);
}

static void led_set(uint8_t on)
{
    if (on) GPIO_SetBits(BOARD_LED_PORT, BOARD_LED_PIN);
    else    GPIO_ResetBits(BOARD_LED_PORT, BOARD_LED_PIN);
}

/* 16-bit pattern, one bit per 125 ms, MSB first */
static uint16_t led_pattern(uint8_t armed, uint8_t rc_ok, foc_state_t st, foc_fault_t f)
{
    if (st == FOC_FAULT)
    {
        /* f SHORT (125 ms) blinks then a pause */
        uint16_t p = 0;
        uint8_t i;
        for (i = 0; i < f && i < 7; i++)
        {
            p |= (uint16_t)(0x8000U >> (2U * i));
        }
        return p;
    }
    if (!rc_ok)  return 0xF000;                 /* one LONG (500 ms) blink per 2 s */
    if (!armed)  return 0xFF00;                 /* slow blink, 1 s on / 1 s off   */
    if (st == FOC_STOPPED) return 0xFFFF;       /* armed, idle: solid              */
    if (st == FOC_RUN)     return 0xAAAA;       /* running: 4 Hz                   */
    return 0xCCCC;                              /* starting: 2 Hz                  */
}

/* ---------------------------------------------------------------- beeps */
typedef struct { uint16_t f; uint16_t ms; } note_t;

static const note_t mel_power[] = { {1046, 120}, {0, 40}, {1318, 120}, {0, 40}, {1568, 180} };
static const note_t mel_armed[] = { {1568, 300} };
static const note_t mel_fail[]  = { {523, 600} };

static void play(const note_t *mel, uint8_t n)
{
#if BEEP_ENABLE
    uint8_t i;
    for (i = 0; i < n; i++)
    {
        if (mel[i].f == 0U)
        {
            Delay_Ms(mel[i].ms);
            continue;
        }
        foc_beep(mel[i].f, mel[i].ms);
        while (foc_beep_busy())
        {
            IWDG_ReloadCounter();          /* harmless before the watchdog is on */
            foc_slow_update();
        }
    }
#else
    (void)mel; (void)n;
#endif
}
#define PLAY(m) play((m), (uint8_t)(sizeof(m) / sizeof((m)[0])))

/* ------------------------------------------------------------------ NTC */
#if NTC_PRESENT
volatile int16_t board_temp_c = 25;   /* last NTC reading, for the debugger */

static int16_t ntc_to_celsius(uint16_t adc)
{
    static const uint16_t tab[] = BOARD_NTC_TABLE;
    const uint8_t n = sizeof(tab) / sizeof(tab[0]);
    uint8_t i;

    if (adc <= tab[0])     return BOARD_NTC_TABLE_T_MIN_C;
    if (adc >= tab[n - 1]) return (int16_t)(BOARD_NTC_TABLE_T_MIN_C + (n - 1) * BOARD_NTC_TABLE_STEP_C);
    for (i = 0; i < n - 1; i++)
    {
        if (adc < tab[i + 1])
        {
            uint16_t span = tab[i + 1] - tab[i];
            return (int16_t)(BOARD_NTC_TABLE_T_MIN_C + i * BOARD_NTC_TABLE_STEP_C
                             + ((uint32_t)(adc - tab[i]) * BOARD_NTC_TABLE_STEP_C) / span);
        }
    }
    return 0;
}
#endif

/* -------------------------------------------------------------- watchdog */
static void iwdg_init(void)
{
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(IWDG_Prescaler_32);      /* 128 kHz / 32 = 4 kHz */
    IWDG_SetReload(400);                       /* 100 ms               */
    IWDG_ReloadCounter();
    IWDG_Enable();
}

/* ------------------------------------------------------------ telemetry */
static void telemetry_line(uint8_t armed, uint8_t cells, int16_t temp_c)
{
    tel_puts("st=");    tel_put_uint(foc_state());
    tel_puts(" f=");    tel_put_uint(foc_fault());
    tel_puts(" arm=");  tel_put_uint(armed);
    tel_puts(" rc=");   tel_put_uint(rc_pulse_us());
    tel_puts(" thr=");  tel_put_uint(foc_throttle());
    tel_puts(" erpm="); tel_put_int(foc_erpm());
    tel_puts(" iq=");   tel_put_int(foc_iq_ma());
    tel_puts(" id=");   tel_put_int(foc_id_ma());
    tel_puts("mA V=");  tel_put_uint(foc_vbus_mv());
    tel_puts("mV ");    tel_put_uint(cells);
    tel_puts("S T=");   tel_put_int(temp_c);
    tel_puts("C ovr="); tel_put_uint(foc_diag.overrun);
    tel_puts(" isr=");  tel_put_uint(foc_diag.isr_max_ticks);
    tel_puts(" miss="); tel_put_uint(foc_diag.sample_miss);
    tel_puts(" flux="); tel_put_int(foc_diag.flux_err_q14);
    tel_puts("\r\n");
}

/* ------------------------------------------------------------------ main */
int main(void)
{
    uint8_t  armed = 0;
    uint8_t  cells = 0;
    uint32_t arm_start_ms = 0;
    uint32_t last_ms = 0, last_tel_ms = 0, last_ntc_ms = 0;
    int16_t  temp_c = 25;
    uint16_t vlimit = 1000, tlimit = 1000;
    uint16_t vbus;

    reset_cause = (uint8_t)(RCC->RSTSCKR >> 24);
    RCC_ClearFlag();

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_1);
    SystemCoreClockUpdate();
    Delay_Init();

    led_init();
    led_set(1);
    tel_init();

    if (foc_init())               /* starts the control loop, calibrates the shunt offset */
    {
        /* Control loop never ran, or the shunt samples would land at the
         * wrong instant: blink fast forever, never arm. */
        tel_puts("\r\nFATAL: control loop, ADC trigger or shunt zero self-test failed, trig B=");
        tel_put_uint(foc_trig_selftest[0]);
        tel_puts(" A=");
        tel_put_uint(foc_trig_selftest[1]);
        tel_puts(" zero B=");
        tel_put_uint(foc_zero_selftest[0]);
        tel_puts(" A=");
        tel_put_uint(foc_zero_selftest[1]);
        tel_puts("\r\n");
        while (1)
        {
            led_set(1); Delay_Ms(50);
            led_set(0); Delay_Ms(50);
        }
    }
    foc_set_direction(MOTOR_REVERSE);
    foc_get_diag((foc_diag_t *)&foc_diag);

    vbus  = foc_vbus_mv();
    cells = (uint8_t)((vbus + 2100U) / 4200U);
    if (cells < 1U) cells = 1U;
    if (cells > 6U) cells = 6U;

    PLAY(mel_power);
    if (foc_state() == FOC_FAULT)
    {
        PLAY(mel_fail);                    /* the beep itself tripped a protection */
    }

    rc_init();
    iwdg_init();
    led_set(0);

    tel_puts("\r\nCogless ESC FOC, CH32M007G8R6, sysclk=");
    tel_put_uint(SystemCoreClock);
    tel_puts(" offset="); tel_put_int(foc_diag.i_offset_lsb);
    tel_puts(" cells=");  tel_put_uint(cells);
    tel_puts("\r\n");

#if TEST_AUTORUN
    const uint32_t run_t0 = foc_millis();
    /* only after a real power-up: a debugger (re)connection resets the chip
     * without power-cycling it, the motor then stays still */
#if TEST_AUTORUN_ANY_RESET
    const uint8_t autorun_ok = 1U;
#else
    const uint8_t autorun_ok = (uint8_t)((reset_cause & 0x08U) != 0U);
#endif
#endif
    while (1)
    {
        uint32_t    now = foc_millis();
        uint16_t    thr;
        uint8_t     rc_ok;
        foc_state_t st;
        foc_fault_t f;

        rc_poll();
        if (now == last_ms)
        {
            continue;             /* 1 ms scheduler */
        }
        last_ms = now;
        IWDG_ReloadCounter();
        foc_slow_update();

#if TEST_AUTORUN
        rc_ok = autorun_ok;
        if (!autorun_ok || now - run_t0 < TEST_AUTORUN_DELAY_MS)
        {
            thr = 0;
        }
        else
        {
            uint32_t t = (now - run_t0 - TEST_AUTORUN_DELAY_MS) % (TEST_AUTORUN_ON_MS + TEST_AUTORUN_OFF_MS);
            thr = (t < TEST_AUTORUN_ON_MS) ? TEST_AUTORUN_THROTTLE : 0U;
        }
#else
        thr   = rc_throttle();
        rc_ok = rc_valid();
#endif
        st = foc_state();
        f  = foc_fault();

        /* ---- slow measurements and derating ---- */
        if (now - last_ntc_ms >= NTC_PERIOD_MS)
        {
            last_ntc_ms = now;
            vbus = foc_vbus_mv();
            foc_get_diag((foc_diag_t *)&foc_diag);
#if NTC_PRESENT
            temp_c = ntc_to_celsius(foc_ntc_raw());
            board_temp_c = temp_c;
#else
            temp_c = 25;                      /* no sensor fitted */
#endif
            if (temp_c >= TEMP_CUTOFF_C)
            {
                foc_raise_fault(FOC_FAULT_OVERTEMP);
                tlimit = 0;
            }
            else if (temp_c > TEMP_DERATE_START_C)
            {
                tlimit = (uint16_t)(1000 - ((temp_c - TEMP_DERATE_START_C) * 800)
                                            / (TEMP_CUTOFF_C - TEMP_DERATE_START_C));
            }
            else
            {
                tlimit = 1000;
            }

            {
                uint32_t cell_mv = vbus / cells;
                if (cell_mv < CELL_MV_CUTOFF && st != FOC_STOPPED && st != FOC_FAULT)
                {
                    foc_raise_fault(FOC_FAULT_UNDERVOLTAGE);
                    vlimit = 0;
                }
                else if (cell_mv < CELL_MV_WARN)
                {
                    vlimit = (uint16_t)(200 + ((cell_mv - CELL_MV_CUTOFF) * 800) / (CELL_MV_WARN - CELL_MV_CUTOFF));
                }
                else
                {
                    vlimit = 1000;
                }
            }
            foc_set_current_limit(vlimit < tlimit ? vlimit : tlimit);
        }

        /* ---- arming ---- */
        if (!rc_ok)
        {
            armed = 0;
            arm_start_ms = now;
            if (st != FOC_STOPPED && st != FOC_FAULT)
            {
                foc_set_throttle(0);
                foc_stop();               /* failsafe: coast */
            }
        }
        else if (!armed)
        {
            if (thr == 0U)
            {
                if (now - arm_start_ms >= RC_ARM_TIME_MS && foc_vbus_mv() >= VBUS_MIN_STARTUP_MV)
                {
                    armed = 1;
                    if (st == FOC_STOPPED) PLAY(mel_armed);
                }
            }
            else
            {
                arm_start_ms = now;
            }
        }

        /* ---- faults ---- */
        if (st == FOC_FAULT)
        {
            uint32_t hold = (f == FOC_FAULT_STALL || f == FOC_FAULT_DESYNC) ? SOFT_FAULT_CLEAR_MS : HARD_FAULT_CLEAR_MS;
            if (thr == 0U && rc_ok && now - foc_fault_time_ms() >= hold)
            {
                foc_clear_fault();
            }
        }
        /* ---- throttle ---- */
        else if (armed)
        {
            foc_set_throttle(thr);
            if (thr > 0U && st == FOC_STOPPED)
            {
                foc_start();
            }
        }
        else
        {
            foc_set_throttle(0);
        }

        /* ---- LED ---- */
        {
            uint16_t pat  = led_pattern(armed, rc_ok, st, f);
            uint8_t  slot = (uint8_t)((now / LED_SLOT_MS) & 15U);
            led_set((uint8_t)((pat >> (15U - slot)) & 1U));
        }

        /* ---- telemetry ---- */
        if (now - last_tel_ms >= TELEMETRY_PERIOD_MS)
        {
            last_tel_ms = now;
            telemetry_line(armed, cells, temp_c);
        }
    }
}
