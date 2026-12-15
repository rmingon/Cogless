/* SPDX-License-Identifier: GPL-3.0-only OR LicenseRef-Cogless-Commercial
 * Copyright (c) 2026 Ronan Mingon */
/*
 * Cogless throttle tester: servo PWM generator for firmware_sixstep bench tests.
 *
 * The pulse is produced in hardware by Timer1 (fast PWM, 0.5 us resolution)
 * on D9, so serial traffic never jitters it. Output starts at 1000 us (zero
 * throttle) and every throttle setting is capped by a limit (30 % at boot).
 *
 * Built with -DDSHOT300 (env uno_dshot), D9 carries DShot300 frames instead,
 * one per FRAME_US, bit-banged from the Timer1 interrupt. The commands and
 * the internal 1000..2000 us scale are the same: 1050 us or less is sent as
 * 0 (motor stop), 1050..1950 us as 48..2047.
 *
 * Wiring: D9 -> ESC J2 signal, GND -> ESC J2 GND. Leave the J2 5 V pin
 * unconnected (the ESC drives it from its own regulator).
 * Optional: potentiometer wiper on A0 (ends on 5 V and GND),
 *           stop button between D2 and GND.
 *
 * Mapping (firmware_sixstep rc_input.h): <= 1050 us is throttle 0 and the
 * arming level, >= 1950 us is 100 %, linear in between. Zero is sent as
 * 1000 us. The ESC arms after 1 s at zero and stops, then disarms, when no
 * pulse arrives for 100 ms.
 */
#include <Arduino.h>
#include <stdlib.h>
#include <util/atomic.h>

#ifndef FRAME_US
#ifdef DSHOT300
#define FRAME_US 1000U            /* 1 kHz */
#else
#define FRAME_US 20000U           /* 50 Hz */
#endif
#endif

#define PIN_OUT   9               /* OC1A, fixed by the hardware timer */
#define PIN_POT   A0
#define PIN_STOP  2
#define PIN_LED   LED_BUILTIN

#define US_ZERO   1000U
#define US_LOW    1050U           /* ESC: at or below is throttle 0 */
#define US_HIGH   1950U           /* ESC: at or above is 100 %      */

#define LIMIT_BOOT_PM   300U      /* throttle cap at boot, per mille */
#define POT_ZERO_PM     20U       /* pot below this reads as zero    */
#define POT_PERIOD_MS   10U
#define POT_PRINT_MS    250U

#ifdef DSHOT300
#if FRAME_US < 250U || FRAME_US > 32000U
#error "FRAME_US must be 250..32000 (a frame lasts 53 us, 16-bit timer at 0.5 us)"
#endif
#elif FRAME_US < 2500U || FRAME_US > 32000U
#error "FRAME_US must be 2500..32000 (pulse up to 2 ms, 16-bit timer at 0.5 us)"
#endif

enum Mode { MODE_HOLD, MODE_RAMP, MODE_STAIRS, MODE_POT };

static Mode     mode        = MODE_HOLD;
static uint16_t limit_pm    = LIMIT_BOOT_PM;
static uint16_t out_us      = US_ZERO;
static volatile bool signal_on = true;

static uint16_t ramp_from_us, ramp_to_us;
static uint32_t ramp_t0, ramp_ms;

static uint16_t stair_step_pm, stair_level_pm;
static uint32_t stair_hold_ms, stair_t0;

static bool     pot_ready;
static uint16_t pot_filt;         /* ADC x 16 */
static uint16_t pot_printed_us;
static uint32_t pot_t, pot_print_t;

static char     line[32];
static uint8_t  line_len;
static char     last_c;

/* ---------------------------------------------------------------- output */

static uint16_t pm_to_us(uint16_t pm)
{
    if (pm == 0) return US_ZERO;
    if (pm > 1000) pm = 1000;
    return (uint16_t)(US_LOW + ((uint32_t)pm * (US_HIGH - US_LOW) + 500U) / 1000U);
}

static uint16_t us_to_pm(uint16_t us)
{
    if (us <= US_LOW) return 0;
    if (us >= US_HIGH) return 1000;
    return (uint16_t)(((uint32_t)(us - US_LOW) * 1000U + (US_HIGH - US_LOW) / 2U)
                      / (US_HIGH - US_LOW));
}

static uint16_t limit_us(void) { return pm_to_us(limit_pm); }

#ifdef DSHOT300

static volatile uint16_t dshot_frame;     /* value, telemetry bit, checksum */

static uint16_t us_to_dshot(uint16_t us)
{
    if (us <= US_LOW) return 0;
    if (us >= US_HIGH) return 2047;
    return (uint16_t)(48U + ((uint32_t)(us - US_LOW) * 1999U + (US_HIGH - US_LOW) / 2U)
                            / (US_HIGH - US_LOW));
}

static void write_pulse(uint16_t us)
{
    uint16_t v = (uint16_t)(us_to_dshot(us) << 1);          /* telemetry bit 0 */
    uint16_t f = (uint16_t)((v << 4) | ((v ^ (v >> 4) ^ (v >> 8)) & 0x0FU));
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { dshot_frame = f; }
}

/* 16 bits, MSB first, interrupts off. Cycle counted at 16 MHz: bit 53 cycles
 * (3.31 us), high 20 cycles (1.25 us) for a 0 and 40 cycles (2.5 us) for a 1. */
static void dshot_send(uint16_t frame)
{
    uint8_t bits = 16, d = 0;
    asm volatile(
        "1:  sbi  %[port], %[pin]  \n"    /* high at cycle 0            */
        "    lsl  %A[f]            \n"
        "    rol  %B[f]            \n"
        "    brcs 2f               \n"
        "    ldi  %[d], 5          \n"    /* bit 0: cycle 3, wait 15    */
        "5:  dec  %[d]             \n"
        "    brne 5b               \n"
        "    cbi  %[port], %[pin]  \n"    /* low at cycle 20            */
        "    ldi  %[d], 6          \n"    /* wait 20                    */
        "6:  dec  %[d]             \n"
        "    brne 6b               \n"
        "    rjmp .+0              \n"
        "    rjmp 3f               \n"
        "2:  ldi  %[d], 11         \n"    /* bit 1: cycle 4, wait 34    */
        "7:  dec  %[d]             \n"
        "    brne 7b               \n"
        "    nop                   \n"
        "    cbi  %[port], %[pin]  \n"    /* low at cycle 40            */
        "    rjmp .+0              \n"
        "3:  dec  %[n]             \n"    /* cycle 42                   */
        "    breq 4f               \n"
        "    rjmp .+0              \n"
        "    rjmp .+0              \n"
        "    nop                   \n"
        "    rjmp 1b               \n"    /* next high at cycle 53      */
        "4:                        \n"
        : [f] "+r" (frame), [n] "+r" (bits), [d] "+d" (d)
        : [port] "I" (_SFR_IO_ADDR(PORTB)), [pin] "I" (PORTB1));
}

ISR(TIMER1_COMPA_vect)
{
    if (signal_on) dshot_send(dshot_frame);
}

#else

static void write_pulse(uint16_t us)
{
    /* OCR1A is double-buffered in mode 14: the new width starts on the next
     * frame, never in the middle of a pulse. */
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { OCR1A = (uint16_t)(us * 2U - 1U); }
}

#endif

static void set_us(uint16_t us)
{
    if (us < US_ZERO) us = US_ZERO;
    if (us > limit_us()) us = limit_us();
    out_us = us;
    write_pulse(us);
    digitalWrite(PIN_LED, us > US_LOW ? HIGH : LOW);
}

static void signal_enable(bool on)
{
#ifndef DSHOT300
    if (on) TCCR1A |= _BV(COM1A1);        /* D9 driven by the timer        */
    else    TCCR1A &= ~_BV(COM1A1);       /* D9 back to PORTB1 = low       */
#endif
    signal_on = on;
}

static void timer_init(void)
{
    digitalWrite(PIN_OUT, LOW);
    pinMode(PIN_OUT, OUTPUT);
    write_pulse(US_ZERO);
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        TCCR1A = 0;
        TCCR1B = 0;
        TCNT1  = 0;
#ifdef DSHOT300
        OCR1A  = (uint16_t)(FRAME_US * 2U - 1U);   /* frame period         */
        TIMSK1 = _BV(OCIE1A);
        TCCR1B = _BV(WGM12) | _BV(CS11);           /* CTC, 16 MHz / 8      */
#else
        ICR1   = (uint16_t)(FRAME_US * 2U - 1U);   /* frame period         */
        OCR1A  = (uint16_t)(US_ZERO * 2U - 1U);
        TCCR1A = _BV(COM1A1) | _BV(WGM11);         /* fast PWM, TOP = ICR1 */
        TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11); /* 16 MHz / 8        */
#endif
    }
}

/* --------------------------------------------------------------- reports */

static void print_out(const __FlashStringHelper *tag)
{
    Serial.print(tag);
    Serial.print(F(" "));
#ifdef DSHOT300
    Serial.print(F("dshot "));
    Serial.print(us_to_dshot(out_us));
    Serial.print(F("  "));
#else
    Serial.print(out_us);
    Serial.print(F(" us  "));
#endif
    uint16_t pm = us_to_pm(out_us);
    Serial.print(pm / 10);
    Serial.print('.');
    Serial.print(pm % 10);
    Serial.println(F(" %"));
}

static void print_pm(uint16_t pm)
{
    Serial.print(pm / 10);
    Serial.print('.');
    Serial.print(pm % 10);
    Serial.print(F(" %"));
}

static void help(void)
{
    Serial.println(F(
        "\nCogless throttle tester, D9 -> ESC J2 signal, GND -> J2 GND\n"
        "  t <pct>          throttle in %, e.g. t 12.5\n"
        "  u <us>           raw pulse, 1000..2000 us\n"
        "  r <pct> <ms>     ramp from the current throttle\n"
        "  e [step] [ms]    staircase: step % (5) held ms (2000) up to the limit, then stop\n"
        "  p                follow the pot on A0 (full travel = limit), starts at zero only\n"
        "  l <pct>          throttle limit, 30 % at boot\n"
        "  f                failsafe test: cut the signal (ESC must stop), f again: zero throttle\n"
        "  s, 0 or Enter    stop (zero throttle); D2 to GND does the same\n"
        "  ?                this help and the status\n"
        "Arming: the ESC needs 1 s at zero after power-up or a failsafe."));
}

static void status(void)
{
    Serial.print(F("limit "));
    print_pm(limit_pm);
    Serial.print(F("  frame "));
    Serial.print(FRAME_US);
#ifdef DSHOT300
    Serial.print(F(" us  DShot300  signal "));
#else
    Serial.print(F(" us  servo PWM  signal "));
#endif
    Serial.println(signal_on ? F("on") : F("CUT"));
    print_out(F("out"));
}

/* -------------------------------------------------------------- commands */

static void stop(const __FlashStringHelper *why)
{
    mode = MODE_HOLD;
    set_us(US_ZERO);
    Serial.print(F("STOP ("));
    Serial.print(why);
    Serial.println(F(")"));
}

/* "12.5" -> 125, -1 on error. */
static int16_t parse_pm(const char *s)
{
    char *end;
    double v = strtod(s, &end);
    if (end == s || v < 0.0 || v > 100.0) return -1;
    return (int16_t)(v * 10.0 + 0.5);
}

static const char *skip_ws(const char *s)
{
    while (*s == ' ' || *s == '\t') s++;
    return s;
}

static void exec(char *cmd)
{
    const char *arg = skip_ws(cmd + 1);
    char c = cmd[0];

    if (c == '?') { help(); status(); return; }

    if (c == 'l')
    {
        int16_t pm = parse_pm(arg);
        if (pm < 0) { Serial.println(F("l <0..100>")); return; }
        limit_pm = (uint16_t)pm;
        Serial.print(F("limit "));
        print_pm(limit_pm);
        Serial.println();
        if (out_us > limit_us()) { set_us(limit_us()); print_out(F("clamped")); }
        return;
    }

    if (c == 'f')
    {
        if (signal_on)
        {
            mode = MODE_HOLD;
            set_us(US_ZERO);
            signal_enable(false);
            Serial.println(F("signal CUT: the ESC must stop and disarm within 100 ms"));
        }
        else
        {
            set_us(US_ZERO);
            signal_enable(true);
            Serial.println(F("signal back at zero throttle, the ESC re-arms after 1 s"));
        }
        return;
    }

    if (c == 's' || (c == '0' && *skip_ws(cmd + 1) == '\0')) { stop(F("command")); return; }

    if (!signal_on) { Serial.println(F("signal is cut, send f first")); return; }

    if (c == 't')
    {
        int16_t pm = parse_pm(arg);
        if (pm < 0) { Serial.println(F("t <0..100>")); return; }
        mode = MODE_HOLD;
        set_us(pm_to_us((uint16_t)pm));
        print_out(pm_to_us((uint16_t)pm) > out_us ? F("capped") : F("out"));
        return;
    }

    if (c == 'u')
    {
        long us = atol(arg);
        if (us < US_ZERO || us > 2000) { Serial.println(F("u <1000..2000>")); return; }
        mode = MODE_HOLD;
        set_us((uint16_t)us);
        print_out((uint16_t)us > out_us ? F("capped") : F("out"));
        return;
    }

    if (c == 'r')
    {
        char *end;
        double v = strtod(arg, &end);
        long ms = atol(end);
        if (end == arg || v < 0.0 || v > 100.0 || ms < 0)
        {
            Serial.println(F("r <pct> <ms>"));
            return;
        }
        ramp_from_us = out_us;
        ramp_to_us   = pm_to_us((uint16_t)(v * 10.0 + 0.5));
        if (ramp_to_us > limit_us()) ramp_to_us = limit_us();
        ramp_ms      = (uint32_t)ms;
        ramp_t0      = millis();
        mode         = MODE_RAMP;
        Serial.print(F("ramp to "));
        Serial.print(ramp_to_us);
        Serial.print(F(" us in "));
        Serial.print(ramp_ms);
        Serial.println(F(" ms"));
        return;
    }

    if (c == 'e')
    {
        char *end;
        double step = strtod(arg, &end);
        if (end == arg) step = 5.0;
        long hold = atol(end);
        if (hold <= 0) hold = 2000;
        if (step < 0.1 || step > 100.0) { Serial.println(F("e [step %] [hold ms]")); return; }
        stair_step_pm  = (uint16_t)(step * 10.0 + 0.5);
        stair_hold_ms  = (uint32_t)hold;
        stair_level_pm = stair_step_pm < limit_pm ? stair_step_pm : limit_pm;
        if (stair_level_pm == 0) { Serial.println(F("limit is 0")); return; }
        stair_t0 = millis();
        mode     = MODE_STAIRS;
        set_us(pm_to_us(stair_level_pm));
        print_out(F("stair"));
        return;
    }

    if (c == 'p')
    {
        mode = MODE_POT;
        pot_ready = false;
        pot_filt = (uint16_t)(analogRead(PIN_POT) << 4);
        pot_printed_us = 0;
        set_us(US_ZERO);
        Serial.println(F("pot mode: turn the pot to zero to start, any command leaves it"));
        return;
    }

    Serial.println(F("unknown command, ? for help"));
}

static void serial_poll(void)
{
    while (Serial.available() > 0)
    {
        char c = (char)Serial.read();
        bool lf_after_cr = (c == '\n' && last_c == '\r');
        last_c = c;

        if (c == '\r' || c == '\n')
        {
            if (lf_after_cr) continue;
            if (line_len == 0) { stop(F("Enter")); continue; }
            line[line_len] = '\0';
            line_len = 0;
            char *cmd = (char *)skip_ws(line);
            if (*cmd == '\0') { stop(F("Enter")); continue; }
            exec(cmd);
            continue;
        }
        if (line_len < sizeof(line) - 1) line[line_len++] = c;
    }
}

/* ----------------------------------------------------------------- modes */

static void run_ramp(void)
{
    uint32_t dt = millis() - ramp_t0;
    if (dt >= ramp_ms)
    {
        set_us(ramp_to_us);
        mode = MODE_HOLD;
        print_out(F("ramp done"));
        return;
    }
    int32_t span = (int32_t)ramp_to_us - (int32_t)ramp_from_us;
    set_us((uint16_t)((int32_t)ramp_from_us + span * (int32_t)dt / (int32_t)ramp_ms));
}

static void run_stairs(void)
{
    if (millis() - stair_t0 < stair_hold_ms) return;
    if (stair_level_pm >= limit_pm) { stop(F("staircase done")); return; }
    stair_level_pm += stair_step_pm;
    if (stair_level_pm > limit_pm) stair_level_pm = limit_pm;
    stair_t0 = millis();
    set_us(pm_to_us(stair_level_pm));
    print_out(F("stair"));
}

static void run_pot(void)
{
    uint32_t now = millis();
    if (now - pot_t < POT_PERIOD_MS) return;
    pot_t = now;

    pot_filt += (uint16_t)(((int16_t)(analogRead(PIN_POT) << 4) - (int16_t)pot_filt) >> 2);
    uint16_t pm = (uint16_t)((uint32_t)(pot_filt >> 4) * 1000U / 1023U);

    if (!pot_ready)
    {
        if (pm > POT_ZERO_PM) return;
        pot_ready = true;
        Serial.println(F("pot at zero, following"));
    }

    /* full pot travel spans 0..limit, with a dead band at the bottom */
    uint16_t thr = pm <= POT_ZERO_PM ? 0
                 : (uint16_t)((uint32_t)(pm - POT_ZERO_PM) * limit_pm / (1000U - POT_ZERO_PM));
    set_us(pm_to_us(thr));

    if (now - pot_print_t >= POT_PRINT_MS && out_us != pot_printed_us)
    {
        pot_print_t = now;
        pot_printed_us = out_us;
        print_out(F("pot"));
    }
}

/* ------------------------------------------------------------------ main */

static bool stop_btn_prev;

void setup(void)
{
    timer_init();                         /* 1000 us before anything else */
    pinMode(PIN_LED, OUTPUT);
    pinMode(PIN_STOP, INPUT_PULLUP);
    Serial.begin(115200);
    help();
    status();
}

void loop(void)
{
    bool btn = digitalRead(PIN_STOP) == LOW;
    if (btn && !stop_btn_prev) stop(F("button"));
    stop_btn_prev = btn;
    if (btn) { if (out_us != US_ZERO) set_us(US_ZERO); mode = MODE_HOLD; }

    serial_poll();

    switch (mode)
    {
    case MODE_RAMP:   run_ramp();   break;
    case MODE_STAIRS: run_stairs(); break;
    case MODE_POT:    run_pot();    break;
    default:          break;
    }
}
