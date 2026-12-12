/* SPDX-License-Identifier: GPL-3.0-only */
/* Control input on PA1: servo PWM edges time-stamped by EXTI, in microseconds in dma_buffer[]. */
#include "IO.h"

#include "board.h"
#include "common.h"
#include "dshot.h"
#include "functions.h"
#include "signal.h"
#include "targets.h"

char ic_timer_prescaler = CPU_FREQUENCY_MHZ - 1; // 1 us per count
uint32_t dma_buffer[64] = { 0 };
volatile char out_put = 0;
uint8_t buffer_padding = 7;

static volatile uint8_t ic_index;
static volatile uint8_t ic_armed;
static volatile uint8_t ic_done;
static uint16_t ic_last_cnt;
static uint32_t ic_half_us;
static uint16_t servo_hist[2];
static uint8_t servo_hist_n;

extern void transfercomplete(void);

void EXTI7_0_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));

void changeToOutput(void)
{
}

void changeToInput(void)
{
}

void receiveDshotDma(void)
{
    EXTI->INTENR = 0;
    ic_index = 0;
    ic_done = 0;
    ic_half_us = 0;
    ic_last_cnt = TIM2->CNT;
    out_put = 0;
    ic_armed = 1;
    EXTI->INTFR = BOARD_INPUT_EXTI_LINE;
    EXTI->INTENR = BOARD_INPUT_EXTI_LINE;
}

void sendDshotDma(void)
{
    // no bidirectional DShot on this pin: keep listening
    receiveDshotDma();
}

/* one edge per call, the line stays masked until the next 20 kHz tick */
void EXTI7_0_IRQHandler(void)
{
    uint16_t now = TIM2->CNT;

    EXTI->INTENR = 0;
    EXTI->INTFR = BOARD_INPUT_EXTI_LINE;
    if (!ic_armed) {
        return;
    }
    ic_half_us += (uint16_t)(now - ic_last_cnt);
    ic_last_cnt = now;
    if (ic_index < sizeof(dma_buffer) / sizeof(dma_buffer[0])) {
        dma_buffer[ic_index++] = ic_half_us >> 1;
    }
    if (ic_index >= buffersize) {
        ic_armed = 0;
        ic_done = 1;
    }
}

static uint16_t median3(uint16_t a, uint16_t b, uint16_t c)
{
    if (a > b) {
        uint16_t t = a;
        a = b;
        b = t;
    }
    if (b > c) {
        b = c;
    }
    return (a > b) ? a : b;
}

void m007_input_tick(void)
{
    if (ic_done) {
        ic_done = 0;
        if (servoPwm && inputSet && buffersize == 2 && !getInputPinState()) {
            // median of three: another interrupt can delay an edge
            uint16_t width = (uint16_t)(dma_buffer[1] - dma_buffer[0]);

            if (servo_hist_n >= 2) {
                dma_buffer[1] = dma_buffer[0] + median3(width, servo_hist[0], servo_hist[1]);
            } else {
                servo_hist_n++;
            }
            servo_hist[1] = servo_hist[0];
            servo_hist[0] = width;
        }
        transfercomplete();
        input_ready = 1;
    } else if (ic_armed && EXTI->INTENR == 0) {
        // edges seen while the line was masked are dropped
        EXTI->INTFR = BOARD_INPUT_EXTI_LINE;
        EXTI->INTENR = BOARD_INPUT_EXTI_LINE;
    }
}

uint8_t getInputPinState(void)
{
    return (INPUT_PIN_PORT->INDR & INPUT_PIN) != 0;
}

static void setInputMode(uint32_t mode, uint8_t level)
{
    uint32_t s = irq_lock();

    if (level) {
        INPUT_PIN_PORT->BSHR = INPUT_PIN;
    } else {
        INPUT_PIN_PORT->BCR = INPUT_PIN;
    }
    INPUT_PIN_PORT->CFGLR = (INPUT_PIN_PORT->CFGLR & ~(0xFu << 4)) | (mode << 4);
    irq_unlock(s);
}

void setInputPullDown(void)
{
    setInputMode(BOARD_MODE_PULL_IN, 0);
}

void setInputPullUp(void)
{
    setInputMode(BOARD_MODE_PULL_IN, 1);
}

void setInputPullNone(void)
{
    setInputMode(BOARD_MODE_FLOAT_IN, 0);
}

void setInputPolarityRising(void)
{
}

void enableHalfTransferInt(void)
{
}
