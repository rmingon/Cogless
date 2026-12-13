/* SPDX-License-Identifier: GPL-3.0-only OR LicenseRef-Cogless-Commercial
 * Copyright (c) 2026 Ronan Mingon */
#include "dshot_decode.h"

#define TOTAL (DSHOT_PRE + DSHOT_POST)
#define AT(i) \
    (buf[(i) < DSHOT_PRE ? (((i) + ring_pos) & (DSHOT_PRE - 1u)) : (i)] & DSHOT_PIN_MASK)

uint8_t dshotDecode(const uint8_t* buf, uint8_t ring_pos, uint16_t* frame)
{
    uint16_t i = DSHOT_PRE + 3u;
    uint16_t rise = 0;
    uint16_t value = 0;
    uint8_t lows = 0;
    uint8_t found = 0;
    uint8_t n;

    /* back to the first pulse: the one that follows an idle line */
    while (i > 0) {
        i--;
        if (AT(i)) {
            rise = i;
            found = 1;
            lows = 0;
        } else if (++lows >= DSHOT_IDLE) {
            break;
        }
    }
    if (!found || lows < DSHOT_IDLE) {
        return 0;
    }

    for (n = 0;; n++) {
        uint16_t next = rise + DSHOT_BIT_SAMPLES;

        if (next + 3u > TOTAL || !AT(rise + 1u)) {
            return 0;
        }
        value = (uint16_t)((value << 1) | (AT(rise + DSHOT_BIT_SAMPLES / 2u) ? 1u : 0u));
        if (n == 15u) {
            break;
        }
        /* next pulse, one sample early or late at most */
        if (!AT(next - 1u) && AT(next)) {
            rise = next;
        } else if (AT(next - 1u) && !AT(next - 2u)) {
            rise = next - 1u;
        } else if (!AT(next) && AT(next + 1u)) {
            rise = next + 1u;
        } else {
            return 0;
        }
    }
    /* no seventeenth pulse */
    for (i = rise + DSHOT_BIT_SAMPLES - 1u; i < rise + DSHOT_BIT_SAMPLES + 3u; i++) {
        if (AT(i)) {
            return 0;
        }
    }
    *frame = value;
    return 1;
}

uint8_t dshotCrcOk(uint16_t frame)
{
    uint16_t data = frame >> 4;

    return ((data ^ (data >> 4) ^ (data >> 8)) & 0x0Fu) == (frame & 0x0Fu);
}

/* line low for the last DSHOT_IDLE samples of the ring, ring_pos = next write */
uint8_t dshotRingIdle(const uint8_t* buf, uint8_t ring_pos)
{
    uint8_t n;

    for (n = 1; n <= DSHOT_IDLE; n++) {
        if (buf[(ring_pos - n) & (DSHOT_PRE - 1u)] & DSHOT_PIN_MASK) {
            return 0;
        }
    }
    return 1;
}

/* line high during the whole capture: a servo pulse, not a DShot frame */
uint8_t dshotHeldHigh(const uint8_t* buf)
{
    uint16_t i;

    for (i = DSHOT_PRE; i < TOTAL; i += DSHOT_BIT_SAMPLES) {
        if (!(buf[i] & DSHOT_PIN_MASK)) {
            return 0;
        }
    }
    return 1;
}
