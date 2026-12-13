/* SPDX-License-Identifier: GPL-3.0-only OR LicenseRef-Cogless-Commercial
 * Copyright (c) 2026 Ronan Mingon */
/* DShot300 frame from line samples: 8 samples per bit, 3 high for a 0, 6 for a 1. */
#ifndef DSHOT_DECODE_H_
#define DSHOT_DECODE_H_

#include <stdint.h>

#define DSHOT_SAMPLE_TICKS 20u /* 48 MHz / 20 = 2.4 MHz */
#define DSHOT_BIT_SAMPLES 8u
#define DSHOT_PRE 128u /* ring of samples kept before the edge interrupt, power of two */
#define DSHOT_POST 144u /* samples taken after it */
#define DSHOT_IDLE 10u /* low samples in a row: never inside a frame */
#define DSHOT_PIN_MASK 0x02u /* PA1 */

/* buf: DSHOT_PRE ring samples, oldest at ring_pos, then DSHOT_POST samples */
uint8_t dshotDecode(const uint8_t* buf, uint8_t ring_pos, uint16_t* frame);
uint8_t dshotCrcOk(uint16_t frame);
uint8_t dshotRingIdle(const uint8_t* buf, uint8_t ring_pos);
uint8_t dshotHeldHigh(const uint8_t* buf);

#endif /* DSHOT_DECODE_H_ */
