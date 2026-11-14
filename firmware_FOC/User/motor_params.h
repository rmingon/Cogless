/* SPDX-License-Identifier: GPL-3.0-only OR LicenseRef-Cogless-Commercial
 * Copyright (c) 2026 Ronan Mingon */
/*
 * motor_params.h - electrical parameters of the connected motor.
 *
 * The FOC observer and the current regulators are tuned from these three
 * numbers. Measure them when possible: R and L phase-to-phase with an LCR
 * meter (then divide by two), the flux linkage from the no-load speed.
 * Defaults: EMAX RS2205 2300KV (measured 0.03 ohm phase-to-phase).
 */
#ifndef MOTOR_PARAMS_H
#define MOTOR_PARAMS_H

#include <stdint.h>

#define MOTOR_POLE_PAIRS         7U
#define MOTOR_KV_RPM_V           2300U
#define MOTOR_R_MOHM             15U      /* phase resistance = phase-to-phase / 2 */
/* Phase inductance = phase-to-phase / 2. Read on the board, 2026-11-13:
 * with one high side on for 96 to 108 timer ticks (2.0 to 2.25 us) between
 * the up-count and the down-count shunt samples, at 12.3 V, the phase
 * current rose by 4.6 to 4.9 A (m.al_up_x / al_dn_x): 3.3 to 4.0 uH. The
 * 8 uH used until then made the current loop 2.4 times too stiff and hid
 * how large the ripple of the measurement pattern is on this motor. */
#define MOTOR_L_UH               3U
/* Flux linkage read on the board, 2026-11-13: |v| / w with the current near
 * zero at about 30 000 eRPM gave 392 to 413 uWb on three runs (1.25 V of
 * commanded voltage for 3180 rad/s), against 342 uWb from the 2300 KV
 * label. With the label value the observer flux sat 25 % too high and the
 * DESYNC check tripped. Comment this line out to fall back on the KV. */
#define MOTOR_FLUX_NWB_MEASURED  400000ULL

/* Permanent-magnet flux linkage in nWb (1e-9 V.s per electrical rad/s),
 * peak phase value. From KV: lambda = 60 / (2 pi sqrt(3) KV pp).
 * Define MOTOR_FLUX_NWB_MEASURED to use a measured value instead. */
#ifdef MOTOR_FLUX_NWB_MEASURED
#define MOTOR_FLUX_NWB_VALUE     MOTOR_FLUX_NWB_MEASURED
#else
#define MOTOR_FLUX_NWB_VALUE     (5513288000ULL / (MOTOR_KV_RPM_V * MOTOR_POLE_PAIRS))
#endif
#define MOTOR_FLUX_NWB           ((uint32_t)MOTOR_FLUX_NWB_VALUE)

#if MOTOR_FLUX_NWB_VALUE < 20000 || MOTOR_FLUX_NWB_VALUE > 20000000
#error "MOTOR_FLUX_NWB out of the range the fixed-point scaling expects (20 uWb .. 20 mWb)"
#endif

#endif /* MOTOR_PARAMS_H */
