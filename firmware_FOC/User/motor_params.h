/* SPDX-License-Identifier: GPL-3.0-only OR LicenseRef-Cogless-Commercial
 * Copyright (c) 2026 Ronan Mingon */
/*
 * motor_params.h - electrical parameters of the connected motor.
 *
 * The FOC observer and the current regulators are tuned from these three
 * numbers. Measure them when possible: R and L phase-to-phase with an LCR
 * meter (then divide by two), the flux linkage from the no-load speed.
 * Values below: A2212/10T 1400KV (12N14P), read on the board on 2026-12-01
 * (12.5 V supply, no load, see each value).
 * EMAX RS2205 2300KV, measured 2026-11-13: KV 2300, R 15 mohm (0.03 ohm
 * phase-to-phase), L 3 uH (3.3 to 4.0 uH read on the board, 8 uH made the
 * current loop 2.4 times too stiff), flux 400 000 nWb (392 to 413 uWb read
 * at 30 000 eRPM, against 342 uWb from the KV label).
 */
#ifndef MOTOR_PARAMS_H
#define MOTOR_PARAMS_H

#include <stdint.h>

#define MOTOR_POLE_PAIRS         7U
#define MOTOR_KV_RPM_V           1400U
/* Phase resistance as the controller sees it (winding + MOSFETs + traces):
 * ALIGN held 3.9 A with 97 mV on the d axis (m.al_iu, m.al_vd), dead-time
 * loss included, so 25 mohm is an upper bound. 50 mohm (first guess) made
 * the observer speed wander during the forced ramp. */
#define MOTOR_R_MOHM             25U
/* Phase inductance = phase-to-phase / 2. It sets the current-loop gain: a
 * value above the real one makes the loop too stiff (unreliable start), a
 * value below only makes it slower. In ALIGN the phase current rose by
 * 4.9 A between the up-count and the down-count shunt samples of the
 * one-high-side vector (m.al_up_e 1386, m.al_dn_e 6287 mA), the same as on
 * the RS2205: 3.3 to 4.0 uH with L = Vbus dt / (1.5 di). */
#define MOTOR_L_UH               3U
/* Flux linkage read on the board: (vq - R iq) / w at speed, once the d
 * voltage sits near zero (m.run_vq_mv, m.run_iq_ma, m.run_omega_q16):
 * 4330 mV and 1.25 A at 59 100 eRPM, 5388 mV and 1.73 A at 73 600 eRPM,
 * both 694 uWb, against 563 uWb from the 1400 KV label (the RS2205 read
 * 17 % above its label too). Comment this line out to fall back on the KV. */
#define MOTOR_FLUX_NWB_MEASURED  694000ULL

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
