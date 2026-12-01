/* SPDX-License-Identifier: GPL-3.0-only OR LicenseRef-Cogless-Commercial
 * Copyright (c) 2026 Ronan Mingon */
/*
 * motor_params.h - electrical parameters of the connected motor.
 *
 * The observer and the current regulators are tuned from these numbers.
 * R and L are per phase (phase-to-phase / 2).
 * Values: A2212/10T 1400KV (12N14P).
 * EMAX RS2205 2300KV: KV 2300, R 15 mohm, L 3 uH, flux 400 000 nWb.
 */
#ifndef MOTOR_PARAMS_H
#define MOTOR_PARAMS_H

#include <stdint.h>

#define MOTOR_POLE_PAIRS         7U
#define MOTOR_KV_RPM_V           1400U
/* as the controller sees it (winding + MOSFETs + traces): slope of the d
 * voltage against the d current, locked rotor (FOC_PROBE_ALIGN_MV) */
#define MOTOR_R_MOHM             40U
/* sets the current-loop gain: too high makes the loop too stiff, too low
 * only slower. From the ripple between the two shunt samples in ALIGN
 * (m.al_up_e, m.al_dn_e): L = Vbus dt / (1.5 di). */
#define MOTOR_L_UH               3U
/* flux linkage read on the board: (vq - R iq) / w at speed (m.run_vq_mv,
 * m.run_iq_ma, m.run_omega_q16). Comment out to derive it from the KV. */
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
