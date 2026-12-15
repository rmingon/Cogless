<h1 align="center">Cogless</h1>

<p align="center">
  <strong>A single-chip, open-source brushless ESC built around the WCH CH32M007.</strong><br>
  One RISC-V motor-control SoC, six MOSFETs, a handful of passives. Every design file public.
</p>

<p align="center">
  <img src="https://img.shields.io/badge/core-RISC--V%2048%20MHz-1f6feb" alt="RISC-V">
  <img src="https://img.shields.io/badge/input-2S%20to%204S%20LiPo-2ea043" alt="2S to 4S">
  <img src="https://img.shields.io/badge/throttle-servo%20PWM%2C%20DShot300%20option-2ea043" alt="Servo PWM, DShot300 as an option">
  <img src="https://img.shields.io/badge/PCB-4%20layers%2C%2045%C3%9740%20mm-6e7781" alt="PCB">
  <img src="https://img.shields.io/badge/EDA-KiCad%2010-orange" alt="KiCad 10">
  <img src="https://img.shields.io/badge/hardware-CERN--OHL--S%20v2-8250df" alt="CERN-OHL-S v2">
  <img src="https://img.shields.io/badge/firmware-GPL--3.0-8250df" alt="GPL-3.0">
  <img src="https://img.shields.io/badge/status-prototype-d29922" alt="Prototype">
</p>

<p align="center">
  <a href="https://certification.oshwa.org/fr000033.html">
    <picture>
      <source media="(prefers-color-scheme: dark)" srcset="docs/oshwa-certification-FR000033-white.svg">
      <img src="docs/oshwa-certification-FR000033.svg" alt="Certified open source hardware, OSHWA UID FR000033" height="56">
    </picture>
  </a>
</p>

<p align="center">
  <a href="https://www.tindie.com/products/rmingon/cogless-single-chip-open-source-brushless-esc/?ref=offsite_badges&utm_source=sellers_rmingon&utm_medium=badges&utm_campaign=badge_large"><img src="https://d2ss6ovg47m0r5.cloudfront.net/badges/tindie-larges.png" alt="I sell on Tindie" width="200" height="104"></a>
</p>

<p align="center">
  <img src="photo.jpg" alt="Assembled Cogless prototype with XT30, bulk capacitor and phase wires" height="420">
  <img src="3d.png" alt="Cogless 3D render" height="420">
</p>
<p align="center">
  <sub>Hand-built prototype and 3D render. On this board the orange wire repairs a torn-off SWIO programming pad.</sub>
</p>

<p align="center">
  <a href="https://www.youtube.com/shorts/2QtRYSxL8hg">
    <img src="https://img.youtube.com/vi/2QtRYSxL8hg/maxresdefault.jpg" alt="Cogless running a motor, video on YouTube" width="260">
  </a>
  <a href="https://www.youtube.com/shorts/hQFaziHegOI">
    <img src="https://img.youtube.com/vi/hQFaziHegOI/maxresdefault.jpg" alt="Cogless running a bigger motor at speed, video on YouTube" width="260">
  </a>
  <a href="https://www.youtube.com/shorts/pLVOrpbyplE">
    <img src="https://img.youtube.com/vi/pLVOrpbyplE/maxresdefault.jpg" alt="Cogless spinning a propeller on the bench, video on YouTube" width="260">
  </a><br>
  <sub>▶ Watch the board run a motor, then a bigger one at speed, then spin a propeller on the bench, on YouTube</sub>
</p>

---

## Contents

- [Overview](#overview)
- [What works today](#what-works-today)
- [Hardware](#hardware)
- [Firmware](#firmware)
- [Throttle input](#throttle-input)
- [Get one](#get-one)
- [Getting started](#getting-started)
- [Repository layout](#repository-layout)
- [Safety](#safety)
- [Contributing](#contributing)
- [License](#license)

## Overview

Most hobby ESCs are black boxes: closed firmware, undocumented hardware, and a microcontroller, gate driver and op-amps spread over a dozen chips. Cogless takes the opposite approach.

The **WCH CH32M007G8R6** integrates on a single die everything the brain of an ESC needs: a RISC-V core, a three-phase 48 V N+N gate pre-driver with bootstrap diodes, the high-voltage and logic regulators, a programmable-gain current amplifier, comparators wired to the PWM timer's emergency brake, and a 3 Msps ADC. The result is a complete motor controller with **one IC, six MOSFETs and a few passives** on a 45 × 40 mm board.

| | |
|---|---|
| **Control** | Sensorless six-step (trapezoidal) commutation on back-EMF. Sensorless field-oriented control as a second, experimental firmware |
| **Throttle** | Servo PWM, 1000 to 2000 µs. DShot300 as a build option, validated with the FOC firmware |
| **Start-up** | Automatic motor detection and tuning, stored in flash |
| **Protection** | Hardware over-current break, cycle-by-cycle current limit, voltage and thermal derating, signal-loss failsafe |
| **Openness** | KiCad sources, fabrication outputs and firmware, dual-licensed, OSHWA certified |

## What works today

Three firmwares run on the same board. The table gives the state of each on the bench.

| | [Six-step](firmware_sixstep/) | [FOC](firmware_FOC/) | [AM32 port](firmware_AM32/) |
|---|---|---|---|
| Role | Reference firmware, flashed on the boards sold | Experimental | Experimental |
| Motor drive | Runs motors on the bench, with and without a propeller | Unloaded motor only, up to 75 000 eRPM | Unloaded motor at 10 % throttle only |
| Servo PWM input | Validated | Validated | Written, not run |
| DShot300 input | Not validated: runs at steady throttle and on ramps, a throttle step stops or restarts the ESC | Validated | Runs a motor at 10 % throttle, not checked above |
| Motor auto-tune | Validated | No: motor parameters are compiled in | No: AM32 defaults are compiled in |
| Telemetry to the flight controller | Planned | Planned | Planned |

Still open: full-power characterisation under a propeller, and the FOC firmware under load.

## Hardware

### Specifications

| Parameter | Value |
|---|---|
| Controller | WCH CH32M007G8R6, QingKe RISC-V, 48 MHz, 62 KB flash, 8 KB RAM, SSOP-28 |
| Gate driver | Integrated three-phase N+N pre-driver, bootstrap diodes, up to 48 V |
| Power stage | 6 × AOD514 (30 V, 46 A, 5.9 mΩ), DPAK, thermal via arrays |
| Supply | 2S to 4S LiPo (6 V to 16.8 V), XT30 connector |
| Regulation | Internal high-voltage LDO and 5 V logic LDO, no external regulator |
| Current sense | 2 mΩ 2512 shunt, Kelvin-routed differential pair, internal PGA (× 16) |
| Voltage sense | Three phase back-EMF dividers and one battery divider, 33 kΩ / 8.2 kΩ (≈ 25 V full scale) |
| Temperature | 10 kΩ B3500 NTC (Cantherm CMFA103J3500HANT) against the low-side MOSFETs |
| Control input | 3-pin header (5 V, GND, signal): servo PWM or DShot300 |
| Debug | WCH 1-wire SDI (SWIO pad), WCH-LinkE |
| Indicator | Status LED |
| Board | 4 layers, 45 × 40 mm, KiCad 10 |

<p align="center">
  <img src="pcb.png" alt="PCB layout" width="720">
</p>

### Design notes

| Topic | Choice |
|---|---|
| **Current sensing** | The shunt is read differentially: both PGA inputs run as a Kelvin pair straight from the shunt pads, so gate-drive noise and power-trace drops stay out of the measurement. |
| **Hardware over-current** | The PGA output feeds an internal comparator wired to the timer's break input: the bridge shuts down without any software involvement. |
| **Gate safety** | All six MOSFETs have 100 kΩ gate pull-downs, the high sides referenced to their own phase node, so the bridge stays off while the driver powers up. |
| **Sensorless and encoder-ready** | The three phase dividers feed the ADC for back-EMF detection. The control header lands on an ADC-capable pin, ready for an analog encoder. |
| **Supply jumper JP1** | Shorts VHV to VCC12V and bypasses the internal high-voltage regulator, which needs more than 18 V. **JP1 must stay closed for every supported pack, 2S to 4S.** It is bridged by default. |

### Schematic

<p align="center">
  <img src="schematic.png" alt="Schematic" width="720">
</p>

The full KiCad project (schematic, routed board) and the fabrication outputs (BOM, placement, netlist, Gerber archive) are in [`hardware/`](hardware/).

## Firmware

| Firmware | Control | Notes |
|---|---|---|
| [`firmware_sixstep/`](firmware_sixstep/) ([README](firmware_sixstep/README.md)) | Six-step, back-EMF zero crossings | The reference. MounRiver Studio 2 project |
| [`firmware_FOC/`](firmware_FOC/) ([README](firmware_FOC/README.md)) | Field-oriented control, single shunt, flux observer | Sinusoidal drive from the same hardware. MounRiver Studio 2 project |
| [`firmware_AM32/`](firmware_AM32/) ([README](firmware_AM32/README.md)) | [AM32](https://github.com/am32-firmware/AM32) v2.22, back-EMF read by the ADC | Port of the open-source ESC firmware, built with `make`. GPL-3.0 only |

Each folder has its own README with the internals, the test modes and the bring-up notes. All three also build from the command line with the toolchain shipped with MounRiver Studio 2. The rest of this section describes the six-step firmware.

### Six-step features

| Feature | Description |
|---|---|
| Sensorless control | Centre-aligned PWM at 32 kHz (24 and 48 kHz selectable), 400 ns dead time, closed loop on back-EMF zero crossings |
| Back-EMF sensing | Floating phase sampled in the PWM off-time, against ground |
| Current sensing | Single shunt, differential PGA, sampled inside the high-side pulse |
| Motor auto-tune | Start current, noise floor, open-loop acceleration, hand-off speed, closed-loop acceleration. Runs at the first power-up, result kept in flash |
| Tones | Start-up and arming melodies, the motor itself is the speaker |
| Throttle input | Servo PWM. DShot300 is a build option, not validated with this firmware |

### Protections

| Protection | Behaviour |
|---|---|
| Hardware over-current | Comparator to timer break, outputs off immediately |
| Software over-current | Fault after three consecutive samples above the limit |
| Current limiting | Cycle-by-cycle peak limit and slow fold-back |
| Speed ceiling | Duty backed off at the highest speed the sampling can follow |
| Under-voltage | Cell count detected at arming, fold-back then cut-off per cell |
| Over-temperature | Board temperature read every 100 ms, derating from 80 °C, cut-off at 100 °C |
| Loss of signal | Throttle failsafe after 100 ms without a valid pulse or frame |
| Desynchronisation and stall | Outputs off, automatic restart at zero throttle |
| Watchdog | Independent watchdog, 100 ms |

### Current limitations

| Limitation | Detail |
|---|---|
| Speed ceiling | About 80 000 eRPM at 32 kHz (≈ 11 400 rpm on a 14-pole motor), 120 000 eRPM at 48 kHz, duty limited to about 83 % at 48 kHz |
| Load validation | Full-power behaviour under a propeller is still being characterised |
| No telemetry | The ESC does not report back to the flight controller yet. Debug telemetry goes through the WCH-LinkE |

## Throttle input

The signal pin of the control header (J2.3) takes one of two protocols.

| Protocol | How it is read | Selection |
|---|---|---|
| Servo PWM, 1000 to 2000 µs | Both edges time-stamped by an interrupt. 1050 µs or less is zero and arms the ESC, 1950 µs or more is full throttle | Default in the six-step and FOC firmwares |
| DShot300 | The pin has no timer capture, so the line is sampled at 2 MHz by DMA into a ring, and the frame is decoded and CRC-checked in software. Values 48 to 2047 are the throttle, 0 and the commands read as zero | Build option `RC_INPUT_DSHOT300` in the six-step and FOC firmwares |

The AM32 port detects the protocol by itself. The six-step and FOC firmwares arm after one second at zero throttle and stop the motor when the signal is missing for 100 ms. Bidirectional DShot, DShot150 and DShot600 are not supported.

DShot300 on the bench, with one frame per millisecond and an unloaded motor:

- **FOC firmware**: 60 s at 62 000 eRPM with no fault, no lost control tick and no wrong value accepted. About 1 % of the frames are rejected by the CRC check.
- **Six-step firmware**: the frames are decoded (one rejected out of 25 000) and the motor follows ramps to 30 % throttle. A step from zero to 20 % stopped or restarted the ESC three times out of three, where the same step passes in servo PWM. The cause is not found: use servo PWM with this firmware.
- **AM32 port**: the port selects DShot, arms and reads the exact value. The motor starts and runs at 10 % throttle with no rejected frame, and stops when the signal is cut. Nothing is established above 10 %.

[`throttle_tester/`](throttle_tester/) is an Arduino Uno sketch that generates either signal on the bench, with a throttle limit, ramps, staircases and a failsafe test.

## Get one

Assembled and tested boards are available on **[Tindie](https://www.tindie.com/products/rmingon/cogless-single-chip-open-source-brushless-esc/)**, built in small batches: XT30 connector soldered, six-step firmware flashed, 470 µF bulk capacitor supplied loose. Motor wires are not included. When a batch is sold out, join the waitlist on the listing to be notified.

You can also build your own: the Gerbers, BOM and placement files are in [`hardware/`](hardware/).

## Getting started

| Step | Action |
|---|---|
| 1 | Order the board from the files in [`hardware/production/`](hardware/production/), or build it from the KiCad sources. |
| 2 | Check that **JP1 is closed**. |
| 3 | Open [`firmware_sixstep/`](firmware_sixstep/) in MounRiver Studio 2, build, and flash through a WCH-LinkE on SWIO, GND and 5 V. |
| 4 | First power-up on a current-limited supply, motor fixed, **no propeller**. The ESC beeps, then tunes itself to the motor: the motor turns on its own for a few seconds. |
| 5 | Connect a servo tester or a receiver to the control header (servo PWM, 1000 to 2000 µs). Hold zero throttle for one second to arm. |
| 6 | Adjust the limits in [`motor_config.h`](firmware_sixstep/User/motor_config.h) to your motor and pack. |

## Repository layout

| Path | Content |
|---|---|
| [`hardware/`](hardware/) | KiCad 10 project: schematic, PCB |
| [`hardware/production/`](hardware/production/) | Fabrication outputs: BOM, placement, netlist, Gerber archive |
| [`firmware_sixstep/`](firmware_sixstep/) | Six-step firmware, sources in `User/` |
| [`firmware_FOC/`](firmware_FOC/) | FOC firmware, sources in `User/` |
| [`firmware_AM32/`](firmware_AM32/) | AM32 port, GPL-3.0 only |
| [`throttle_tester/`](throttle_tester/) | Arduino Uno bench throttle source (PlatformIO): servo PWM or DShot300 |
| [`LICENSE-HARDWARE`](LICENSE-HARDWARE) | CERN-OHL-S v2 |
| [`LICENSE-FIRMWARE`](LICENSE-FIRMWARE) | GPL-3.0 |
| [`LICENSE-COMMERCIAL.md`](LICENSE-COMMERCIAL.md) | Commercial licensing |
| [`docs/`](docs/) | OSHWA certification mark (FR000033) |

The CH32M007 datasheet and reference manual are available from [WCH](https://www.wch-ic.com/products/CH32M007.html).

## Safety

> **Warning.** This is a power-electronics project. LiPo batteries and spinning motors can cause fire and serious injury. Always start on a current-limited supply, keep propellers off during bring-up and auto-tune, and never leave a first power-up unattended. You build and use this design at your own risk.

## Contributing

Issues and pull requests are welcome: layout review, firmware improvements, bring-up reports, or photos of your build. If you spin a variant (higher-voltage MOSFETs, other connectors), open a discussion first: the goal is a family of small, hackable ESCs.

Because Cogless is dual-licensed, a contribution can only be merged if you agree that it may also be distributed under the commercial licence. You keep the copyright of your contribution.

## License

Cogless is **dual-licensed**: open source under strong copyleft licences, or under a commercial licence.

Cogless is [certified open source hardware](https://certification.oshwa.org/fr000033.html) by the Open Source Hardware Association, UID **FR000033**.

| Part | Open-source licence |
|---|---|
| **Hardware**: everything under [`hardware/`](hardware/) | [CERN-OHL-S v2](LICENSE-HARDWARE) |
| **Firmware**: the files written for Cogless, marked with the Cogless SPDX header | [GPL-3.0-only](LICENSE-FIRMWARE) |
| **AM32 port**: everything under [`firmware_AM32/`](firmware_AM32/), except the WCH SDK files | [GPL-3.0-only](firmware_AM32/LICENSE), no commercial licence |

| You want to | Licence |
|---|---|
| Use, study, modify, build or sell Cogless, and publish your modified design files and firmware under the same licences | Open source, free of charge |
| Ship a product based on Cogless without publishing your changes, or combine the firmware with proprietary code | [Commercial licence](LICENSE-COMMERCIAL.md) |

**Third-party files.** The WCH SDK files in the `Core/`, `Peripheral/`, `Startup/` and `Debug/` folders of `firmware_sixstep/` and `firmware_FOC/`, and the `system_ch32v00X.*`, `ch32v00X_it.*` and `ch32v00X_conf.h` files in `User/`, are copyright Nanjing Qinheng Microelectronics (WCH) and remain under WCH's own terms. They are not covered by the Cogless licences.

**AM32 port.** [`firmware_AM32/`](firmware_AM32/) is a derivative of [AM32](https://github.com/am32-firmware/AM32), copyright its contributors. Apart from the WCH SDK files in `Mcu/m007/`, the whole folder, including the files written for Cogless, is available under GPL-3.0 only. The commercial licence does not apply to it.

<p align="center"><sub>Copyright © 2026 Ronan Mingon</sub></p>
