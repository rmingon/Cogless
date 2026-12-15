# AM32 port for the Cogless ESC (CH32M007G8R6)

Experimental port of [AM32](https://github.com/am32-firmware/AM32) to the Cogless board.

**Status: it starts and runs an unloaded motor at low throttle, with DShot300 on the input.** That is all that is checked: 10 % throttle on a lab supply. Servo PWM, higher speeds, loads and propellers are not. Read [First power-up](#first-power-up) before flashing.

## What works on this board, and what does not

| AM32 feature | On Cogless | Why |
|---|---|---|
| Six-step sensorless drive, complementary PWM, braking | Runs an unloaded motor at 10 % throttle, about 15 000 eRPM. Not checked above | |
| Back-EMF detection | By ADC, in step with the PWM | The board has no comparator on the phases, only three dividers on ADC inputs |
| Servo PWM input (1000..2000 us) | Ported, untested | Edges time-stamped by EXTI on PA1 |
| DShot300 | Runs a motor at low throttle on the bench | PA1 has no usable timer capture (the TIM2 remaps that reach it take PA0, PA2 and PA3 away from the gate driver), so the line is sampled by DMA and decoded in software |
| DShot150, DShot600, bidirectional DShot | No | Not written (150), sampling too fast for the bus (600), no way to answer on the pin (bidirectional) |
| Bootloader, AM32 configurator | No | No AM32 bootloader exists for this chip. Settings are the compiled defaults |
| Serial telemetry | No | No free UART pad |
| Current, voltage and temperature limits | Ported, untested | Shunt through the internal PGA, battery divider, NTC |
| Hardware over-current cut | Kept | CMP2 on the PGA output breaks TIM1 at about 66 A, as in the other Cogless firmwares |
| Sine start | Compiles, untested | |

DShot600 and bidirectional DShot need a board revision: the signal on PB3 (TIM2_CH2, remap 2) and a second look at the timers, since TIM2 is the only time base here.

## How the port works

The CH32M007 has one advanced timer (TIM1), one general purpose timer with a prescaler (TIM2), a timer without prescaler (TIM3, unused) and SysTick.

| Resource | Use |
|---|---|
| TIM1 CH1..3 + CH1N..3N | PWM to the internal gate driver, 24 kHz by default, break input from CMP2 |
| TIM1 CH4 (no pin) | Sampling point of the back-EMF. Its interrupt starts the ADC by software and runs from RAM |
| TIM2 | Free running at 0.5 us per tick, never written. Interval timer (count minus an offset), commutation timer (compare channel 1), delays, input time stamps |
| SysTick | 20 kHz AM32 routine, lower preemption level |
| ADC, injected group | Floating phase, plus battery, shunt or NTC every seventh sample |
| EXTI line 1 | Control input edges on PA1 |
| TIM3 + DMA channels 1, 2 and 3 | DShot300: PA1 sampled at 2 MHz, stopped once servo PWM is chosen |
| Last flash page (0x0800F700) | Settings, same place as the six-step firmware |

**Back-EMF "comparator".** The floating phase is sampled at the end of the OFF time (zero cross at 0 V) and at the end of the ON time (zero cross at half the bus voltage). Below about 34 kHz both points are used in each period, above that the longer one. The result is the comparator level AM32 reads. A zero cross seen between two samples is dated half way between them. Tunables are at the top of [Mcu/m007/Src/comparator.c](Mcu/m007/Src/comparator.c).

**Control input.** The port chooses the protocol itself, then hands AM32 the edge times it expects. TIM3 paces DMA transfers that copy the port A input register to a ring of 256 bytes, 6.7 samples per DShot300 bit. On this chip a TIM3 compare event requests DMA channels 1, 2 and 3 one after the other and waits for each: channel 1 fills the ring, channels 2 and 3 copy one byte to a dummy variable. The edge interrupt turns channel 2 into a countdown, and when it ends the sampling stalls with the frame in the ring. The 20 kHz routine decodes it ([Mcu/m007/Src/dshot_decode.c](Mcu/m007/Src/dshot_decode.c)), checks the CRC, and arms the next capture. Three valid frames in a row select DShot. Three rising edges followed by a line held high select servo PWM, and the sampling stops. A servo pulse is accepted only if the line stays high between its two edges, so a DShot signal is never read as a pulse width.

**Phase outputs.** Each pin switches between the TIM1 alternate function and a plain output, as in the other AM32 ports. The driver inputs are always driven. A TIM1 break latches a fault: the bridge stays off until the throttle has been at zero for 500 ms.

## Limits to keep in mind

- PWM frequency: 24 kHz default. Above about 48 kHz the sampling windows are too short. Variable PWM frequency doubles the configured value at high speed, so leave it at 24 kHz when it is enabled.
- Speed: one or two samples per PWM period bound the zero-cross resolution. Expect a ceiling well below what AM32 reaches with a real comparator. The number is not measured.
- Each comparator level is a single ADC sample. The AM32 filter loops read the same sample again, they do not filter here.
- Current reads zero below about 12 % duty (ON time too short for the shunt conversion).
- DShot300 on the bench (A2212 without propeller, lab supply at 11.6 V, one frame per millisecond from the Uno tester): the port selects DShot, arms at zero throttle and hands AM32 the exact value. The motor starts and runs at 5 % (6 800 eRPM) and 10 % (about 15 000 eRPM) with no over-current break and no rejected frame, 40 000 frames counted over the runs. With the signal cut at 10 % the motor stops and AM32 resets the chip, then arms again when the signal is back at zero. Above 10 % nothing is established: on ramps to 20 % then 30 % the motor reached about 25 000 eRPM and stopped after 2.5 s, and a step to 15 % tripped the lab supply. Whether the first stop was the supply or a lost synchronisation is not known. Still open: how many bus cycles the 2 MHz sampling takes from the motor interrupts. By design about one frame in two is decoded at 8 kHz frame rate, every frame at 4 kHz and below.
- Settings cannot be changed without rebuilding: edit the defaults in [Mcu/m007/Src/eeprom.c](Mcu/m007/Src/eeprom.c) (AM32 EEPROM layout, version 4). The input type is automatic.
- LED: solid when armed, slow blink when waiting for a signal, fast blink on a hardware fault.

## Files

| Path | Origin |
|---|---|
| `Src/`, `Inc/` | AM32 commit `e4c5c23` (v2.22), unchanged except the two files below |
| `Inc/targets.h` | Adds the `COGLESS_M007` target and the `MCU_CH32M007` block |
| `Src/functions.c` | `delayMicros()` time base for this MCU |
| `Mcu/m007/Src`, `Mcu/m007/Inc` | Written for this port: `board.h`, `peripherals`, `phaseouts`, `comparator`, `ADC`, `IO`, `dshot_decode`, `eeprom`, interrupt handlers |
| `Mcu/m007/Drivers`, `Mcu/m007/Startup`, `system_ch32v00X.*`, `ch32v00X_conf.h` | WCH SDK, same files as the other Cogless firmwares |
| `Mcu/m007/Link.ld` | 0xF700 of flash for code, 2 KB stack |

## Build

Needs the RISC-V GCC 12 that ships with MounRiver Studio 2. On another system than macOS, pass the toolchain `bin` folder with `TOOLCHAIN=`.

```sh
make            # build/COGLESS_M007.elf, .hex, .bin
make clean
```

Size: about 32 KB of flash, 3.2 KB of RAM plus the 2 KB stack.

Two test builds:

- `make EXTRA=-DBRIDGE_OFF_TEST=1` keeps the six FETs off whatever AM32 asks: the input, the measurements and the arming can be checked with a motor connected.
- `make EXTRA=-DBENCH_DIAG=1` keeps the figures of the runs in `bench` for the debugger (run time, top speed, top duty, lowest supply voltage, over-current breaks, back-EMF timeouts). They survive the reset AM32 does on a lost signal. Read them with the motor stopped: attaching the debugger halts the core and freezes the PWM.

## First power-up

Done up to step 6 at 10 % throttle, with DShot300 on the input and a lab supply: the supply voltage and the temperature read right, TIM1 runs at 24 kHz with a 625 ns dead time and the break enabled, the motor starts and runs. Step 4 with a servo tester and a scope is not done. The steps, for a new board or a change in the port:

1. Current-limited lab supply (1 A or less to begin), no propeller, motor free to turn.
2. Keep the CMP2 break enabled. Do not test with a build that removes it.
3. Flash with a WCH-LinkE (OpenOCD bundled with MounRiver, run from its `bin` folder):
   ```sh
   ./openocd -f wch-riscv.cfg -c init -c halt -c "program <path>/build/COGLESS_M007.elf verify" -c wlink_reset_resume -c exit
   ```
4. Without a motor first: check the LED, the arming with a servo tester, and the six gate signals on a scope.
5. DShot300, still without a motor: with a flight controller on the input, `dshot_goodcounts` must climb in the debugger and `dshot_badcounts` stay near zero. If nothing is decoded, look at `samples[]` in `IO.c`: it must show the frame.
6. Then with a motor at low throttle. Watch the supply current: a start that stalls or commutates at the wrong time shows up there first.
7. Flash the six-step firmware back if the board goes back into use before this port is validated.

## License

This folder is a derivative of AM32 and is **GPL-3.0 only** ([LICENSE](LICENSE)). It is not available under the Cogless commercial licence. The WCH SDK files keep WCH's own terms.
