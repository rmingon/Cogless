# Cogless ESC firmware, FOC

Sensorless field-oriented control for the Cogless ESC (CH32M007G8R6: RISC-V RV32EmC core at 48 MHz, integrated 3-phase gate driver, one shunt, one PGA, one ADC). This is the FOC counterpart of the six-step firmware in `../firmware_sixstep/`; both share the board definition (`User/board.h`) and the bring-up findings listed there.

## Status

Experimental. Bench state on 2026-11-13, 12.4 V current-limited supply, unloaded EMAX RS2205 2300KV, autorun test build:

- starts three times out of three (align, forced ramp, hand-off to the observer near 9 300 eRPM);
- holds the 30 000 eRPM ceiling of the test build without overshoot, no fault, no missed sample;
- the measurement pattern is loud at low speed (10 kHz tone) and costs current ripple on this 3 uH motor.

Bench state on 2026-12-01, 12.5 V current-limited supply, unloaded A2212/10T 1400KV (now the default in `User/motor_params.h`), autorun test build with the ceiling raised step by step:

- starts seven times out of seven, hand-off below 7 000 eRPM;
- holds 29 400, 44 200, 59 100 and 73 600 eRPM for 10 s each, no fault, no missed sample. 73 600 eRPM takes 5.4 V on the q axis, the limit at this supply is about 5.9 V;
- the angle advance was 0.75 period too long: the d voltage grew as the square of the speed (1005 mV at 59 000 eRPM). With `FOC_ANGLE_ADV_Q2 6` it reads 10 mV at 59 100 eRPM and 5 mV at 73 600 eRPM;
- RC throttle from the Uno tester, no load: 7 % idles at 12 200 eRPM (low-speed current floor), 10 % reaches 68 500 eRPM, no fault. The pulse width is filtered: the control loop delays its interrupt by up to 40 us.
- 40 kHz PWM with the loop on every other period (same day, same motor): starts twice out of two (30 000 and 60 000 eRPM ceilings), holds 29 350 and 58 800 eRPM for 10 s, no fault, no missed sample, d voltage -22 and 2 mV. Longest control interrupt 1952 ticks out of 2400.

Not validated yet: any load or propeller, speeds above 75 000 eRPM, a restart on a spinning rotor, a battery instead of the lab supply.

## Architecture

| File | Role |
|---|---|
| `User/board.h` | pin map, divider and shunt scaling (copied from the six-step firmware, keep in sync) |
| `User/motor_params.h` | R, L, KV, pole pairs of the motor; the flux linkage is a measured value, or derived from KV |
| `User/foc_config.h` | PWM, sampling windows, loop gains, start-up, limits, test switches |
| `User/foc.c` | the control loop (TIM1 update interrupt) and the command/status API |
| `User/foc_math.c` | 1024-entry sine table, integer square root |
| `User/rc_input.c` | servo PWM throttle on PA1, EXTI + SysTick time base. Optional DShot300, see below |
| `User/dshot_decode.c` | DShot300 frame from samples of the line |
| `User/telemetry.c` | SDI text output that gives up when no debugger listens |
| `User/main.c` | 1 ms loop: arming, derating, LED, telemetry, watchdog |

### One PWM period

TIM1 is centre-aligned (mode 2), with the repetition counter set so that one update event per period occurs at the bottom of the count. The description below is for one control tick per PWM period (20 kHz, `PWM_PERIODS_PER_TICK 1`); the default is now 40 kHz PWM with a 20 kHz loop, see "Two PWM periods per control tick" further down. TIM1 TRGO resets TIM2 at that instant, so TIM2 counts the time since the bottom.

```
bottom          c_lo        c_mid        c_hi      top
  |--- V7 -------|--- Vb -----|--- Va -----|-- V0 --|-- V0 --|--- Va ---|--- Vb ---|-- V7 --|
  UEV, ISR                        ^ up sample                   ^ down sample
                                  (TIM2 CC3, then Vbus, NTC)    (TIM2 CC1)
```

TIM2's compare outputs are enabled (the compare event only reaches the ADC trigger with `CCxE = 1`) but no TIM2 pin is in alternate-function mode, so nothing leaves the chip. They run in PWM mode 2: the ADC starts on a rising edge only, and in mode 2 that edge is the compare match (in mode 1 it would be the TIM2 reset, in the zero vector). `foc_init()` checks the trigger instant at every boot (`foc_trig_selftest[]`) and refuses to arm if it is wrong. TIM1 CH4 is left alone: with remap 4 it sits on PD1, the SWIO debug pin.

- **One vector per period, read twice.** In `Va` one high side conducts and the shunt carries `+i` of the phase with the longest pulse; in `Vb` two conduct and it carries `-i` of the phase with the shortest. The chosen vector is sampled on the up-count (TIM2 CC3 -> ADC injected group, then Vbus and NTC) and at the mirrored instant on the down-count (TIM2 CC1 -> ADC regular group). The PWM voltage of a period is symmetric around the top of the count, so the ripple is antisymmetric around it and the mean of the two samples is the current at the top, i.e. the mean current. A single sample sits on the slope of the ripple: on the 3 uH bench motor that was about 2 A of error turning with the sector, enough to put the real current vector 55 degrees away from the commanded one at standstill and to make the forced start fail one time in three.
- **Two periods give the vector.** Consecutive periods read different phases. The d/q estimate is corrected each period along the axis of the phase just read, with the frame angle of the sampling instant, so a constant d/q current is exact at any speed; the estimate closes in by half the error per period.
- When the modulation makes a window shorter than `SHUNT_MIN_WINDOW_TICKS` (2 us), a measurement pattern is added to the compare values: the outer phases are pushed apart on one period, just enough to open the windows to 2 us, and pulled back by the same amount on the next, so every phase keeps its exact average voltage over two periods. The shunt is then read on one period out of two (`SHUNT_PATTERN_MINIMAL 1`). At low modulation this is audible (a tone at half the PWM frequency) and it is expensive on a low-inductance motor: 12 V across 3 uH for 2 us is several amps, so with 4 A of mean current the phase currents peak at 15 to 18 A (simulated; 17.8 A between two samples was read on the board with the wider `SHUNT_PATTERN_MINIMAL 0` pattern). The naive "pay back next period" variant loses the DC voltage when the three phases are nearly equal; it was removed after it made the controller blind below ~1 V.
- The interrupt at the bottom reads the samples of the previous period, runs the loop and writes the preloaded compare registers for the next one. The phase order and the applied voltage of each period travel in a two-entry ring so the observer always sees matching voltage and current.

### Two PWM periods per control tick

The control path takes up to 1950 timer ticks (41 us): it fits a 20 kHz period, not a shorter one. `PWM_FREQ_HZ 40000` with `PWM_PERIODS_PER_TICK 2` keeps the loop at 20 kHz and runs it on every other PWM period:

- the update interrupt fires at both bottoms of a tick. The first one is the control loop; the second one (a few register writes) only loads compare values;
- the two periods of a tick carry the same nominal voltage. The measurement pattern is added in the second period, the only one sampled, and taken back in the first: it rings at 20 kHz instead of 10 kHz, and every tick brings a shunt sample (the 20 kHz scheme lost every other one while a pattern ran);
- the compare registers are preloaded and latch at each bottom, so each interrupt writes the set of the period after the next bottom. The ADC triggers are written with the second-period set and replaced by a value TIM2 never reaches for the first period;
- the shunt samples sit in the middle of the second period, where the current excursion of the pattern equals its mean over the tick; the measured current is 1.75 ticks old when its voltage applies (`FOC_ANGLE_ADV_I_Q2 7`).

The cost: the sampling window, the dead time and the lowest compare value are fixed numbers of ticks and weigh twice as much on a period half as long. The voltage limit drops from 0.50 to 0.44 of the bus voltage (about 5.2 V on the q axis at 12.6 V, 70 000 eRPM on the A2212), and at high modulation some ticks have no vector that can be sampled (7.6 % of them at 59 000 eRPM, the currents are then held).

### Control loop (no division, no floating point)

1. Clarke, then an Ortega-style **flux observer**: `psi += (v - R i) dt + gain (psi - L i)(1 - |psi - L i|^2)`, flux in Q14 per unit of the rotor flux.
2. A **quadrature PLL** on `psi - L i` gives the electrical angle and speed; no `atan2`.
3. d/q currents from the per-phase update described above, with the estimated angle of the sampling instant; **PI regulators** on d and q tuned from R and L (`CC_BW_HZ`).
4. Inverse Park with the angle advanced by the known loop delay, **min/max injection** (equivalent to SVM), compare values and sampling triggers.

### Start-up

`PRECHARGE` (low sides on, pulse shorter than the dead time) -> `ALIGN` (current vector brought from a quarter turn ahead to its angle, then held, `START_I_MA`) -> `RAMP` (vector accelerated at `START_ACCEL_ERPM_PER_S` up to `START_OL_MAX_ERPM`, observer running alongside) -> `RUN` once the observer speed agrees with the forced one for `START_HANDOFF_MS`. A throttle back at zero during `ALIGN` or `RAMP` aborts the start (coast). Throttle maps to a q-current reference with a slew; a governor folds it back above `ERPM_MAX` or `I_FOLD_MA`.

### Protections

CMP2 -> TIM1 break stays enabled (about 66 A). Software: shunt sample or filtered d/q current above `I_SW_FAULT_MA`, bus sag, cell voltage, NTC derating and cut-off, lost control ticks, missing ADC samples, observer radius error (desync), speed collapse (stall). Faults blink the LED (code = number of short blinks) and clear after the throttle is held low.

## Speed ceiling

The loop needs about ten samples per electrical period: 20 kHz PWM gives ~2 kHz electrical, i.e. `ERPM_MAX` 120 000 (about 17 000 rpm on a 7-pole-pair motor). The six-step firmware goes further; this one trades top speed for smooth, quiet low-speed torque.

## Bring-up checklist

Use a current-limited supply, no propeller, and read the bench values before trusting the software limits (see the root README about the burned 1503).

1. **Current path**: `foc_diag.i_offset_lsb` must sit near 2048. Then build with `FOC_PROBE_ALIGN_MV` non-zero (and `TEST_AUTORUN 1` or a throttle source): `ALIGN` ramps a d-axis voltage from 0 up to that ceiling, PI bypassed, and stays there until the throttle returns to 0. The ramp also holds once the measured current reaches `FOC_PROBE_I_MAX_MA`. The rotor is locked and whines at 10 kHz (measurement pattern): this build never spins. Read `m.id_filt_x16 / 16`: it must be positive (negative means `SHUNT_SIGN -1`) and settle near `FOC_PROBE_I_MAX_MA`. The supply ammeter does not show the phase current but input power / bus voltage: expect a few tens of mA above the idle current for several amps in the phases. A supply current that rises by more than ~0.3 A or reaches its limit while the firmware reads a few amps means the measurement is wrong. `m.probe_ia_avg` / `probe_ib_avg` are raw averages of the up-count and down-count shunt samples over all periods: the phase and the sign they read alternate from one period to the next, so they mean little on their own. Supply limited to ~3 A, never a battery: the software current checks rely on the very measurement being validated. Without this check the current loop can run away into the hardware break (seen 2026-10-02: 552 mA measured, CMP2 trip).
2. **Sampling**: `foc_diag.sample_miss` and `phase_err` must stay at 0 while running; `sample_invalid` counts every other period while the measurement pattern runs, which is expected. `isr_max_ticks` must stay below `2 * PWM_PERIOD_TICKS` (2400; 1835 measured). With the rotor held in `ALIGN` the q voltage (`m.al_vq_min` / `al_vq_max`) must sit near 0 (-33 to -10 mV measured): if not, the two samples are not mirrored, trim `SHUNT_DOWN_SKEW_TICKS`, or `TIM2_SKEW_TICKS` from a scope.
3. **Observer**: in `RUN`, `foc_diag.flux_err_q14` should hover near 0 and `foc_trace[]` (debugger) shows `theta_hat` against `theta_used`, `id`, `iq`.
4. **Motor parameters**: L sets the current-loop gain, so it matters for the start: 8 uH entered for a 3 uH motor made the forced start unreliable. The ripple between the two samples of a vector gives it (`m.al_up_e` / `al_dn_e`: L = V dt / di). Wrong R or flux mostly shift the low-speed hand-off; adjust `START_HANDOFF_ERPM` upwards if the hand-off is rough.

## DShot300 input (option)

`RC_INPUT_DSHOT300 1` in `User/rc_input.h` replaces the servo PWM input by DShot300. It needs `FOC_TRACE_LEN 0`: the 256 sample bytes do not fit next to the trace. Both can be given to the compiler (`-DRC_INPUT_DSHOT300=1 -DFOC_TRACE_LEN=0`). The default build is unchanged: its code is identical to the one before the option existed.

PA1 has no timer capture, so the line is sampled: TIM3 paces DMA transfers that copy the port A input register to a ring of 256 bytes at 2 MHz, 6.7 samples per bit. On this chip a TIM3 compare event requests DMA channels 1, 2 and 3 one after the other and waits for each of them. The three must be enabled, and their transfers take 20 to 22 timer ticks, so the line is sampled every 24 ticks. Channel 1 fills the ring, channels 2 and 3 copy one byte to a dummy variable. The rising edge interrupt turns channel 2 into a countdown of 128 transfers: when it ends the sampling stalls and the ring holds the frame, even if the control loop delayed the interrupt by 45 us. The main loop decodes the frame, checks the CRC and restarts the sampling. Values 48..2047 map to throttle 0..1000, 0 and the commands 1..47 read as zero throttle. No bidirectional DShot.

Bench result on 2026-12-15, A2212 1400KV without propeller, 11.8 V, one frame per millisecond from the Uno [throttle tester](../throttle_tester/):

- Motor stopped: about 1000 frames decoded per second, 0.1 % rejected. Values sent across the range (50, 295, 648, 1365, 2047) are read back exactly.
- Motor running at 62 000 eRPM for 60 s: no fault, no lost control tick, no wrong value accepted, about 1 % of the captured frames rejected. The main loop decodes between two control interrupts, so about one frame in two is taken: the throttle is refreshed at 500 Hz or more.
- Signal cut with the motor running: the motor stops on the 100 ms timeout.
- The sampling takes bus cycles from the control interrupt. Its longest run reached 2264 ticks out of 2400 (1952 with the servo input). No tick was lost, but the margin is small: watch `ovr=` and `isr=` in the telemetry after any change to the control loop.

`dshot_good` and `dshot_bad` (debugger) count the decoded and rejected frames. The `rc=` telemetry field shows the DShot value instead of a pulse width.

## Building outside MounRiver

```
GCC="/Applications/MounRiver Studio 2.app/Contents/Resources/app/resources/darwin/components/WCH/Toolchain/RISC-V Embedded GCC12/bin/riscv-wch-elf-gcc"
CF="-march=rv32ec_zmmul -mabi=ilp32e -msmall-data-limit=8 -mno-save-restore -Os -fsigned-char -ffunction-sections -fdata-sections -fno-common -IStartup -IDebug -ICore -IUser -IPeripheral/inc"
mkdir -p build
for f in User/*.c Debug/*.c Core/*.c Peripheral/src/*.c; do "$GCC" $CF -c $f -o build/$(basename ${f%.c}).o; done
"$GCC" $CF -x assembler-with-cpp -c Startup/startup_ch32v00X.S -o build/startup.o
"$GCC" $CF -T Ld/Link.ld -nostartfiles -Xlinker --gc-sections -Xlinker -Map=build/fw.map --specs=nano.specs --specs=nosys.specs build/*.o -o build/fw.elf
```

`-msave-restore` must stay off (the MounRiver project has it disabled): the interrupt code runs from RAM and must not call prologue helpers in flash.

## License

The firmware files written for Cogless (`User/` files with the Cogless SPDX header) are dual-licensed: [GPL-3.0-only](../LICENSE-FIRMWARE) or a commercial licence ([LICENSE-COMMERCIAL.md](../LICENSE-COMMERCIAL.md)). The WCH SDK files keep WCH's own terms. See the [root README](../README.md#license).
