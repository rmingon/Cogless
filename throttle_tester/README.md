# Throttle tester

Arduino Uno sketch (PlatformIO) that drives the servo PWM throttle input of `firmware_sixstep` on the bench. Timer1 generates the pulse in hardware on D9 with a 0.5 µs resolution, so serial traffic does not add jitter.

A second build of the same sketch (`uno_dshot`) sends DShot300 frames on D9 instead, for a firmware built with `RC_INPUT_DSHOT300`.

## Wiring

| Uno | ESC | Note |
|---|---|---|
| D9 | J2 signal (J2.3, PA1) | 5 V logic, same as the ESC |
| GND | J2 GND | Common ground is required |
| (nothing) | J2 5 V | Leave it unconnected: the ESC drives it from its own regulator |
| A0 | | Optional potentiometer wiper, ends on 5 V and GND |
| D2 | | Optional stop button to GND |

Power the Uno from USB.

## Use

```sh
pio run -t upload
pio device monitor
```

Commands, followed by Enter:

| Command | Effect |
|---|---|
| `t 12.5` | Throttle 12.5 % |
| `u 1200` | Raw pulse in µs (1000..2000) |
| `r 40 3000` | Ramp from the current throttle to 40 % in 3 s |
| `e` / `e 10 3000` | Staircase: steps of 5 % (or 10 %), held 2 s (or 3 s), up to the limit, then stop |
| `p` | Follow the potentiometer. Full travel spans 0 to the limit. The pot must first be turned back to zero |
| `l 50` | Throttle limit. **30 % at boot** |
| `f` | Failsafe test: the signal is cut, the ESC must stop and disarm within 100 ms. `f` again restores 1000 µs |
| `s`, `0`, or Enter on an empty line | Stop (1000 µs). The D2 button does the same |
| `?` | Help and status |

The output is 1000 µs (zero) from power-up, and every setting is clamped to the limit.

## DShot300

```sh
pio run -e uno_dshot -t upload
```

One frame per millisecond (`-DFRAME_US=500` for 2 kHz), sent from the Timer1 interrupt with interrupts off: 3.31 µs per bit, 1.25 µs high for a 0 and 2.5 µs for a 1, counted in CPU cycles at 16 MHz. The commands are the same. Zero throttle is sent as the value 0 (motor stop), the rest of the range as 48 to 2047, and the status shows the value sent. `u` still takes the equivalent servo width. The telemetry bit is always 0.

## Mapping

It follows `firmware_sixstep/User/rc_input.h`: 1050 µs or less is zero throttle and the arming level, 1950 µs or more is 100 %, linear in between. Zero is sent as 1000 µs. The frame rate is 50 Hz; `FRAME_US` in `platformio.ini` changes it.

## Arming

The ESC arms after 1 s at zero throttle. Opening the serial monitor resets the Uno, which interrupts the signal for about 1.5 s: the ESC treats it as a failsafe (motor stopped, disarmed), then re-arms on its own after 1 s at zero.

## Bench safety

Use a current-limited supply and no propeller for the first runs. Raise the limit (`l`) only once the motor runs cleanly at the current one. The motor stops on an empty Enter, `s`, the D2 button, or by unplugging the Uno (failsafe after 100 ms).
