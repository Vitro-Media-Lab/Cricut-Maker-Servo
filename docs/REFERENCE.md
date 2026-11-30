# vitro-servo: technical reference

The full description of the firmware: what it changes compared with CutcutGo,
how it is built inside, the protocol and every setting, the simulation, the
bring-up checklist and what was measured on the author's machine. For what it
is and how to install it, see the [README](../README.md).

## Contents

- [Running the tests](#running-the-tests)
- [What changes compared with CutcutGo](#what-changes-compared-with-cutcutgo)
- [Architecture](#architecture)
- [Protocol](#protocol)
- [Settings](#settings)
- [Simulation and results](#simulation-and-results)
- [Verified and untested](#verified-and-untested)
- [Building for the Cricut and flashing](#building-for-the-cricut-and-flashing)
- [Hardware bring-up checklist](#hardware-bring-up-checklist)
- [Bring-up results](#bring-up-results)
- [Using it from Vitro Studio](#using-it-from-vitro-studio)
- [Hardware facts found](#hardware-facts-found)
- [Open questions](#open-questions)
- [Later phases](#later-phases)
- [Licence and credits](#licence-and-credits)

## Running the tests

On any Linux or macOS machine with gcc (or clang) and make:

```
make test        # unit and integration tests (gcc -std=c99 -Wall -Wextra -Werror)
make sim         # simulation scenarios: squares, circles, diagonals, hold, reset, homing
make check       # tests, plus: core builds for 32-bit and for MIPS32 soft-float, no float in it,
                 # and the PIC32 layer's own files compile against a stub device header
make tune        # re-run the gain search against the plant model
make bridge      # optional: Vitro Studio's CricutLink (from a checkout of the app) against the
                 # simulated machine, in real time (about a minute; Node 22; APP=/path/to/app)
```

To build the firmware itself see
[Building for the Cricut and flashing](#building-for-the-cricut-and-flashing).

## What changes compared with CutcutGo

| CutcutGo (as found in its source) | Here |
|---|---|
| Each GRBL step drives a motor 8 encoder counts, one axis at a time, with whole-millisecond waits and no acceleration: diagonals shake, curves stop at every point. | A look-ahead planner with acceleration and corner speeds, an interpolator at 1 kHz moving X and Y together along each line, and a PID position loop per motor with velocity and acceleration feed-forward. A 72-point circle runs at 97 % of the feed throughout in the simulation. |
| Ctrl-X kills GRBL until power-off; `!` changes the reported state and stops nothing. | `!` decelerates along the path and parks (and lifts the pen, `$320`); `~` lowers it and carries on to the exact target. Ctrl-X stops under control, lifts both holders, empties the planner, answers throughout, and is Idle again in about 0.2 s. |
| USB is read only from the main loop, which blocks while homing and while the planner is full: host writes fail. | Nothing in the main loop waits. Homing, hold, reset, mat loading and "waiting for planner room" are states advanced each tick. A line that can't run yet waits, while bytes keep being read and `?` keeps being answered. |
| Status never has a real position and shows Idle between moves. | MPos is the encoder position (less the backlash offset); Idle means nothing queued and every motor settled. |
| Settings in RAM only. | Settings journaled in the last two flash pages, saved when the machine is still. |
| Missed encoder edges are counted and dropped; lines don't always close. | A full transition table; missed edges are counted, applied as two counts in the direction of travel, shown in status (`Ec:`), and too many raise an alarm. Backlash compensation per axis. |
| Holder B's PWM shares OC2 with X. | Holder B on OC1 (free on the same pin group). |
| Feed clamped to 1500..5000 mm/min. | Feed as asked, limited by `$110`-`$113` and acceleration `$120`-`$123`. |

## Architecture

```
core/        portable C99, integer only, no platform includes
  config.h     sizes and enums (axes X Y Z, motors X Y ZA ZB, 5 encoder channels)
  fixed.*      integer helpers: isqrt64, rounding division, saturation
  numfmt.*     decimal text <-> scaled integers (G-code to micrometres, settings)
  encoder.*    quadrature decoder, full 16-entry transition table
  settings.*   the $ settings table: ids, ranges, defaults, text in and out
  nvstore.*    settings journal in two flash pages, CRC32, power-cut safe
  gcode.*      line cleaning, parsing, modal state; works out what a line does without doing it
  planner.*    block ring (128 slots, 127 usable), per-axis limits, junction deviation,
               backward and forward passes
  interp.*     per-tick speed profile along the blocks; X, Y and the holder's Z together
  aux.*        single-motor trapezoid moves: lifts, homing approaches, pull-offs, the mat
  backlash.*   per-motor take-up offset on direction changes
  servo.*      PID on encoder counts with feed-forward, anti-windup, deadband, press limit
  machine.*    the per-tick supervisor: states (Idle Run Hold Home Alarm Load Stop),
               requests from the main loop, homing by stall, following-error and
               encoder-fault alarms, settling, PWM out
  protocol.*   bytes in (realtime commands), lines, replies, status, $ commands,
               buttons, LEDs, deferred settings saves
  hal.h        what a platform provides
  vc.*         the whole core as a platform sees it: vc_init, vc_tick, vc_poll, vc_rx, vc_tx_take
hal/pic32mx470/   the Cricut Maker's PIC32 (ported from CutcutGo's HAL; untested)
sim/         plant model, host hardware layer, harness, scenarios, tuner, simport
tests/       unit and integration tests, tiny harness, no dependencies
tools/       stub headers for compile checks; app-bridge (Vitro Studio's link against the sim)
```

### From a G-code line to motor PWM

```
USB CDC packet
  -> proto_rx            realtime bytes (? ! ~ Ctrl-X) acted on at once; the rest into a 1 KB ring
  -> next_line           a line is cut out, cleaned (upper case, no spaces, no comments)
  -> gc_parse            letters and values (axis words to 1e-5 of the units, one rounding)
  -> gc_prepare          against the modal state: target in micrometres, feed in um/s, or a T, G4...
  -> plan_line           a block: length, unit vector, per-axis speed and acceleration limits,
                         target in motor counts (Q8), corner speed from the previous block;
                         entry speeds re-planned (they only ever rise as blocks are added)
  -> "ok"                (or the line waits, unanswered, until there is room)

every 1 ms, Timer1 interrupt (vc_tick -> mach_tick):
  encoders               counts read from the decoder (fed by the pin interrupt at priority 7)
  interp_tick            v = min(v + a, v_nominal, sqrt(v_exit^2 + 2 a d_left)); advance along
                         the block; carry the overshoot into the next; path position per motor
  backlash               + half the play in the direction of travel
  servo_update           u = Kp e + I + Kd de + Kff v + Kaff a + Kfc sgn(v), limited
  checks                 following error, settling, missed-edge rate
  hal_motor_output       signed duty -> OCxRS (Timer2 20 kHz PWM) and which bridge input is
                         pulsed (peripheral pin select): A4950 / A4954 slow decay
```

Units: positions in micrometres for geometry and in Q8 encoder counts for
motors; speeds as Q16 micrometres per tick; acceleration as Q16 micrometres
per tick squared; motor commands as a signed duty with 32767 for 100 %. The
M4K core has no FPU and nothing in the core uses float (`make checkmips`
checks the objects for soft-float calls). The per-tick path has no 64-bit
division; the square root is taken only while decelerating.

### Who runs what

| Context | Does |
|---|---|
| change-notification interrupt, priority 7 | decodes all five encoders from one reading of PORTG |
| Timer1 interrupt, priority 5, 1 kHz (`$301`) | `vc_tick`: the whole control loop above |
| USB interrupt, priority 4 | Harmony's driver; sets flags only |
| main loop | USB transfers, `vc_poll`: lines, status, events, buttons, LEDs, settings saves |

The planner ring is single-producer (main loop) single-consumer (control
interrupt). The interrupt reads only the next block's entry speed, as one
32-bit value, and re-planning only ever raises entry speeds, so a stale value
is always safe. Everything else the main loop asks of the machine goes
through request flags the tick takes; events come back through a small
queue.

### Machine states

`Idle` (reported Idle only once nothing is queued and every motor has
settled), `Run`, `Hold:1` (decelerating or lifting), `Hold:0` (held, ready to
resume), `Home`, `Alarm`, mat loading (reported with no state name, as
CutcutGo did and Vitro Studio expects), and a reset in progress (reported as
`Run` until it is Idle).

### Behaviour worth knowing

- **Z-only moves** (pen or blade up and down) start and end at rest, and the
  next move waits until Z has settled (`$304` ms at most), so a stroke never
  starts before the pen is down. A move down that meets the material ends
  there (holder behind its setpoint and still for 8 ms) instead of pushing in
  place for the rest of the commanded depth.
- **Pressing.** A holder commanded below the material pushes at no more than
  `$312` duty, is reported where it really is, counts as settled, and never
  raises a following-error alarm in that direction. Lifting that fails does.
- **Homing (`$H`)** lifts both holders until they stall at the top, backs off,
  approaches again slowly, pulls off `$27`, and calls that Z0; then the same
  for X toward its left stop; then sets Y to 0 where the mat is (as CutcutGo
  did; Vitro Studio relies on it). A stall is "well behind the setpoint and
  not moving", at a duty limited to `$310`. If an axis travels its whole range
  without stalling: ALARM:9.
- **Following error** beyond `$240`-`$243` for `$305` ms: ALARM:1, every motor
  braked, planner emptied. `$X` unlocks where the machine is.
- **Missed encoder edges** beyond `$314` per second on any motor: ALARM:1. In
  the model a servo that loses counts drives harder and loses more; this
  stops it before it runs away.
- **Motors off (`$300=0`, the default on a first flash)**: nothing is driven
  (the bridges coast), the planner and link work as normal ("dry run"), and
  status reports the real, unmoving position. Turning a motor on starts it
  where it is.

## Protocol

Over USB CDC (VID 0x04D8, PID 0x000A, as CutcutGo, so the app's port filter
still finds it). Lines end with LF, CR or CR LF (one reply for CR LF). Every
line gets `ok` or `error:N`. Realtime bytes are acted on as they arrive.

| Realtime | |
|---|---|
| `?` | status report |
| `!` | feed hold: decelerate along the path; lift the pen if `$320=1` |
| `~` | resume (lower the pen first if it was lifted) |
| Ctrl-X (0x18) | stop under control, lift both holders, empty the planner, Idle; greeting printed when done. In an alarm, stays in the alarm. |

| G-code | |
|---|---|
| `G0`, `G1` with `X Y Z F` | rapid (axis limits) or feed move; feed in mm/min (in/min with G20) |
| `G4 P<s>` | wait for motion to finish, then P seconds |
| `G20 G21 G90 G91 G53` | units, distance mode, machine coordinates (same thing here) |
| `T0`, `T1` | waits for the machine to be still, then Z means holder A or B. Each holder keeps its own Z and its own counts per mm (`$102`, `$103`), as CutcutGo scaled Z per holder. |
| accepted, no effect | `G17 G40 G49 G54 G61 G64 G94 G90.1 G91.1 M2 M3 M4 M5 M7 M8 M9 M30 N S` |
| not yet | `G2 G3` (arcs), `G92`, `G28 G30`, `M0`: error:20 |

| $ commands | |
|---|---|
| `$` `$$` `$G` `$I` `$#` | help, settings, parser state, version (`[VER:1.1h.vitro-servo-0.1.7:]`), offsets |
| `$H` | home (waits for the machine to be still first, answers when settled) |
| `$X` | unlock an alarm |
| `$N=value` | set a setting (`$10` at once; the rest wait for a still machine); saved to flash shortly after |
| `$RST=$` (or `*`, `#`) | defaults |
| `$SLP` | lift both holders and switch off (as the power button) |
| `$MAT` | load or unload the mat, as the load button |
| `$E` | encoders: count, invalid transitions, guessed, per channel |
| `$D` | servos: on, homed, path, actual, error, PWM per motor; then `[LOAD:tick=…%,peak=…%]`, the share of each control tick the loop took last time and at most since the previous `$D` |
| `$OL=m,duty,ms` | open-loop pulse for bring-up: motor 0-4, duty -30 to 30 %, 1-500 ms; prints how far it moved |
| `$TR=mask,ms[,every]` | record the control loop from now on: motors in `mask` (1 X, 2 Y, 4 ZA, 8 ZB), for `ms` ms, a sample every `every` ticks (default 1, every tick). Runs alongside whatever is happening, a job included. 32 KB: 16 s of one motor, 3.2 s of three, 1.8 s of all four at 1 kHz; asked for longer, it records what fits and says so |
| `$I2C` | the two-wire bus on the ribbon cable to the carriage (RA2 SCL, RA3 SDA), where the head's sensor is: its lines at rest, then every 7-bit address that answers, `[I2C:found 29,39]`. If the lines sit low it switches on the MCU's own pull-ups and says so |
| `$I2C=addr,reg,n` | read `n` bytes from register `reg` of the device at `addr`, all in hex (`$I2C=29,12,1` gives `[I2C:29 12: 44]`); `$I2C=addr,,n` reads with no register first |
| `$I2CW=addr,reg,b1,b2,…` | write bytes (hex) from register `reg` on |
| `$PINS` | the head connector's unidentified lines (RB14, RD8, RD9), as they read |
| `$PINS=low[,high[,ms]]` | drive them: the lines in `low` (bit 0 RB14, 1 RD8, 2 RD9) pulled low, those in `high` driven high, the rest inputs; with `ms` (up to 5000) all are let go again after that long (`[PINS:let go]`). To find what switches the carriage's light |
| `$SURVEY` | every spare pin (a GPIO nothing here uses and the schematic doesn't name: 43 of them, listed in `hal_pic32.c`), read as an input as it floats, with the MCU's pull-down and with its pull-up, then put back as it was: `[PIN:RA7 in, reads 1, pull-down 1, pull-up 1: held high]`. A pin held high has a pull-up or a driver on it |
| `$PIN=name,level[,ms]` | drive a spare pin low (0) or high (1), or put it back (-1); with `ms` (up to 5000) put back after that long. Driving another puts the last one back. To find the carriage light's switch |
| `$LIGHT=1`, `$LIGHT=0` | the carriage's light, under its sensor, on or off (RF2 pulled low is on); off at power-up |
| `$SR=ms[,every[,addr[,reg]]]` | record the carriage's sensor against its position: every `every` ms (default 7) six bytes from register `reg` (hex, default 09) of device `addr` (hex, default 44), with the time and the encoders' X and Y, for `ms` ms (1024 samples at most). Set the sensor up first with `$I2CW` |
| `$SR` | wait for it, then send it: `[SR:n=…,every=…,words=…]`, `[SRD:hex…]`, `[SR:end,sum=…,misses=…]`, eight words a sample (ms, X µm as two words, Y µm likewise, the three values). `tools/serial-bridge/sensor.py` reads it |
| `$TR` | wait for the recording to finish, then send it (again, as often as asked): `[TR:mask=…,every=…,hz=…,n=…,words=…,cpm=…]`, `[TRD:hex…]` lines, `[TR:end,sum=…]`. Each sample is a flags word (bit m moving, 4+m in the deadband, 8+m let go, 12-15 machine state), then per motor its error (setpoint minus actual, 1/16 count) and drive (±32767 is ±100 %). `tools/serial-bridge/scope.py` reads it out of `out.log`: time in the deadband, error, drive, and the strongest tones in each (a buzz is a peak there) |

Status: `<Idle|MPos:x,y,z|Bf:free,rx|FS:feed,0|Pn:...|Ec:...|Fe:...|Pw:...>`

- `MPos` from the encoders, mm, Z of the selected holder. (`WPos` with `$10`
  bit 0 clear: the same numbers, there are no offsets.)
- `Bf` with `$10` bit 1: free planner blocks out of 127 (true, including the
  one executing) and free input bytes.
- `Pn` when a button is pressed: H pause, S logo, U load/unload, O power.
- `Ec` whenever any motor's encoder has had an invalid transition: counts per
  motor X, Y, ZA, ZB.
- `Fe` and `Pw` with `$10` bit 2: following error per motor (mm) and PWM duty
  (%).

Alarms: `ALARM:1` following error or encoder missing edges (a `[MSG:...]`
line says which motor and why), `ALARM:9` homing found no stop. Errors use
GRBL's numbers (2 bad number, 3 bad $ command, 9 locked by alarm, 11 line too
long, 15 soft limit, 20 unsupported, 22 no feed, 33 setting out of range with
a `[MSG:]` giving the range, 38 tool number).

## Settings

All in `core/settings.h`, one table. Per-motor groups are four in a row: X,
Y, ZA (holder A), ZB (holder B). Defaults below are what a first flash
starts with. The servo gains are tuned to the plant model and **must be found
again on the machine**.

| $ | Default (X, Y, ZA, ZB) | Meaning |
|---|---|---|
| 10 | 1 | status: bit 0 MPos, bit 1 Bf, bit 2 Fe and Pw |
| 11 | 0.020 | junction deviation, mm (corner speed) |
| 20 | 0 | soft limits (X 0 to `$130`, Z `-$132` to `$27`, once homed) |
| 24, 25 | 300, 2000 | homing locate and seek feed, mm/min (seek at most half the axis's max rate) |
| 27 | 1.000 | homing pull-off, mm |
| 100-103 | 94.080, 233.120, 89.280, 346.080 | encoder counts per mm (8 per CutcutGo step) |
| 110-113 | 6000, 4500, 3000, 1500 | max rate, mm/min |
| 120-123 | 800, 500, 1500, 1000 | acceleration, mm/s² |
| 130, 131, 132 | 330, 640, 12.000 | X travel, Y travel, Z depth, mm |
| 140-143 | 0 | backlash (the whole play), mm |
| 144 | 20 | backlash take-up speed, mm/s |
| 150-153 | 2.500, 1.600, 1.650, 0.820 | Kp, % of full PWM per count of error |
| 160-163 | 10, 10, 16, 4.5 | Ki, % per count per second |
| 170-173 | 11, 8.2, 8.2, 11 | Kd, % per count/ms of error rate |
| 180-183 | 3.61, 2.95, 4.57, 3.47 | Kff, % per count/ms of setpoint speed |
| 190-193 | 141.7, 171.6, 89.6, 68.0 | Kaff, % per count/ms² of setpoint acceleration |
| 200-203 | 6, 10, 8, 8 | friction feed-forward, % |
| 210-213 | 20 | integrator limit, % |
| 220-223 | 80 | output limit, % |
| 230-233 | 1 | deadband at rest, counts |
| 240-243 | 2.000 | following-error limit, mm |
| 250-253 | 0, 3, 1, 2 | polarity: bit 0 drive reversed, bit 1 encoder reversed |
| 260-263 | 0, 1, 3, 4 | encoder channel (0 RG0/1, 1 RG6/7, 2 RG8/9, 3 RG12/13, 4 RG14/15) |
| 300 | 0 | motors on: 1 X, 2 Y, 4 ZA, 8 ZB (15 all) |
| 301 | 1000 | control rate, Hz (after a restart) |
| 302, 303 | 4, 15 | settled within this many counts for this many ms |
| 304 | 800 | longest wait for Z to settle before going on, ms |
| 305 | 60 | following error must last this long to alarm, ms |
| 310 | 35.000 | duty limit while homing, % |
| 311 | 0.400 | stall threshold while homing, mm |
| 312 | 40.000 | press limit: most duty a holder pushes down with, % |
| 313 | 1 | apply a missed edge as two counts in the direction of travel |
| 314 | 500 | missed edges per second that raise an alarm (0: never) |
| 315 | 2 | a holder at rest inside its deadband: 0 stops pushing (as X and Y; 0.1.1), 1 keeps the push it arrived with (0.1.2), 2 keeps it but bleeds it while it pushes the holder along, 3 bleeds it to the least that holds (see 0.1.3 below) |
| 320 | 1 | lift the pen while held |
| 321, 322 | 50.000, 50.000 | mat load distance; unload goes to Y minus this, mm |
| 323 | 1500 | mat load feed, mm/min |
| 330 | 3 | buttons acted on: 1 load, 2 power, 4 pause, 8 logo |
| 331 | 0 | buttons read inverted (same bits) |
| 332 | 2000 | power button long press, ms |

The polarity and channel defaults come from CutcutGo's code (which direction
it drove each motor for each GRBL direction, and how it read each encoder);
they are checked by hand in the bring-up.

## Simulation and results

`sim/plant.c` models each channel as a brushed DC motor on a slow-decay
bridge (`m dv/dt = u - v/v0 - viscous - Coulomb`), driving its load through a
dead band of backlash, against hard stops (the carriage's left end, the
holders' tops, the paper under a pen), with the mat optionally slipping under
the rollers. Encoders are on the motor side, as on the machine, so they never
see backlash or slip. Edges go to the core's decoder one by one, or, to model
a late interrupt, one state per sample. **The plant's numbers are guesses**
(no-load speeds from the gear ratios in CutcutGo's comments and a 12 V,
6000 rpm motor; time constants, friction and play assumed):

| | X | Y | holder A | holder B |
|---|---|---|---|---|
| no-load speed at full PWM | 300 mm/s | 150 mm/s | 250 mm/s | 85 mm/s |
| time constant | 40 ms | 60 ms | 20 ms | 20 ms |
| dry friction | 6 % | 10 % | 8 % | 8 % |
| backlash | 0.15 mm | 0.08 mm | 0.10 mm | 0.10 mm |

`make sim` output, measured on the load (pen tip) side:

```
1. 100 mm square, pen down, F3000 (50 mm/s)
                                   closing    max dev    rms dev     time
   no compensation, clockwise     0.154 mm   0.133 mm   0.067 mm   8.29 s
   no compensation, anticlockwise 0.159 mm   0.062 mm   0.034 mm   8.29 s
   compensated, clockwise         0.008 mm   0.010 mm   0.006 mm   8.29 s
   compensated, anticlockwise     0.010 mm   0.017 mm   0.010 mm   8.29 s
   CutcutGo timing model for the same square: 10.53 s (its own lower bound)

2. Circle, radius 50 mm, 0.05 mm chords (as Vitro Studio simplifies), pen down, F3000
   no compensation  72 points: closing 0.008 mm, max radial dev 0.154 mm, rms 0.072 mm, 6.39 s, slowest 97% of feed
   compensated      72 points: closing 0.008 mm, max radial dev 0.060 mm, rms 0.006 mm, 6.39 s, slowest 97% of feed
   CutcutGo timing model: 7.49 s, stopping at each of the 72 points

3. Long diagonal, X 0 -> 250, Y 0 -> 400 mm, F5000 asked (Y-limited to its $111)
   5.82 s; peak following error X 0.010 mm, Y 0.008 mm; max cross-track 0.007 mm;
   cruise speed 83.3 mm/s, ripple 0.08 mm/s (0.10%) per 1 ms sample

4. Feed hold mid-move and resume
   speed 83.3 mm/s when held; stopped in 141 ms over 5.82 mm (v^2/2a = 5.89 mm at 590 mm/s^2)
   drift while held 0.0000 mm; after resume, end at X260.000 Y410.002 (asked 260, 410)

5. Ctrl-X (reset) mid-stroke with the pen pressing on the paper
   moving at 25.0 mm/s; XY stopped after 5 ms, pen up (Z0) after 140 ms, Idle after 165 ms
   status requests answered while stopping: 33 of 33; planner after: 0 blocks; alarms: none
   next command after the reset answered: ok

6. Homing by stall ($H) from 10 random positions
   X zero spread 0.0068 mm, holder A 0.0000 mm, holder B 0.0003 mm; average 8.4 s per homing

7. The same square with the mat slipping 0.5 % under the rollers (not corrected)
   closing 0.008 mm, max dev 0.494 mm

8. Default gains on a plant unlike the model (motors 30% weaker, 50% more inertia, twice the friction)
   circle: closing 0.077 mm, max dev 0.208 mm, peak following error X 0.157 Y 1.022 mm, alarms: none

9. A late encoder interrupt (pins seen every 100 us), Y 300 mm at 75 mm/s
   defaults: invalid 381, stopped after 8.92 mm by ALARM (encoder on Y is missing edges)
   guessing, no limit ($314=0): invalid 29297, travelled 299.96 mm of 300
   no guessing, no limit: invalid 1001, stopped after 14.44 mm by a following-error alarm
```

What these say, with the model's caveats: backlash is what keeps lines from
closing (0.15 mm uncompensated, 0.01 mm compensated, if `$140`/`$141` match the
real play); circles don't slow down at their points; a diagonal tracks to
under 0.01 mm; hold stops at exactly the planned deceleration; reset lifts the
pen in 0.14 s; stall homing repeats to 0.01 mm. Mat slip is invisible to the
encoders and is not corrected (scenario 7): the test page in Calibrate is how
to see it.

**Vitro Studio against the firmware** (`make bridge`): the app's own
`CricutLink` from `src/machine/cricutLink.ts`, loaded unmodified, drives the
simulated machine in real time through a pipe standing in for Web Serial:

```
ok   connect: status answered, Idle                        0.0 s
ok   home (T0, mat to the page top, $H)                    3.7 s
ok   run a job: square and 72-point circle, pen down       22.2 s
ok   pause mid-job, resume, finish                         28.0 s
ok   stop mid-job: tool lifted, mat back at the page top   7.3 s
ok   jog, then Set page top here (homes where the mat is)  2.5 s
ok   console: $$ answered, $I answered                     0.0 s
link log: write failures or reconnects: 0
simport: pen-down waits of 20 ms or more: 8 (total 396 ms, longest 69 ms)
```

The pen-down waits are the eight pen-downs themselves (Z reaching the paper
and settling before the stroke starts); the machine never ran out of moves.

**Tests** (`make test`): 661,723 checks, 0 failures. Encoder decoding (all 16
transitions, jitter, missed edges at speed); number parsing and formatting;
settings ranges; the flash journal (40 saves through both pages, a power cut
halfway through a save); G-code from cricut.ts, cricutLink.ts, live.ts,
testPage.ts and InkCut's CutcutGo profile, and the errors; planner
conversions, axis limits, corner speeds, and over 3000 random blocks:
feasibility between neighbours and entry speeds that never fall when blocks
are added; and 24 integration tests against the plant, among them: status
parsed with Vitro Studio's own regular expressions, a whole Cricut writer
file, a true Bf count while held, `?` answered all through homing and a full
planner, hold and resume (with and without lifting), Ctrl-X mid-stroke,
a blocked carriage alarming and `$X`, homing from anywhere and homing with no
stop, T0/T1, a pen pressing without alarm, pen-down without dwelling, G4, the
load button, motors off, `$OL` polarity, settings across a power cycle,
missed edges reported, the encoder-fault alarm, and the default gains on a
mismatched plant.

## Verified and untested

Verified here (host only):

- the core compiles warning-free with `gcc -std=c99 -Wall -Wextra -Werror`,
  for 32-bit x86 (`-m32`), and for MIPS32r2 little-endian soft-float with
  clang (the PIC32's architecture); no floating point in it; about 58 KB of
  code and 23 KB of RAM at -O2 for MIPS;
- everything in the test and simulation lists above;
- Vitro Studio's link code works against it unchanged (in simulation).

Verified with XC32 v4.45 (free licence, -O1) and PIC32MX_DFP 1.6.369
(1 November 2026):

- the whole image builds and links: every register and bit name in
  `hal/pic32mx470` exists for the PIC32MX470F512L, and this directory's own
  files and `core/` compile with `-Wall -Wextra` and no warnings (the only
  warnings are unused parameters in Harmony's unmodified USB driver);
- 65.6 KB of the 440 KB of program flash, 24 KB of the 128 KB of RAM;
- the reset code is at 0x9D010000, where the bootloader jumps, the exception
  base at 0x9D011000, vector 4 (Timer1) goes to the control loop, 29 to USB
  and 33 (change notification) to the encoders, every other vector to the
  default handler; no configuration words are in the image;
- the UF2 is 288 blocks of 256 bytes, family 0x4d414b52, one unbroken run
  from 0x1D010000 to 0x1D022000: nothing below the bootloader's end, nothing
  near the settings pages at 0x1D07E000;
- the output-compare codes for every motor pin match Microchip's own device
  file (edc/PIC32MX470F512L.PIC): OC2, OC3, OC4 and OC5 are 11 in the groups
  of X, Y, the accessory and holder A, and OC1 is 12 in holder B's group.

XC32 v4.35's Linux installer fails its own integrity check (on a bundled PDF)
and removes itself; v4.45 installs and is what this was built with.

Untested, because the machine was not available:

- **the whole `hal/pic32mx470` layer on the chip**: what the registers do,
  as opposed to whether they exist;
- PWM through peripheral pin select, direction switching, holder B on OC1;
- the encoder interrupt and whether it keeps up (it should: priority 7, one
  PORTG read per edge; Y at 75 mm/s is 17.5 kHz of edges);
- the flash journal on real flash, and whether the UF2 bootloader leaves the
  two settings pages alone when it writes a new image;
- every gain, speed and acceleration default, every polarity and encoder
  channel default, the homing duty and stall threshold, the press limit;
- control-loop timing on the M4K at 96 MHz (estimated well under 10 % of
  each 1 ms tick).

## Building for the Cricut and flashing

You need: MPLAB XC32 (built with v4.45; v2.50 or later should do; the free licence is enough, the build
uses -O1), the PIC32MX device family pack (installed with MPLAB X, or from
packs.download.microchip.com), Python 3, make, and a checkout of CutcutGo
(github.com/virtualabs/cutcutgo) for its Harmony 3 USB stack and generated
configuration.

```
cd hal/pic32mx470
make XC32_DIR=/opt/microchip/xc32/v4.45 \
     DFP=/opt/microchip/mplabx/v6.20/packs/Microchip/PIC32MX_DFP/1.6.369 \
     CUTCUTGO=/path/to/cutcutgo
```

This compiles `core/`, this directory's files, and CutcutGo's Harmony
sources (unmodified: `initialization.c`, `tasks.c`, the USB driver, device
layer and CDC function, the clock, interrupt-controller and GPIO plibs, the
descriptors). This directory replaces CutcutGo's `app.c`/`app.h` (USB CDC to
the core), `interrupts.c` (only the USB vector; the encoder and control
vectors are in `hal_pic32.c`), `exceptions.c` (lets the motors go before
halting) and `main.c`. It is built with `-DBOOTLOADER_MODE`, so the
configuration words (clock, PLL, watchdog) stay the bootloader's, exactly as
CutcutGo's `cutcutgo_bl` build does.

The linker script is CutcutGo's `p32MX470F512H.bl.ld` (reset at
0x9D010000, that is physical 0x1D010000 after the 64 KB bootloader), with
program memory shortened by 8 KB so the image never reaches the settings
pages at 0x1D07E000-0x1D07FFFF; the Makefile derives it at build time. The
result is `build/vitro-servo.hex` and `build/vitro-servo.uf2` (UF2 family
0x4d414b52, base 0x1d010000, as `utils/cutcutgo_mkuf2.sh`).

With MPLAB X instead: start from CutcutGo's project, `cutcutgo_bl`
configuration; remove `src/grbl`, `src/hal`, `src/app.c`, `src/main.c`,
`src/reset.c`, `config/cutcutgo/interrupts.c` and `exceptions.c`; add
`core/*.c` and `hal/pic32mx470/*.c`; put `hal/pic32mx470` first in the
include directories; change the linker script's `kseg0_program_mem` length
from 0x6E000 to 0x6C000. Then run CutcutGo's `utils/cutcutgo_mkuf2.sh` on the
hex.

Flashing is as for CutcutGo: with USB connected, hold Pause and long-press
Power; the power LED lights red and the drive "CutcutGo" appears; copy the
UF2 onto it; the machine resets. Long-press Power to start it. Keep the
CutcutGo UF2 to go back to: the bootloader is not touched.

## Hardware bring-up checklist

Start safe and widen one step at a time. Use a serial terminal (or the
Vitro Studio console for everything except `!`, `~` and Ctrl-X, which it
refuses because they broke CutcutGo). Paper and pens off the machine until
step 8.

1. **Connect, motors off.** After flashing, a first boot has `$300=0`: no
   motor is driven, and the greeting says so. Check `?` answers
   `<Idle|MPos:0.000,0.000,0.000|...>`, `$I` and `$$` answer, and `$10=7`
   shows `Fe` and `Pw`. Leave it connected a while and check `?` never stops
   answering. Send `$D` twice: its last line, `[LOAD:...]`, is how much of
   each 1 ms tick the control loop takes on the chip (never measured before).
   Anything under about 30 % is comfortable; over 70 % means `$301` should
   come down before anything moves.
2. **Encoders by hand.** With the motors off they coast. Move each axis by
   hand and watch `?` (MPos) and `$E` (raw counts per channel):
   carriage right is +X, mat fed in is +Y, each holder down is -Z (after
   `T0` or `T1`). If an axis counts the wrong way, toggle bit 1 of its
   polarity (`$250`-`$253`). Push each holder and turn the accessory gear to
   see which `$E` channel moves; the schematic and CutcutGo disagree about
   the head (see [Open questions](#open-questions)); set `$262`/`$263` to the
   channels that move with holders A and B. Turning slowly must never raise
   the invalid count (third column of `$E`, `Ec:` in status); if it does,
   that channel's wiring or pin order is wrong.
3. **Drive polarity, open loop.** Still with `$300=0`, pulse each motor with
   `$OL=<motor>,<duty>,<ms>`, starting at `$OL=2,8,100` (holder A, 8 %,
   100 ms) and raising the duty until it moves. A positive duty must report a
   positive count (`[OL:Z (holder A),+n]`); if not, toggle bit 0 of its
   polarity. The duty where it first moves is its static friction: set
   `$200`-`$203` a little below it. Keep X away from its ends.
4. **Holder A alone, low gains.** `$152=0.5 $162=0 $172=2 $182=0 $192=0 $202=0`
   then `$300=4`. The holder should hold where it is without buzzing. Move it
   in small steps (`T0`, `G91`, `G1Z-0.5F300`, `G90`) and watch `Fe` and
   `Pw`. Raise Kp until it is stiff without singing, then Kd to stop any
   overshoot, then Ki a little. For Kff: during a slow constant-speed Z
   move, Kff is about `Pw` % divided by the speed in counts per ms. Then
   `$H`: holder A should rise to its top, stall gently (35 % duty), back off
   and settle at Z0. Then the same for holder B (`$300=12`).
5. **X.** `$300=13`, low gains as above, short moves away from the ends,
   then tune, then `$H` (Z both up, then X to its left stop). Watch the first
   homing with a hand on the power switch.
6. **Y.** `$300=15`, a mat loaded (load button or `$MAT`), short moves, then
   tune.
7. **Coordinated moves, pen up.** A square and a circle at F1500 with Z at 0:
   no shaking on diagonals, no stops at the circle's points. `$D` straight
   after gives the peak tick load while moving (encoder edges included). Try `!` and `~`
   mid-move, and Ctrl-X: it should stop, lift, and say hello again.
8. **Pen on scrap paper.** Z is now absolute: CutcutGo lost steps against the
   paper, so the old pen depth and hover may be off. Find the depth where
   the pen touches (`MPos` Z stops changing as you step down), set the pen
   depth a little below it (the press limit `$312` sets how hard it pushes)
   and the hover above it.
9. **The test page** from Calibrate in Vitro Studio: read the backlash from
   the vernier and set `$140` and `$141` to the whole play in mm; read slip
   per round trip (not corrected by the firmware). Draw the test page again
   to check.
10. **Speed.** Raise `$110`/`$111` and `$120`/`$121` while watching peak `Fe`
    and `Pw`; keep the output under about 80 % at full speed.

Settings are saved to flash a moment after each change, so this is done
once. If a firmware update erases them (unknown, see below), the motors are
off again: restore with the values written down from `$$`.

## Bring-up results

On the author's Cricut Maker 1, 1 and 2 November 2026, 0.1.0 then 0.1.1 and
0.1.2, driven through `tools/serial-bridge` (below).

What held up as designed: USB, the greeting and status; every motor's drive
and encoder polarity at their defaults (positive pulse, positive count);
holder A's encoder on channel 3 and B's on 4, as CutcutGo had them, not as
the schematic note said; homing by stall (4.6 s, every axis back within
0.014 mm); settings surviving a power cycle (the flash journal works); the
control loop at 1.1 % of each tick at rest and 5.3 % at most while drawing.

Measured on paper (the test page, read from a photo, so to about 0.1 mm):
X backlash and drift under 0.1 mm; Y drift under 0.1 mm over six 180 mm
round trips; Y backlash about 0.2 to 0.3 mm. Squares and circles close.
The speed page (rings, spirals, squares with diagonals and zigzags at 1500,
3000, 6000, 9000 and 12000 mm/min, bursts of pen-up travel at 12000 between
rows, registration crosses redrawn at the end) drew 12000 as cleanly as 1500
and the crosses landed on themselves. At cruise, X at 200 mm/s needed about
40 % output with under 0.08 mm following error, Y at 125 mm/s (mat loaded)
about 55 % with under 0.05 mm. Encoders miss the odd edge at those speeds
(27 on X, 196 on Y over the speed page); the guessing (`$313`) covers them.

What had to change, and why:

| Setting | Was | Now | Why |
|---|---|---|---|
| `$110`, `$111` | 6000, 4500 | 12000, 7500 | headroom measured above |
| `$150`, `$170` | 2.5, 11 | 2.2, 11 | 1.8 and 5 quieted a whine at drawing speed but let X wobble (a few tenths of a mm, 6 to 8 mm apart) where it reverses slowly on large circles at full speed; a comparison page of seven settings picked 2.2 and 11 by eye and ear |
| `$170` | 11 | 6 | later (15 November): the carriage rang at about 85 Hz, a loud buzz, coming back left at speed; recorded with `$TR`, the ringing was the derivative term, and 6 stopped it with no visible loss on paper |
| `$201`-`$203` | 10, 8, 8 | 6, 4, 4 | below where Y and the holders first move (open-loop pulses) |
| `$230`-`$233` | 1 | 3, 8, 3, 3 | at 1 count X and Y hunted at rest (a buzz) |
| `$302` | 4 | 18 | must cover twice the widest deadband, or a motor resting inside its deadband never counts as settled (0.1.1 makes this automatic) |
| `$25`, `$310` | 2000, 35 | 1000, 25 | homing was loud |
| `$312` | 40 | 20 | a pen needs little force |

Pen depth: the holder's spring hides first contact from the motor, so
stepping down and watching for the motor to stop doesn't find the paper.
Draw short dashes at stepped depths instead. With a fine marker in holder A,
the paper is above 8 mm: pen down 8.5, travel 5.

0.1.1 fixes what made the machine buzz and stick: a motor at rest that can't
close the last counts against friction (the rollers gripping the mat) lets
go after 300 ms instead of hunting for ever; a motor resting inside its
deadband counts as settled; `$300` is always taken at once; other settings
are taken whenever nothing is queued, not only once every motor has settled.

0.1.2: with the pen down, the holder stuttered through its gears (heard as a
louder gear noise on pen-downs). The pen's spring pushes the holder back, and
let go inside its deadband it was lifted out and grabbed again from nothing,
about ten times a second (reproduced in the simulation with a spring on the
holder). A holder inside its deadband now keeps the steady push that got it
there; X and Y still let go entirely.

0.1.3: hovering, a holder could grind for as long as it stood there (the
author's machine, after 0.1.2; most noticeable with the blade waiting over a
registration mark). 0.1.2's held push is whatever the integrator had when the
holder arrived, and coming up from the material that is still a push down,
into nothing: friction holds it until the gears or the carriage let it
creep, it leaves its band, is pulled back, arrives with another leftover
push, and goes round again. In the simulation, holder B hovering after cuts
held 3 % down and moved 16 µm (6 counts, its whole band); with `$315=2` it
holds nothing there and moves 1 µm, and a pen pressed into its spring holds
as steadily as before. The way a holder rests is now a setting, so it can be
compared on the machine without reflashing: `$315=1` is 0.1.2 exactly, `0`
is 0.1.1, `3` bleeds every held push to the least that holds (quietest at
hover in the simulation, but where friction is low a pen on its spring
chatters, so not the default). Also in 0.1.3: `$TR` records the loop tick by
tick for tuning on the machine; the load button acts as soon as nothing is
queued, not only once every motor has settled.

0.1.4: the first step to registering prints with the carriage's own sensor,
as Cricut's Print Then Cut does, instead of by eye: `$I2C` scans the
two-wire bus it hangs on, `$I2C=`/`$I2CW=` read and write its registers, and
`$PINS` reads the head connector's unidentified lines. Nothing else changes.

0.1.5: the device on that bus answered at 0x44 with ID 0x7D, an ISL29125
RGB light sensor (Intersil), off at power-up; switched on (`$I2CW=44,01,05`)
it read 5, 7 and 0 looking at the machine's white base: its light was off.
The schematic's switched 3.3 V to the head (POWER_STATE_OUT, a P-MOSFET whose
gate is pulled up) is the likely supply, its gate on one of the unidentified
lines, all of which read high. `$PINS=` drives them one at a time, and `$SR`
records the sensor against the carriage's position, for scanning marks.

0.1.6: none of RB14, RD8, RD9, pulled low or driven high, lit the light (the
sensor stayed at 5, 7, 0; lit by a phone it read 2518, 1946, 1339, so the
sensor itself works). The light's switch (POWER_TRIGGER on the schematic,
traced to no pin) must be another pin: `$SURVEY` finds the spare pins held
high, as that gate's pull-up holds it, and `$PIN=` pulls them low one at a
time while the sensor is read.

0.1.7: RF2 is the light's switch: pulled low, the sensor went from 1 to over
20,000 in its least sensitive range (every other spare pin did nothing).
`$LIGHT` switches it. A first sweep over a printed sheet saw print at about
half the paper's reading, with edges about 2 mm wide (the sensor's spot):
solid squares, not thin crosses, are what it can find. And USB output no
longer loses 64 bytes when the stack refuses a write (they were taken from
the output before the write was tried): a recording's data lost about one
line in a hundred that way.

Print then cut, on the author's machine (15 and 16 November, driven by Vitro
Studio and the serial bridge): 6 mm solid squares at the corners of the sheet,
each found by sweeping it both ways in X and Y with the light on and averaging
(which cancels the sensor's lag, about 12 ms). A whole square reads 5.2 to 5.6
mm wide through the sensor's spot. Laser printer margins cut marks near the
paper's edge on their outer side, so a cut-off mark is found from its inner
sides. The sensor sits about 23 mm right of the blade, measured by cutting
rings 1.5 mm around 35 printed discs and reading each ring against its disc;
the rings then came out even. The sensor is read in green only (one channel
keeps the samples 7 ms apart), where orange reads nearly as dark as black: a
coloured sheet needs white round its marks.

Flashing 0.1.1 over 0.1.0 kept every setting: the bootloader leaves the
settings pages alone. `$141=0.2` (Y backlash) was set afterwards, at rest
with the mat out, and taken quietly.

Still to do: acceleration (`$120`, `$121`) measured the same
way as speed; Vitro Studio's feed limit (`FEED_MAX`, 5000) raised to match.

### The serial bridge

`tools/serial-bridge/Start Cricut bridge.bat` runs `bridge.ps1` (Windows
PowerShell, nothing to install): it finds the Cricut by its USB IDs, streams
lines appended to `in.txt` with GRBL's character counting, and logs
everything to `out.log`. `?`, `!`, `~` and `^X` go at once; `^CLEAR` empties
the queue; `^RELOAD` restarts the script. Only one program can hold the
port, so disconnect Vitro Studio first.

`tools/serial-bridge/scope.py` (Python 3 with numpy; matplotlib for
`--plot`) reads the `$TR` recordings out of `out.log`: `python3 scope.py
out.log` for the last one, `--all` for every one, `--csv` and `--plot` to
look closer, `--from` to skip the start.

## Using it from Vitro Studio

Vitro Studio (the author's plotting app, which drives the Cricut over Web
Serial) asks `$I` when it connects and, seeing vitro-servo, uses what
CutcutGo lacked: Pause is `!` and Resume `~`, STOP holds and then sends
Ctrl-X and brings the mat back to the page top from the reported position,
jobs are streamed by the firmware's own planner count (no timing model), the
console takes `!`, `~`, `$RST` and `$SLP`, speeds run to 12000 mm/min and
travel goes diagonally. `make bridge` runs the app's own link code against
this firmware's core and a model of the machine.

Other GRBL senders should work as they do with GRBL 1.1: send-response or
character counting (the input buffer is 1023 bytes, `[OPT:,127,1023]`).
Things to know:

- **Z is absolute,** per holder, in mm from the top (`$H` sets the top).
  Re-find pen depth and hover after switching from CutcutGo (see the
  README's pen depth note: the holder's spring hides first contact).
- **ALARM:1** means a following error or missing encoder edges, and `$X`
  clears it; no power cycle is needed for anything.
- `$H` lifts both holders and homes X; Y is set to 0 where the mat is.
- Feeds are honoured as written (no 1500 to 5000 clamp), up to `$110` and
  `$111`. A sender that writes `F10` gets 10 mm/min.

## Hardware facts found

Checked against CutcutGo's source, its reverse-engineered schematic (Rev 2)
and the PIC32MX470 data sheet. Differences from the list in the brief are
marked **(differs)**.

- **(differs)** CutcutGo routes holder B (TOOL2, RB6/RD5) to **OC2, the same
  output compare as X**: on those pins the PPS code 0b1011 selects OC2. X and
  holder B could never have different duties (CutcutGo only moved one motor
  at a time, so it didn't show). OC1 is free and reachable from the same pins
  (code 0b1100); this firmware uses it. X OC2, Y OC3, holder A OC5 and the
  accessory OC4 are as in CutcutGo.
- **(differs)** CutcutGo's encoder interrupt reads PORTG once per motor and
  checks CNSTATG between reads; a read clears the change status, so an edge
  on one encoder arriving with an edge on another could be dropped. Some of
  the "lost counts" may come from this rather than from speed.
- Motor drivers: three Allegro **A4950E** (X, Y, accessory; 40 V, 3.5 A) and
  one **A4954** dual bridge (both holders), on **12 V**, with 0.24 Ω sense
  resistors (current limit set by VREF, which the schematic leaves
  unconnected).
- Slow decay as in `hal_motor_set_direction`: one input high, the other
  pulsed, so the drive share is 1 - PWM duty (CutcutGo's "speed" 800 was the
  fastest, 2300 the slowest). CutcutGo's X pin names are swapped (its
  `PWM_IN1` is the IN2 pin), so for X its "CW" is the bridge's reverse.
- The accessory channel's encoder is labelled **"rotary encoder (Gear in
  Tool B)"** on the schematic, and its motor sits on one of the big A4950s:
  the Adaptive Tool System drive, almost certainly.
- Encoder counts: **8 per CutcutGo step** (`hal_motor_step`), so X 94.08,
  Y 233.12, holder A 89.28, holder B 346.08 counts per mm. CutcutGo's gear
  ratio comments in `config.h` imply about 296 counts per motor turn for X
  and 363 for Y, which can't both be right for one motor type.
- The head connector (J500) carries a **two-wire bus, SCL on RA2 and SDA on
  RA3** (the schematic's pins 58 and 59), for the carriage's sensor (the one
  Cricut's Print Then Cut reads its marks with; CutcutGo lists it as a colour
  sensor to support some day). An earlier note here put it on RG2/RG3, which
  on this part are USB D+ and D-. `$I2C` (0.1.4) scans it.
- The power button is on **RF3, the USBID pin** of this part (works, read as
  a port pin).
- Logo and pause LEDs: CutcutGo's code has logo RB11, pause RB10; the
  schematic has them the other way round.
- Flash: **4 KB pages, 512-byte rows**, 20,000 erase cycles; a page erase
  takes 22 to 29 ms and **stalls the CPU** (interrupts included), so settings
  are saved only with every motor braked and still.
- Clock: the PLL settings in CutcutGo's standalone build (input /4, x24, USB
  PLL /4) mean a **16 MHz crystal**, SYSCLK 96 MHz, PBCLK 48 MHz; in the
  bootloader build these come from the bootloader's configuration words.
- The change-notification interrupt is one vector for all ports, with a flag
  per port (CNB 13, CND 15, CNF 17, CNG 18 in IFS1), and is persistent.
- CutcutGo's status report printed PORTG right after the state name
  (`<Idle53199|...`), a debugging leftover; Vitro Studio's parser tolerates
  it.
- CutcutGo clamps feed to 1500 to 5000 mm/min in its stepper, not through a
  GRBL setting.

## Open questions

- **Head encoders.** Settled on the machine: CutcutGo is right (holder A on
  RG12/13, holder B on RG14/15, the accessory on RG8/9); the schematic's head
  connector note is not.
- **Pause and logo buttons**: active high or low? CutcutGo never used them.
  Off by default (`$330=3`); check `Pn:H`/`Pn:S` in status before enabling.
- **Does the UF2 bootloader erase the whole application area** when it writes
  a new image? Settled on the machine: no. Flashing 0.1.1 over 0.1.0 and
  0.1.2 over 0.1.1 kept every setting (0.1.3 adds `$315` at its default).
- **What does a software reset do** after the shutdown sequence: settled on
  the machine. `$SLP` and a long press of Power lift the tools, reset, and the
  bootloader waits for the power button, as with CutcutGo.
- **A4950 current limit**: VREF's connection, so the real stall current and
  how hard homing and pressing really push.
- **The motors' real speed, inertia and friction**: the plant table is still
  a guess. On the machine, X needs about 40 % output at 200 mm/s and Y about
  55 % at 125 mm/s with a mat loaded; Y and the holders start moving at 4 to
  8 % (from `$OL`).
- **The head sensors**: an ISL29125 RGB light sensor at 0x44 on the RA2/RA3
  bus (ID 0x7D), under a light switched by RF2 (low is on). The UNKNOWN
  lines on RB14, RD8, RD9 are not the light (a pen or blade presence
  switch?).
- **Mat slip** under the rollers: the encoders can't see it. The head's
  sensor might, in a later phase (mat edge detection).
- **Y buzzing at rest.** On one session the rollers, holding still, buzzed
  about a tenth of a millimetre at about 26 Hz, and once failed to count as
  settled at one spot (a move then never finished until Ctrl-X). A wider Y
  deadband (`$231`) may be the cure.
- **Reading the sensor in all three colours**, and taking the brightest for
  each sample, so black marks stand out on any coloured sheet; at the cost of
  a reading every 20 ms or so instead of 7.
- **The RN4678's UART** (which UART, which pins, and its configuration).

## Later phases

Left as plans, not code:

- **Arcs (G2/G3), G92, jogging (`$J=`), feed override.** Arcs would be cut
  into segments in the line executor with a resumable iterator (a line can
  then queue many blocks while waiting for room). The planner already takes
  short segments without stopping.
- **The accessory motor and blade steering.** Channel 4 has PWM and channel 2
  an encoder already; make it a fifth servo motor, then steer it from the
  interpolator's direction of travel (the rotary and knife blades of the
  Adaptive Tool System), with its own homing (an index? to be found).
- **Bluetooth.** The RN4678 on a UART in transparent mode, its bytes fed into
  the same `proto_rx` as USB (a second input channel with its own output
  ring).
- **The Cricut button starting jobs, and jobs without a computer.** Store a
  job in flash (an upload command over the link, a few hundred KB free), then
  the logo button runs it through the same line executor. Reading a USB
  drive would need USB host, which the Maker's port does not offer.
- **Mat detection** with the head sensor, to load the mat to its edge and to
  correct slip.
- **Auto-tuning**: `$OL` measurements of each motor's speed constant and
  friction turned into Kff and Kfc, and a relay-feedback test for Kp/Kd.

## Licence and credits

MIT (see LICENSE). The hardware layer is ported from CutcutGo's HAL (MIT,
Copyright (c) Damien Cauquil) and builds against CutcutGo's Harmony
configuration and Microchip's Harmony 3 USB stack, which keep their own
licences. No GRBL code is used: CutcutGo's `grbl/` folder is GPLv3, and the
planner, interpolator, parser and protocol here were written from the GRBL
protocol's documented behaviour and the standard junction-deviation and
trapezoid planning ideas, not from its source.
