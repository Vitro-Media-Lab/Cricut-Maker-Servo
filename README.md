# Cricut Maker Servo (vitro-servo)

**Open-source closed-loop servo firmware for the first-generation Cricut
Maker (the Maker 1).** It turns the Maker into a fast, quiet pen plotter and cutter that
takes GRBL-style G-code over USB, with no account, no cloud and no Design
Space. It can also do print-then-cut: it reads printed registration marks
with the carriage's own light sensor.

The Maker's motors are DC motors with encoders, not steppers. vitro-servo
runs them as what they are: servos, each with its own position loop, moved
together along a planned path with acceleration. It replaces the
application firmware of [CutcutGo](https://github.com/virtualabs/cutcutgo),
the open firmware that first freed the Maker from Design Space. It keeps
CutcutGo's bootloader, its USB identity and its GRBL 1.1 protocol, so
CutcutGo's tools keep working and you can switch back at any time.

On the author's machine it draws at up to 200 mm/s, its test marks repeat to
within about a tenth of a millimetre, a registration mark redrawn after a page
of fast travel lands on the first, and printed sticker sheets are cut to
their marks.

> **Cricut Maker 1 only.** The original Cricut Maker (model CXPL301, main
> board "Champagne", PIC32MX470F512L), with CutcutGo's bootloader installed.
> It does not run on the Maker 3, the Explore, the Joy or the Venture, whose
> electronics are different.

> **Status: 0.1.7, early.** It runs on one machine and has been tuned on that
> one machine, where it has drawn test pages, speed tests and full plots and
> cut printed sticker sheets. Everything in it is written down, and the
> bring-up below is designed to catch a wrong guess before it can do harm,
> but this is still new firmware for a machine it was not designed for. You
> use it at your own risk.

## Contents

- [What it does that CutcutGo doesn't](#what-it-does-that-cutcutgo-doesnt)
- [How it relates to CutcutGo](#how-it-relates-to-cutcutgo)
- [What you need](#what-you-need)
- [Install](#install)
- [First steps](#first-steps)
- [Using it](#using-it)
- [Print then cut](#print-then-cut)
- [Building from source](#building-from-source)
- [How it's built](#how-its-built)
- [Credits and licence](#credits-and-licence)

## What it does that CutcutGo doesn't

- **Coordinated motion.** X and Y move together along each line, with a
  look-ahead planner, acceleration and corner speeds. Diagonals don't shake
  and curves don't stop at every point. CutcutGo moved one axis at a time,
  eight encoder counts per step.
- **Speed.** Drawn cleanly at 25 to 200 mm/s on the carriage (12000 mm/min;
  the rollers top out at 125 mm/s), measured on paper. CutcutGo clamps to
  5000 mm/min.
- **Hold, resume and reset that work.** `!` decelerates along the path and
  lifts the pen; `~` lowers it and carries on. Ctrl-X stops under control,
  lifts both holders, empties the queue and is idle again in a fraction of
  a second. On CutcutGo a reset leaves the machine dead until it is switched
  off.
- **A real position.** Status reports carry the encoder position and a true
  count of the queued moves, and USB is never left unread.
- **The carriage's sensor and light.** The head carries an RGB light sensor
  (an ISL29125 on a two-wire bus) and a light under it, both unused by
  CutcutGo. vitro-servo switches the light (`$LIGHT`) and records the sensor
  against the encoders while the carriage moves (`$SR`), which is what
  finding printed registration marks takes.
- **Quiet holders.** A pen or blade holder resting in place holds still
  instead of grinding (`$315`).
- **Settings in flash.** GRBL-style `$` settings, kept across power cycles
  and firmware updates.
- **Measured, not guessed.** Commands to read the encoders (`$E`), the
  servos and the control loop's load (`$D`), to pulse a motor open-loop
  (`$OL`) and to record the control loop tick by tick (`$TR`) make bring-up
  and tuning a matter of reading numbers.

## How it relates to CutcutGo

This is a separate firmware, not a fork. CutcutGo is GRBL adapted to the
Maker. vitro-servo is a new core (planner, interpolator, servo loops,
G-code parser, protocol, simulator and tests) written for the Maker's servo
motors, on top of a hardware layer ported from CutcutGo's. It depends on
CutcutGo for its bootloader (installing that is the one-time step that frees
the machine), its reverse engineering of the Maker, and its USB
configuration at build time. Everything that talks to CutcutGo over USB
(Inkscape-CutcutGo, InkCut, a GRBL sender) talks to vitro-servo the same way.

## What you need

- A **Cricut Maker 1**: the first-generation Maker, model CXPL301 (main
  board "Champagne", PIC32MX470F512L). Not the Maker 3, the Explore, the Joy
  or the Venture.
- **CutcutGo's UF2 bootloader already on it.** Installing that bootloader
  erases Cricut's own firmware for good and takes a PIC programmer (a PICkit,
  or a Raspberry Pi running Pickle). Follow
  [CutcutGo's instructions](https://virtualabs.github.io/cutcutgo/setup.html).
  If your Maker runs CutcutGo today, you have the bootloader.
- **CutcutGo's own UF2** kept somewhere, to go back to. This firmware never
  touches the bootloader, so you can always go back.
- A serial terminal or a GRBL sender for the first steps. On Windows,
  `tools/serial-bridge` (below) needs nothing installed.

## Install

1. Download `release/vitro-servo-0.1.7.uf2` (check it against
   `release/SHA256SUMS.txt` if you like).
2. With USB connected, **hold Pause and long-press Power**. The power light
   turns red and a drive called **CutcutGo** appears.
3. Copy the UF2 onto that drive. The machine resets.
4. **Long-press Power** to start it.

To go back, do the same with CutcutGo's UF2.

## First steps

On a first boot **every motor is off** (`$300=0`), and the greeting says so.
Bring it up one step at a time with the checklist in
[docs/REFERENCE.md](docs/REFERENCE.md#hardware-bring-up-checklist):
encoders by hand, then each motor's direction with short open-loop pulses,
then one motor at a time under control, homing, coordinated moves, and only
then a pen on paper. It is written so that each step catches what would make
the next one dangerous.

`settings/author-maker1.txt` holds the settings the author's machine ended up
with. They make a good starting point, but check directions and channels on
your own machine first (steps 2 and 3): they can differ between machines.
Paste the lines into a serial terminal; each is saved as it is taken.

Things learnt on the way that will save you time:

- **Pen depth.** The pen holder is sprung, so the motor doesn't feel the pen
  touch the paper. Find the depth by drawing short dashes at stepped depths
  and seeing which ones draw. A fine marker on the author's machine reached
  the paper above 8 mm. It draws at 8.5 mm and travels at 5 mm.
- **Gains.** The defaults are tuned on a model. On the real machine the
  carriage wanted `$150=2.2` and `$170=6` (at 11 it rang at about 85 Hz,
  a loud buzz, coming back left at speed), the rollers a wider deadband with
  the mat loaded (`$231=8`), and the friction feed-forward set below where
  each motor first moves under `$OL` (`$201=6`, `$202=4`, `$203=4`).
- **Homing** is by stall. `$25=1000` and `$310=25` make it quieter.

## Using it

Over USB it is a GRBL 1.1 machine (VID 0x04D8, PID 0x000A, the same as
CutcutGo). Lines get `ok` or `error:N`. The input buffer is 1023 bytes, so
character-counting senders can stream. Z is absolute and per holder: `T0`
selects holder A (pens), `T1` holder B (blades). Z0 is the top after `$H`,
and negative is down. The mat loads and unloads with the load button or
`$MAT`.

| Realtime | |
|---|---|
| `?` | status, with the real position (`MPos`) and queue (`Bf` with `$10=3`) |
| `!` / `~` | hold (decelerate, lift the pen) / resume |
| Ctrl-X | stop under control, lift, empty the queue |

| Bring-up and diagnosis | |
|---|---|
| `$E` | raw encoder counts, invalid and guessed transitions, per channel |
| `$D` | per motor: target, actual, error, output; then the control loop's load |
| `$OL=motor,duty,ms` | open-loop pulse (motor 0 X, 1 Y, 2 holder A, 3 holder B, 4 the accessory gear; duty up to 30 %, up to 500 ms); prints how far it moved |
| `$TR=mask,ms` | record the control loop tick by tick, for tuning |
| `$SLP` | lift both holders and switch off |

| The carriage's sensor | |
|---|---|
| `$LIGHT=1` / `$LIGHT=0` | the light under the sensor on or off |
| `$I2C`, `$I2C=`, `$I2CW=` | scan, read and write the two-wire bus the sensor is on |
| `$SR=ms` then `$SR` | record the sensor against the carriage's position while moves run, then send the recording |

Everything else (G-code supported, every setting, status fields, alarms) is in
[docs/REFERENCE.md](docs/REFERENCE.md).

The author drives it from **Vitro Studio**, his own drawing and sticker app,
which uses real hold, resume and stop, runs at the full speed, and does the
print-then-cut below. Any host that speaks GRBL can drive it.

### The serial bridge (Windows)

`tools/serial-bridge/Start Cricut bridge.bat` opens the Cricut's port with
Windows PowerShell (nothing to install) and streams any lines appended to
`in.txt`, logging every line sent and received to `out.log`. It's handy for
scripting tests, and it's how this firmware was brought up remotely. Only one
program can hold the port at a time. `sensor.py` and `scope.py` read `$SR`
and `$TR` recordings from the log.

### Test pages

`examples/` has the pages used to bring the author's machine up, as G-code
for holder A with a pen at 8.5 mm and travel at 5 mm (edit the Z values for
yours):

- `testpage.gcode`: backlash and drift verniers in X and Y, plus squares and
  circles drawn both ways. Read a vernier where a pair of marks lines up, to
  0.1 mm.
- `speed-curves.gcode`: rings, spirals, squares with diagonals and zigzags at
  1500 to 12000 mm/min, with bursts of fast travel between rows and
  registration crosses redrawn at the end. Needs an 11 × 17 in sheet.
- `carriage-damping.gcode`: the side of a large circle at full speed with
  seven carriage gain settings, labelled A to G.
- `noise-test.gcode`: each motor on its own, then pen up and down, to find
  what makes a noise.
- `sensor-scan-test-page.pdf`: squares and bars of known sizes for seeing
  what the carriage's sensor can find (print at actual size).

## Print then cut

The host prints a sheet with four solid squares near its corners (6 mm
worked well), the sheet goes on the mat, and the carriage's sensor finds
each square by sweeping across it both ways with the light on. A fit through
the four corrects the cut for where the sheet really is: shifted, turned,
or printed slightly large or small.

What the author's machine taught:

- **Solid squares, not crosses.** The sensor's spot is 2 to 3 mm wide, so
  thin lines barely register. Sweep both ways and average, to cancel the
  sensor's lag.
- **The sensor is not the blade.** It sits about 23 mm to the right of the
  blade. Measure that offset once by cutting circles around printed discs
  and reading how far each ring sits off its disc.
- **Laser printer margins.** Marks closer to the edge than the printer can
  print come out cut off on their outer side. Their inner sides are still
  where they belong, so find the mark from those.
- **Keep white around the marks.** The sensor is read in green, where black
  stands out against white. Orange and red read dark in green too, so leave
  a few millimetres of white around each mark on a coloured sheet.

## Building from source

Host tests and the simulation need only gcc and make:

```
make test     # unit and integration tests against a model of the machine
make sim      # simulated squares, circles, diagonals, hold, reset, homing
make check    # tests, plus compile checks for 32-bit, MIPS32 soft-float and the PIC32 layer
```

The firmware image needs Microchip's free **MPLAB XC32** (built with v4.45;
the v4.35 Linux installer fails its own integrity check), the **PIC32MX
device pack**, and a **CutcutGo checkout** for its Harmony USB stack and
linker script:

```
cd hal/pic32mx470
make XC32_DIR=/opt/microchip/xc32/v4.45 \
     DFP=/path/to/PIC32MX_DFP/1.6.369 \
     CUTCUTGO=/path/to/cutcutgo
```

This gives `build/vitro-servo.hex` and `build/vitro-servo.uf2`. Details,
including the MPLAB X route, are in
[docs/REFERENCE.md](docs/REFERENCE.md#building-for-the-cricut-and-flashing).

## How it's built

Portable C99 with no floating point (`core/`): a G-code parser, a look-ahead
planner, a 1 kHz interpolator, a PID position loop per motor with velocity
and acceleration feed-forward, homing by stall, and following-error and
encoder-fault alarms. A thin hardware layer (`hal/pic32mx470/`) drives the
motor bridges with PWM routed by peripheral pin select, decodes all five
encoders in one interrupt, and talks to the carriage's sensor over a
bit-banged two-wire bus. The same core runs on the host against a model of
the machine (`sim/`), which is how it was developed and is how it is tested.
On the machine the control loop uses about 2 % of each tick at rest and
about 5 % while drawing.

## Credits and licence

MIT; see [LICENSE](LICENSE). By Elijah Davis,
[Vitro Media Lab](https://github.com/Vitro-Media-Lab).

The hardware layer is derived from **CutcutGo** by Damien "virtualabs"
Cauquil ([virtualabs/cutcutgo](https://github.com/virtualabs/cutcutgo), MIT):
its pin map, its reverse engineering of the Maker, and its bootloader,
without which none of this would run. The build uses CutcutGo's Harmony
configuration and Microchip's Harmony 3 USB stack, under their own licences.
No GRBL code is used: the planner, parser and protocol were written from
GRBL's documented behaviour.

Not affiliated with or endorsed by Cricut, Inc. "Cricut" and "Cricut Maker"
are trademarks of their owner, used here only to say what this runs on.
