# cricut-maker-servo

**vitro-servo**: open-source firmware that turns a first-generation Cricut
Maker into a closed-loop pen plotter and cutter, driven over USB with
GRBL-style G-code.

The Maker's motors are DC motors with encoders, not steppers. vitro-servo
runs them as what they are: servos, each with its own position loop, moved
together along a planned path with acceleration. It replaces the
application firmware of [CutcutGo](https://github.com/virtualabs/cutcutgo)
(the open firmware that first freed the Maker from Design Space) and keeps
CutcutGo's bootloader, its USB identity and its GRBL 1.1 protocol, so
CutcutGo's tools keep working.

On the author's machine it draws at up to 200 mm/s, its test marks repeat to
within about a tenth of a millimetre, and a registration mark redrawn after a
page of fast travel lands exactly on the first.

> **Status: 0.1.4, early.** It runs on one machine and has been tuned on that
> one machine. It has drawn test pages, speed tests and full plots there.
> Everything in it is plainly written down, and the bring-up below is designed
> to catch a wrong guess before it can do harm, but this is still new
> firmware for a machine it was not designed for. You use it at your own
> risk.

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
- **Settings in flash.** GRBL-style `$` settings, kept across power cycles
  and firmware updates.
- **Measured, not guessed.** Commands to read the encoders (`$E`), the
  servos and the control loop's load (`$D`), and to pulse a motor open-loop
  (`$OL`) make bring-up and tuning a matter of reading numbers.

## What you need

- A **Cricut Maker, first generation** (main board "Champagne",
  PIC32MX470F512L). Not the Maker 3, the Explore or the Joy.
- **CutcutGo's UF2 bootloader already on it.** Installing that bootloader
  erases Cricut's own firmware for good and takes a PIC programmer (a PICkit,
  or a Raspberry Pi running Pickle). Follow
  [CutcutGo's instructions](https://github.com/virtualabs/cutcutgo). If your
  Maker runs CutcutGo today, you have the bootloader.
- **CutcutGo's own UF2** kept somewhere, to go back to. The bootloader is
  never touched by this firmware, so you can always go back.
- A serial terminal or a GRBL sender for the first steps. On Windows,
  `tools/serial-bridge` (below) needs nothing installed.

## Install

1. Download `release/vitro-servo-0.1.4.uf2` (check it against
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
  carriage needed more damping at full speed (`$150=2.2`, `$170=11`), the
  rollers a wider deadband with the mat loaded (`$231=8`), and the friction
  feed-forward set below where each motor first moves under `$OL`
  (`$201=6`, `$202=4`, `$203=4`).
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
| `$SLP` | lift both holders and switch off |

Everything else (G-code supported, every setting, status fields, alarms) is in
[docs/REFERENCE.md](docs/REFERENCE.md).

The author drives it from **Vitro Studio**, a generative-drawing app. With
vitro-servo it uses real hold, resume and stop, and runs at the full speed.

### The serial bridge (Windows)

`tools/serial-bridge/Start Cricut bridge.bat` opens the Cricut's port with
Windows PowerShell (nothing to install) and streams any lines appended to
`in.txt`, logging every line sent and received to `out.log`. It's handy for
scripting tests, and it's how this firmware was brought up remotely. Only one
program can hold the port at a time.

### Test pages

`examples/` has the three pages used to bring the author's machine up, as
G-code for holder A with a pen at 8.5 mm and travel at 5 mm (edit the Z
values for yours):

- `testpage.gcode`: backlash and drift verniers in X and Y, plus squares and
  circles drawn both ways. Read a vernier where a pair of marks lines up, to
  0.1 mm.
- `speed-curves.gcode`: rings, spirals, squares with diagonals and zigzags at
  1500 to 12000 mm/min, with bursts of fast travel between rows and
  registration crosses redrawn at the end. Needs an 11 × 17 in sheet.
- `carriage-damping.gcode`: the side of a large circle at full speed with
  seven carriage gain settings, labelled A to G. It changes `$150` and `$170`
  as it goes and leaves them at E (2.2 and 11), the author's pick; set yours
  afterwards.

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
motor bridges with PWM routed by peripheral pin select and decodes all five
encoders in one interrupt. The same core runs on the host against a model of
the machine (`sim/`), which is how it was developed and is how it is tested.
On the machine the control loop uses about 2 % of each tick at rest and
about 5 % while drawing.

## Credits and licence

MIT; see [LICENSE](LICENSE). By Elijah Davis, Vitro Media Lab.

The hardware layer is derived from **CutcutGo** by Damien Cauquil
([virtualabs/cutcutgo](https://github.com/virtualabs/cutcutgo), MIT): its
pin map, its reverse engineering of the Maker, and its bootloader, without
which none of this would run. The build uses CutcutGo's Harmony configuration
and Microchip's Harmony 3 USB stack, under their own licences. No GRBL code
is used: the planner, parser and protocol were written from GRBL's documented
behaviour.

Not affiliated with or endorsed by Cricut, Inc. "Cricut" and "Cricut Maker"
are trademarks of their owner, used here only to say what this runs on.
