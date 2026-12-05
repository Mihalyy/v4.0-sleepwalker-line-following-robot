# Sleepwalker firmware (v0.3.0)

Firmware for the Sleepwalker line follower (BINUS Robotics Cup, 17 Dec 2026).
Black Pill STM32F401CC, 16 x TCRT5000 through a CD74HC4067 mux, TB6612FNG, JGA25-370 encoder motors,
removable I2C OLED + 3 buttons, passive buzzer. Pin map = `Line Following Robot V4.0.md`, section 6.3.

**Status:** v0.2.0 built clean (PlatformIO, STM32duino core 3.0.0: 103 KB flash, 33 KB RAM). The v0.3.0 changes
were syntax-checked with a host compiler, but **not built with PlatformIO yet**: run a Build before you flash. The line logic was
checked in the browser simulator (`../simulator/sleepwalker_simulator.html`) on the real BRC arena map.
**It has not run on real hardware yet.** Expect to tune things.

v0.2.0 adds what the BRC arena needs: automatic black/white switching inside the black boxes, a junction plan
(S/L/R per junction plus checkpoints), a wheel-nudge start for the black START box, and an encoder-limited
calibration sweep.

v0.3.0 adds corner handling for the BRC tracks (section 6c): a corner memory, a pivot that stops on the line,
acute (130°+) corners, and encoder-measured gaps. **Settings version went from 2 to 3, so the first boot
loads defaults: calibrate again and re-enter any values you changed.**

---

## 1. Install, build, flash

1. Install **VS Code** and the **PlatformIO IDE** extension.
2. PlatformIO > *Open Project* > this folder (the one with `platformio.ini`).
   The first build downloads the ST STM32 platform, the toolchain and the U8g2 library.
3. Connect the **ST-LINK V2** to the Black Pill: SWDIO, SWCLK, GND, 3V3.
4. Click **Upload** (the → arrow in the status bar).
5. Serial console: plug the Black Pill's **USB-C** into the PC and click **Monitor** (the plug icon), 115200.
   Type `help`. A USB-UART adapter on main board **J5** (A2 TX, A3 RX) works too.

If the build complains about `Uart` or `HardwareSerial`, update the platform: PIO Home > Platforms > Updates.

## 2. Safety notes

- **Lift the wheels** for the motor test, the FF auto-cal and the `pwm` / `spd` commands.
- **Don't press the Black Pill KEY button**: it shorts PA0, which is the sensor signal.
- Typing any serial command stops a run or a motor test.
- Battery guard: a warning beep below 10.5 V, and the robot stops below 9.9 V (only when a battery is
  detected; on USB power the voltage reads 0 and the guard is off).
- Power-on tune (drone-ESC style): three rising notes, then one short beep per LiPo cell (3 for the 3S),
  then a long "ready" beep. A pack under 10.5 V ends with the low-battery tone instead. On USB power
  only the three notes play. The J7 buzzer is low-trigger, so PB14 idles HIGH.

## 3. Breadboard bring-up (before the PCBs arrive)

Everything below works with partial hardware. With no display, use the serial console.

| What you have wired | Test | What should happen |
|---|---|---|
| Black Pill only | `status` | Firmware version, `vbat=0.00 V (no battery)`, `display=no` |
| + buzzer on PB14 | `beep` | Three rising tones |
| + one TCRT5000 on PA0 (no mux) | `stream raw` | All 16 numbers are the same sensor. Higher over white, lower over black. `stream off` to stop |
| + mux | `ch 5` | 20 readings of mux channel 5 (sensor C1) |
| + TB6612 + motors | `pwm 300 0`, `pwm 0 300` | Left, then right wheel turns for 2 s. If one goes backwards, `set invl yes` / `set invr yes` |
| + encoders | `mtest` | Runs each motor forward and back. Forward must count **+**. If not, `set encinvl yes` / `set encinvr yes` |
| encoders OK | `enc reset`, turn a wheel exactly 10 times by hand, `enc` | counts / 10 = **cpr** (`set cpr 422` for example) |
| encoders + cpr OK | `fftest` | Measures how fast the wheels go at 50 % PWM and sets `ffl` / `ffr` |
| all of that | `set spdmode encoder` | Closed-loop wheel speed. `spd 300 300` should hold about 300 mm/s |
| OLED + buttons | power up | Menu appears. The OLED is found automatically, even without the DET wire |

Run `save` after changing settings, or they are lost at power-off.

Wing load resistor test (doc 9, open decision): put the sensor on white, on black tape and half on the edge,
and read `stream raw` (12-bit, 4095 = 3.3 V). You want a big white/black gap that doesn't saturate at 4095.

## 4. Display board and buttons

Buttons: **BTN1 = Prev, BTN2 = Next, BTN3 = OK, hold OK = Back** (or cancel an edit).
To change a value: select it, OK, Prev/Next (hold to repeat, it speeds up), then OK. A `*` in the title
means there are unsaved changes; use **Save settings**.

```
Run                  -> READY screen (see section 5)
Calibrate (auto)     robot pivots left/right over the line for 2 s
Calibrate (hand)     sweep the sensors over the line by hand, OK when done
Sensor view          16 live bars, line position marker (OK = raw/calibrated view)
Plan >               Edit plan, Start at CP, Branch (default move), Auto invert, Nudge start, Junct gap mm, Move hold mm
PID & speed >        Kp, Ki, Kd, Base speed, Max speed, Turn slow, Accel
Line logic >         Branch, Gap mm, Finish mm, Threshold, Search spd, Lost time, Line color, Amb cancel, Auto arm
Checkpoint >         Red surface test, Checkpoint on/off, CP sensors, CP grey lo/hi, CP min mm
Motors >             Motor test, Encoder view, FF auto-cal, Speed ctrl, FF L/R, Wheel Kp/Ki, Deadband,
                     Wheel dia, Enc CPR, Flip mot L/R, Flip enc L/R, Cal PWM
Tests >              Sensor view, Motor test, Encoder view, FF auto-cal, Red surface test, Buzzer
System >             Buzzer, Telemetry, Vbat scale, Save settings, Load defaults
Save settings
```

Calibration, settings and PID values are all saved together in flash. *Load defaults* keeps the calibration.

## 5. Starting a run (the display must come off)

The display counts as a distraction, so the robot starts without it:

1. With the display on: calibrate on a plain stretch of the real track and **Save settings**.
2. Choose **Run**. The READY screen appears.
3. **Unplug the display.** The robot beeps once and is **armed** (blue LED blinks fast).
4. Start it, either way:
   - **In the black START box:** turn either wheel backwards by hand about 1/8 turn. Two beeps, then it goes 1 s later.
   - **On a line (retry at a checkpoint):** place it so one clean line is under the centre. After 1 s, two beeps and it goes.

Other ways to start:
- *Power on with no display* (S1): the robot arms by itself, so place it and it goes.
- *READY screen, OK*: starts after 3 s with the display still on (for bench tests).
- Serial: `arm` (start when placed) or `run` (start in 3 s).

**Retry:** when the robot stops (line lost, all-black, lifted), it re-arms after 1 s. Pick it up, put it on the
checkpoint, and it starts again when it sees the line. If it doesn't, switch S1 off and on.
Plugging the display back in cancels arming and shows the menu.

Ask at the Technical Meeting (5 Dec) whether starting by nudging a wheel / placing the robot is allowed. If the referee wants a
start signal, a start button or a hand-wave trigger can be added.

## 6. How it follows the line

- 500 Hz loop: read 16 sensors (about 120 µs), find the line, run PID, run the wheel speed loops.
- **Position:** sensors are split into dark "blobs". Each blob's centre is a weighted average (neighbours included,
  for sub-sensor resolution). Units are mm from the centreline (minus = left).
- **PID:** error in mm, output = wheel speed difference in mm/s. Speed drops in curves (`turnslow`) and at
  junctions (60 %).
- **Wheel speed:** feed-forward (`ffl/ffr`, scaled for battery voltage) plus a PI loop on the encoders
  (`spdmode encoder`). If the encoders stop reporting while the motors are driven, it falls back to open loop
  and beeps.
- **Branches / crossings** (`branch`):
  - `straight` keeps the blob nearest the current path, so crossings are ignored.
  - `left` / `right` take the leftmost / rightmost branch.
  - A corner's side is remembered, so when the line ends the robot pivots the right way (section 6c).
- **Gaps:** if the line vanishes while centred, the robot drives straight for `gap` mm (60). That covers dashed
  lines and red checkpoints that read white.
- **Line lost:** it pivots toward the last side seen for `lost` s (1.5), then stops (a retry is due anyway).
- **All black:** if `finish` mm > 0, it stops after that much all-black (finish box). After 400 mm or 1.5 s of
  all-black, it always stops (it was lifted).

## 6c. Corners (v0.3.0)

The wing sees a corner as early as any shape, but the sensor row is 172 mm ahead of the axle, so at speed the
robot always runs past the corner. These rules make it come back to the right line:

- **Corner memory.** It remembers a corner's side when the line's own region reaches the outer wing (|x| ≥ 50 mm)
  on one side only, or when a plan move says L/R. It forgets it after `cornermm` (220 mm), or after 40 mm of
  plain, centred line (it was a T or a stub, not a corner). While it remembers a corner, speed is capped at
  `cornerspd` (350 mm/s).
- **Acute corners (130°+).** The new line can't be seen behind the robot, but it crosses the row *before* the
  vertex as a separate region far out on one side. That region sets the memory too, so when the line then
  ends, the robot turns that way.
- **Turn.** When the line ends with a corner remembered, the robot pivots (`search` speed) toward it. A corner
  seen in the last 40 mm wins; otherwise it turns toward the side where the line was seen last. It slows the
  pivot once the line shows, and stops pivoting only when the line is within `turnexit` (22 mm) of the centre.
  Then it restarts at `cornerspd` and ramps up. With encoders, after 230° without the line it tries the other
  way once. Phase 3 in telemetry and the log = turn.
- **Gaps.** With working encoders (`spdmode encoder`), a gap is measured in mm only (`gap`, 60 mm), and the
  robot holds the heading it had on the line using the encoder difference. Without encoders, the old
  time limit still applies.

Tuning: if it still runs past 90° corners, lower `cornerspd` first. If it stops pivoting too early and wobbles
off, lower `turnexit`.

Known limit: a short side branch followed straight away by a gap (a spur, then a dashed line) can make it take
the spur. v0.2.0 did this too. Use the junction plan where the route has one.

Checked in the simulator bench (`../simulator/bench`, `node tests.js`): 90°, 113°, 130° and 150° corners,
the staircase (60 mm between 90° corners), the zigzag and bowtie, an r = 53 mm serpentine, 40/60 mm gaps,
a dashed line into a corner, stubs and chevrons, at 400–1000 mm/s, including a low-grip, mismatched-motor
setting. All pass except the spur-then-gap case. The simulator's physics is simple, so treat this as a logic check.

## 6b. Junction plan (BRC routes have dead ends)

Every time the sensors see something wider than one line (fork, crossing, corner, T, box edge), the junction
counter **i** goes up by one. The plan says what to do at each junction:

- `S` = straight / nearest line, `L` = take the leftmost line, `R` = take the rightmost line.
  A move stays active for `jhold` mm (120).
- `C` = a checkpoint marker between junctions. After a stop, the retry resumes the plan at the last `C` passed.
  **Start at CP** picks where a fresh run starts (0 = START).
- Past the end of the plan, every junction uses the **Branch** setting (default straight).

Edit it on the display (Plan > Edit plan: Prev/Next change the letter under the cursor, OK moves right,
hold OK leaves). Or over serial: `plan SSSSSSSSSL C SS...` and `save`. **Use the simulator to number the
junctions**: it marks each one on the track with its i and move.

Inside the black boxes the line is white. With **Auto invert** on, the robot switches to white-line mode when
nearly all sensors are dark but a narrow light strip remains, and back again when nearly all are light.

## 7. Red checkpoints

TCRT5000 is infrared (950 nm). Red ink often reflects IR like white, but not always. **Check it on the real
banner first:**

- OLED: **Checkpoint > Red surface test**. Put the robot on white and press OK, then black and OK, then red and
  OK. It shows the result: red ~ WHITE, ~ BLACK or GREY.
- Serial: `surface white`, `surface black`, `surface red`, then `surface show`. Or `stream raw` while moving
  over the red line, to log every channel at 20 Hz into the monitor.

What each result means:
- **Red ~ WHITE:** the checkpoint looks like a gap. The gap logic drives straight through. Set `gap` longer
  than the red line is wide.
- **Red ~ BLACK:** it looks like a crossing line. `branch straight` drives through it.
- **GREY:** press OK (or `surface apply`) to set the grey band. The robot then beeps at each checkpoint and
  counts them (shown after a stop).

## 8. Tuning order

1. Motor/encoder test, `cpr`, FF auto-cal, then `spdmode encoder`.
2. Calibrate on the real banner and check *Sensor view* (dead channels show an X).
3. Start slow: `speed 300`, `kp 6`, `kd 0.25`, `ki 0`.
   - Raise **kp** until it wobbles on straights, then back off by a third.
   - Raise **kd** to damp the wobble.
4. Raise `speed` in 50 mm/s steps. Keep `max` about 2.5x `speed`.
   Then tune corners: `cornerspd` (lower if it runs past corners), `turnexit` (section 6c).
5. Set `telemetry on` to stream `T,ms,err*10,vL,vR,phase,nOn` at 50 Hz over USB during a run.
   After a run, `log` dumps the last 40 s (50 Hz) as CSV for a spreadsheet.

## 9. Files

| File | Job |
|---|---|
| `include/config.h` | Pins and fixed constants |
| `src/main.cpp` | Setup and the 500 Hz loop |
| `src/sensors.*` | Mux, fast ADC, ambient cancel, calibration, normalising |
| `src/follower.*` | Blobs, branches, gaps, search, inverted boxes, junction plan, checkpoints, PID, run log |
| `src/motors.*` | TB6612 PWM (TIM1, 20 kHz), encoders (TIM3/TIM4), wheel speed PI, battery |
| `src/buzzer.*` | Passive buzzer tones from a TIM5 interrupt (PB14 can't use hardware PWM) |
| `src/app.*` | Modes: menu, calibration, arm/start, run, stop, tests |
| `src/ui.*` | OLED menu and buttons |
| `src/console.*` | Serial commands |
| `src/params.*` | Settings table (menu + `get`/`set`) |
| `src/settings.*` | Flash storage (last flash sector, CRC-checked) |

Timers in use: TIM1 motor PWM, TIM3/TIM4 encoders, TIM5 buzzer. Free: TIM2, TIM9, TIM10, TIM11.
