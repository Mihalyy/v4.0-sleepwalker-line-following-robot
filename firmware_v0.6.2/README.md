# Sleepwalker firmware (v0.6.2)

Firmware for the Sleepwalker line follower, BINUS Robotics Cup (BRC), 17 Dec 2026.

| Part | What |
|---|---|
| MCU | Black Pill STM32F401CC |
| Sensors | 16 × TCRT5000 through a CD74HC4067 mux (signal on PA0) |
| Motors | TB6612FNG driver, 2 × JGA25-370 with encoders |
| Display | Removable I2C OLED + 3 buttons |
| Sound | Passive buzzer on PB14 (J7, low-trigger) |

Pin map: `Line Following Robot V4.0.md`, section 6.3.

IMPORTANT NOTE (AFTER FLASHING TO v0.6.0 OR LATER)
- run `enc reset` then `pwm 300 0 1000` and run `enc` then see whether the left wheel turn CW or CCW, if it runs CCW but the encoder reports negative, then no problem with the wheel, the encoder is flipped.
	- run `set encinvl yes` and `enc reset`
	- if result shows positive then it is aligned.
	- if this time the wheel rolls CW, then the motor is flipped, run `set invr yes` and `enc reset`, check again.
- Set `cpr 408`, then `save`

## Contents

1. [Status](#1-status)
2. [Build and flash](#2-build-and-flash)
3. [Safety](#3-safety)
4. [Bring-up checklist](#4-bring-up-checklist)
5. [Serial commands](#5-serial-commands)
6. [Display menu](#6-display-menu)
7. [Starting a run and retries](#7-starting-a-run-and-retries)
8. [How it follows the line](#8-how-it-follows-the-line)
9. [Corners](#9-corners)
10. [Junction plan and dead ends](#10-junction-plan-and-dead-ends)
11. [Red checkpoints](#11-red-checkpoints)
12. [Tuning](#12-tuning)
13. [Files](#13-files)
14. [Version history](#14-version-history)

---

## 1. Status

- Builds clean with PlatformIO and STM32duino core 3.0.0 (118 KB flash, 34 KB RAM).
- The line logic was checked in the browser simulator (`../simulator/sleepwalker_simulator.html`) on the real
  BRC arena map.
- On the V4.0 board: power, battery sensing, encoders, serial console and all 16 sensors are tested.
- **Not done yet:** motor direction test (needs the frame), and any real run on the track. Expect to tune.

## 2. Build and flash

1. Install **VS Code** and the **PlatformIO IDE** extension.
2. PlatformIO > *Open Project* > this folder (the one with `platformio.ini`).
   The first build downloads the STM32 platform, the toolchain and the U8g2 library.
3. Connect the **ST-LINK V2** to the Black Pill: SWDIO, SWCLK, GND, 3V3.
4. Click **Upload** (the → arrow in the status bar).
5. For the serial console, plug the Black Pill's **USB-C** into the PC, click **Monitor** (plug icon, 115200)
   and type `help`. A USB-UART adapter on main board **J5** (A2 TX, A3 RX) also works.

If the build complains about `Uart` or `HardwareSerial`: PIO Home > Platforms > Updates.
If the monitor fails to open the port (OSError 22), close old monitor tabs and replug the USB cable.

## 3. Safety

- **Lift the wheels** for `mtest`, `fftest`, `pwm` and `spd`.
- **Don't press the Black Pill KEY button.** It shorts PA0, the sensor signal.
- Typing any serial command stops a run or a motor test.
- **Current limit:** each motor's PWM stays within about 1.5 A of estimated current (winding 3.5 ohm, back-EMF
  from wheel speed and `ffl`/`ffr`, battery voltage). Stalled on a full pack that is about 42 % PWM instead of
  100 % (3.5 A, over the TB6612's 3.2 A peak). Raise `MOTOR_I_LIMIT` in `config.h` (max about 2.0) if starts
  or corners feel weak.
- **Stall cut-out:** if a wheel is driven above 25 % PWM but turns slower than 20 mm/s for 0.3 s
  (stuck against something, wedged in a mat fold, jammed gearbox, or encoder cable unplugged), the motors are
  switched off and an error beep plays. In a run the display shows **STALLED**. The next run or motor command
  re-enables them. A stalled JGA25-370 on 3S draws about 2 A, more than the TB6612 can take for long
  (1.2 A continuous): **v0.6.1 had no cut-out, and a wedged robot burned a TB6612.**
- **PWM ramp:** motor commands ramp at most 0 to full in 50 ms (full forward to full reverse in 100 ms), because
  an instant reverse draws about twice the stall current. Braking toward 0 is still instant.
- **Battery guard:** warning beep below 10.5 V, stop below 9.9 V. It is off on USB power (vbat reads 0).
- **Power-on tune:** three rising notes, then one beep per LiPo cell (3 for 3S), then a long "ready" beep.
  A pack under 10.5 V ends with three low buzzes instead. On USB power only the three notes play.

## 4. Bring-up checklist

Do these in order. Without the display, use the serial console. Run `save` after changing settings.

| Step | Command | Expected result |
|---|---|---|
| Board alive | `status` | Version, `vbat` (0.00 V on USB), `display=yes/no` |
| Buzzer | `beep` | Three rising tones |
| Sensors | `stream raw` | About 3860 over white, about 20–60 in air, lower over black. `stream off` to stop |
| Sensor order | `stream bar`, slide black tape from sensor 1 to 16 | The `#` moves left to right in order |
| One sensor | `ch 5` | 20 readings of sensor 5 |
| Motor direction | `pwm 300 0`, then `pwm 0 300` | Left, then right wheel turns forward for 2 s. If backwards: `set invl yes` / `set invr yes` |
| Encoder direction | `enc reset`, `pwm 300 0 1000`, `enc` | Count goes **up** when driving forward. If not: `set encinvl yes` / `set encinvr yes` |
| Encoder counts | `enc reset`, turn a wheel exactly 10 times by hand, `enc` | counts ÷ 10 = **cpr** (e.g. `set cpr 422`) |
| Feed-forward | `fftest` | Measures wheel speed at 50 % PWM and sets `ffl` / `ffr` |
| Speed loop | `set spdmode encoder`, `spd 300 300` | Wheels hold about 300 mm/s |
| Display | Power up with the OLED plugged in | Menu appears (found automatically) |

`mtest` runs each motor forward and back, but its results only show on the display.

## 5. Serial commands

| Command | Does |
|---|---|
| `help` | List all commands |
| `status` | Battery, mode, calibration, encoders |
| `raw`, `val` | One line of 16 raw (0–4095) or calibrated (0–1000) values, sensor 1 first |
| `stream raw\|val\|pos\|enc\|bar\|off` | Stream at 20 Hz. `bar` shows `#` for each sensor that sees dark |
| `ch <1-16>` | Read one sensor 20 times |
| `led on\|off` | Wing IR LEDs |
| `cal hand`, `cal auto`, `cal end` | Calibrate by hand sweep, or let the robot pivot |
| `surface white\|black\|red\|show\|apply` | Red checkpoint test (section 11) |
| `get [key]`, `set <key> <value>` | Read or change settings |
| `save`, `load`, `defaults` | Store, reload, or reset settings |
| `pwm <l> <r> [ms]` | Raw motor PWM, −1000..1000 (default 2000 ms) |
| `spd <l> <r> [ms]` | Wheel speed in mm/s using the speed loop |
| `mtest`, `fftest` | Motor/encoder test, feed-forward auto-cal |
| `enc [reset]` | Encoder counts |
| `beep` | Buzzer test |
| `run`, `arm`, `stop` | Start in 3 s, start when placed, stop |
| `plan [SLRCOQ...]` | Show or set the junction plan |
| `telemetry on` | Stream `T,ms,err*10,vL,vR,phase,nOn` at 50 Hz during a run |
| `log` | Dump the last 40 s of the run as CSV |

## 6. Display menu

Buttons: **BTN1 = Prev, BTN2 = Next, BTN3 = OK, hold OK = Back** (or cancel an edit).

To change a value: select it, OK, Prev/Next (hold to repeat faster), then OK.
A `*` in the title means unsaved changes: use **Save settings**.

| Menu | Contains |
|---|---|
| Run | READY screen (section 7) |
| Calibrate (auto) | Robot pivots over the line for 2 s |
| Calibrate (hand) | Sweep the sensors over the line, OK when done |
| Sensor view | 16 live bars and the line position (OK = raw / calibrated) |
| Plan | Edit plan, Start at CP, Branch, Auto invert, Nudge start, Junct gap mm, Move hold mm |
| PID & speed | Kp, Ki, Kd, Base speed, Max speed, Turn slow, Accel |
| Line logic | Branch, Gap mm, Finish mm, Threshold, Search spd, Lost time, Line color, Amb cancel, Auto arm |
| Checkpoint | Red surface test, Checkpoint on/off, CP sensors, CP grey lo/hi, CP min mm |
| Motors | Motor test, Encoder view, FF auto-cal, Speed ctrl, FF L/R, Wheel Kp/Ki, Deadband, Wheel dia, Enc CPR, Flip mot L/R, Flip enc L/R, Cal PWM |
| Tests | Sensor view, Motor test, Encoder view, FF auto-cal, Red surface test, Buzzer |
| System | Buzzer, Telemetry, Vbat scale, Save settings, Load defaults |

Calibration, settings and PID are saved together in flash. *Load defaults* keeps the calibration.

## 7. Starting a run and retries

The display counts as a distraction, so the robot runs without it.

**Normal start**
1. With the display on, calibrate on a plain stretch of the real track and **Save settings**.
2. Choose **Run**. The READY screen appears.
3. **Unplug the display.** One beep: the robot is armed (blue LED blinks fast).
4. Start it:
   - **In the black START box:** turn either wheel backwards about 1/8 turn by hand. Two beeps, it goes 1 s later.
     This always starts a fresh run from junction 0.
   - **On a line:** place it with one clean line under the centre. After 0.4 s, two beeps, it goes 0.3 s later.

**Other ways to start**
- Power on with no display (S1): it arms by itself.
- READY screen, OK: starts in 3 s with the display still on (bench tests).
- Serial: `arm` (start when placed) or `run` (start in 3 s).

**Retry** (BRC: 3 s standing still forces a retry)
- After any stop (line lost, all black, lifted), it re-arms after 0.5 s.
- Put it on the last red checkpoint line. It starts by itself in 0.7 s, keeps the calibration, and resumes the
  plan from that checkpoint (shown on the ARMED screen as "junction N").
- If it doesn't start, switch S1 off and on. The plan then starts from the START box.
- Plugging the display back in cancels arming and shows the menu.

If the referee doesn't allow starting by nudging a wheel or placing the robot, a start button or hand-wave
trigger can be added.

## 8. How it follows the line

- **Loop:** 500 Hz. Reads 16 sensors (about 120 µs), finds the line, runs PID and the wheel speed loops.
- **Position:** dark sensors are grouped into "blobs". Each blob's centre is a weighted average, in mm from the
  centreline (minus = left).
- **PID:** error in mm, output = wheel speed difference in mm/s. Slows in curves (`turnslow`) and at junctions (60 %).
- **Wheel speed:** feed-forward (`ffl`/`ffr`, battery-compensated) plus a PI loop on the encoders
  (`spdmode encoder`). If the encoders stop while the motors drive, it falls back to open loop and beeps.
- **Branches** (`branch`): `straight` keeps the blob nearest the current path (crossings are ignored).
  `left` / `right` take the leftmost / rightmost branch.
- **Forks and strokes:** a shallow Y or a letter stroke leaving the line (the "2026" digits) doesn't pull it off.
  A bar across the whole row (the "=") isn't taken as a corner.
- **Gaps and dashed lines:** if the line vanishes while centred, it drives on for `gap` mm (60).
  - In encoder mode it keeps the heading and the recent turn rate, so dashed curves are followed.
  - In open-loop mode it drives straight, so curves tighter than about R400 can be lost.
    **Switch to `spdmode encoder` once the encoder test passes.**
  - Dash ends don't count as branches. After a gap, speed is capped at `cspeed` until 250 mm after the last gap.
- **Line lost:** pivots toward the last side seen for `lost` s (1.5), then stops.
- **Squiggly lines** (`wigspd`, 250 mm/s): when the line swings to one side and then the other within 250 mm, speed
  is capped at `wigspd` for the next 300 mm, so the nose follows the zigzag instead of cutting across it (the
  director's rule for the small sine after the top chevrons and the R16 cloud). Not active for 200 mm after a
  junction, or during a planned turn. `wigspd 0` turns it off.
- **Finish box:** after `finish` mm (200) of all black it stops, about 99 % inside a 24 cm box
  (BRC needs 70 %). After 400 mm or 1.5 s of all black it always stops (it was lifted).
- **White-line boxes:** with **Auto invert** on, it switches to white-line mode when nearly all sensors are dark
  but a narrow light strip remains, and back when nearly all are light.

## 9. Corners

The sensor row is 172 mm ahead of the axle, so at speed the robot always overshoots a corner. These rules
bring it back to the right line:

- **Corner memory:** a corner's side is remembered when the line reaches the outer wing (|x| ≥ 50 mm) on one side,
  or when the plan says L/R. It is forgotten after `cornermm` (220 mm) or 40 mm of plain centred line.
  While remembered, speed is capped at `cornerspd` (350 mm/s).
- **Acute corners (130°+):** the new line crosses the row before the vertex as a separate blob far out on one side.
  That sets the memory too.
- **Turn:** when the line ends with a corner remembered, it pivots (`search` speed) that way. It slows once the line
  shows and stops pivoting when the line is within `turnexit` (22 mm) of centre. With encoders, after 230° without
  a line it tries the other way once. (Phase 3 in telemetry = turn.)
- **Gaps** in encoder mode are measured in mm only; without encoders a time limit applies.

**Tuning:** runs past 90° corners → lower `cornerspd`. Stops pivoting too early and wobbles off → lower `turnexit`.

**Known limit:** a short side branch followed straight away by a gap (spur, then dashed line) can make it take the
spur. Use the junction plan there.

Simulator bench (`../simulator/bench`, `node tests.js`): 90°–150° corners, staircase, zigzag, bowtie,
serpentine, 40/60 mm gaps, dashed line into a corner, stubs and chevrons at 400–1000 mm/s. All pass except the
spur-then-gap case. The physics is simple, so treat it as a logic check.

## 10. Junction plan and dead ends

Each real branch (fork, crossing, T, box edge) adds one to the junction counter **i**. A wide reading only counts
if it shows two separate lines for 5 mm or spans at least `jspan` mm (70), so steep curves and corners don't use
up plan entries (`jspan 0` = old behaviour).

**Plan letters**
- `S` = straight / nearest line, `L` = leftmost, `R` = rightmost. A move stays active for `jhold` mm (120).
- `O` / `Q` = full 360° loop to the left / right at that junction (coils 1 and 3, the "l" loop). See below.
- `C` = checkpoint marker. A retry resumes from the last `C` passed. **Start at CP** sets where a fresh run starts
  (0 = START).
- Past the end of the plan, every junction uses **Branch** (default straight).

**Editing:** on the display (Plan > Edit plan: Prev/Next change the letter, OK moves right, hold OK leaves), or over
serial: `plan SSSSSSSSSL C SS...` then `save`. **Number the junctions in the simulator:** it marks each one with
its i and move.

**Loops (coils and the "l" loop)**

The committee's route videos show that **all three coils** must each be driven a full 360°, and the "l" loop on the
far-left vertical too. The sensor row is 172 mm ahead of the axle, so it can't trace a 20–50 mm curl.
Instead, at an `O`/`Q` junction the robot:

1. drives straight on for `loopfwd` mm (172), holding its heading, so the **axle** ends up over the loop's crossing;
2. spins on the spot a full turn (left for `O`, right for `Q`), stopping `looplead` degrees (8) early so it doesn't
   overshoot, and slowing for the last 60°;
3. carries on line following slowly, with fresh junction counting.

**Coil chain:** when several `O`/`Q` letters follow each other in the plan, the next curl's crossing is already behind
the sensor row after a loop, so it can't be seen as a junction. The robot counts it straight away, drives
`looppitch` mm (143, the coil spacing) on its old heading and loops again. The triple coil is just `OOO`.

Phase 4 in telemetry = loop. Needs encoders: on an encoder fault, or after 6 s, it gives up the loop and follows on. Plan entries: coils `OOO`, "l" loop `O`. Check the junction numbers in the simulator first. **Confirm with the competition director that a spin
over the crossing counts as "looping".**

**Tuning:** spin ends past the line → raise `looplead`. Robot isn't centred on the first crossing → change `loopfwd`;
drifts further off on coils 2 and 3 → change `looppitch`.

**Dead-end recovery** (`deadend`, on by default)
- The robot keeps a rough encoder map of the junctions it passed and the branches it skipped.
- If it hits a dead end (the line it finds after pivoting leads back more than `deadang` = 155° from its heading,
  on the same line), it beeps, drives back, and takes an unused branch at the last junction. If none are left,
  it heads home.
- The plan continues from that junction. A wrong `L`/`R` costs time, not the run, but a correct plan is faster.
- Needs working encoders (turns off on an encoder fault). Uses `TRACK_WIDTH_MM` (186) and `SENSOR_ARM_MM` (172)
  in `config.h`: update them if the frame changes.

## 11. Red checkpoints

**Off by default since v0.6.2 (`set cp off`).** The red lines only show the operator where to put the robot back
after a failure; the robot doesn't need to see them. The retry resumes from the last `C` marker in the plan.
The rest of this section applies only with `set cp on`.

The TCRT5000 is infrared (950 nm), so red ink can read as white, black or grey. **Test it on the real banner:**

- Display: **Checkpoint > Red surface test**. Place on white, OK; black, OK; red, OK.
- Serial: `surface white`, `surface black`, `surface red`, then `surface show`.
  Or `stream raw` while moving over the red line.

| Result | Meaning | What to do |
|---|---|---|
| Red ≈ WHITE | Looks like a gap; drives straight through | Set `gap` longer than the red line is wide |
| Red ≈ BLACK | Looks like a crossing | `branch straight` drives through |
| GREY | Can be detected | OK (or `surface apply`) sets the grey band. It beeps and counts each checkpoint; retries resume from the last one |

Red lines never count as a junction, finish box or dead end, even when the curved wing tips cross them late.
In the simulator, try each case with the `Red reads as` selector.

## 12. Tuning

1. Bring-up first (section 4), ending with `spdmode encoder`.
2. Calibrate on the real banner and check *Sensor view* (dead channels show an X).
3. Start slow: `speed 300`, `kp 6`, `kd 0.25`, `ki 0`.
   - Raise **kp** until it wobbles on straights, then back off by a third.
   - Raise **kd** to damp the wobble.
4. Raise `speed` in 50 mm/s steps. Keep `max` about 2.5 × `speed`. Since v0.6.2 both are capped at what the
   wheels can really reach (85 % PWM: about 1100 mm/s on a 11.1 V pack, 1250 mm/s full), so `max 3000` acts
   like about 1150. `speed` is the cruising speed; `max` only limits the outer wheel while steering.
5. Tune corners: `cornerspd`, then `turnexit` (section 9).
6. Use `telemetry on` during runs and `log` after a run to look at the data in a spreadsheet.

## 13. Files

| File | Job |
|---|---|
| `include/config.h` | Pins and fixed constants |
| `src/main.cpp` | Setup and the 500 Hz loop |
| `src/sensors.*` | Mux, fast ADC, ambient cancel, calibration, normalising |
| `src/follower.*` | Blobs, branches, gaps, search, inverted boxes, junction plan, checkpoints, PID, run log |
| `src/motors.*` | TB6612 PWM (TIM1, 20 kHz), encoders (TIM3/TIM4), wheel speed PI, battery |
| `src/buzzer.*` | Buzzer tones from a TIM5 interrupt (PB14 has no hardware PWM) |
| `src/app.*` | Modes: menu, calibration, arm/start, run, stop, tests |
| `src/ui.*` | OLED menu and buttons |
| `src/console.*` | Serial commands |
| `src/params.*` | Settings table (menu + `get`/`set`) |
| `src/settings.*` | Flash storage (last flash sector, CRC-checked) |

Timers used: TIM1, TIM3, TIM4, TIM5. Free: TIM2, TIM9, TIM10, TIM11.

## 14. Version history

When the settings version changes, the first boot loads defaults: **calibrate again and re-enter changed values.**

| Version | Changes | Settings version |
|---|---|---|
| 0.2.0 | Auto black/white switching in boxes, junction plan, wheel-nudge start, encoder-limited calibration sweep | 2 |
| 0.3.0 | Corner memory, pivot that stops on the line, acute corners, encoder-measured gaps | 3 |
| 0.4.0 | Dead-end recovery; stricter junction counting (**plan indices can shift: renumber in the simulator**) | 4 |
| 0.5.0 | 5 Dec Technical Meeting rules: checkpoint retry, red lines ignored as junctions, dashed-line handling, finish 200 mm into the box, forks and strokes ignored | 4 (`finish` default now 200) |
| 0.5.0 + | `help` prints fully over USB; new `stream bar` view | 4 |
| 0.6.0 | Loops: plan letters `O`/`Q` (360° spin at coils and the "l" loop); squiggle slowdown (`wigspd`); a fork that's still in view doesn't count twice; a line end after a corner already taken is treated as a gap | 5 (new `loopfwd`, `looplead`, `wigspd`) |
| 0.6.1 | All three coils loop: consecutive `O`/`Q` form a coil chain (`looppitch`); serial input ignores hidden characters and handles Backspace | 6 (new `looppitch`) |
| 0.6.2 | `max`/`speed` capped at the wheels' real top speed; current limit (about 1.5 A per motor), stall cut-out (motors off and run stops with STALLED) and PWM ramp to protect the TB6612; a stall no longer falls back to open loop. New defaults from the 10 Dec bring-up: `invr yes`, `encinvl yes`, `cpr 408`, `ffl 0.753`, `ffr 0.750`, `spdmode encoder`, red checkpoint detection off (`set cp off`). Battery warning only after 2 s below 10.5 V | 6 (unchanged: saved settings are kept; type `set cp off` and `save` once) |
