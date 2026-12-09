# Inventory check (after Line Following Robot V4.0)

What's left over after building **one** V4.0 "Sleepwalker", so V5.0 and later projects can start from what's already on hand.
Built from the V4.0 BOM and the reimbursement list on 9 Dec 2026.

**How to use it:** "Left" = bought minus what one V4.0 robot uses. It's worked out on paper, so count the boxes once and fix the **Counted** column. Anything marked ⚠ is a guess.

## PCBs

| Item | Bought | Used on V4 | Left | Counted | Notes |
|---|---|---|---|---|---|
| Main board V4.0 (88 × 88 mm, JLCPCB) | 5 | 1 | 4 | | Bare boards |
| Sensor wing V4.0 (158.4 × 109.8 mm, JLCPCB) | 5 | 1 | 4 | | Bare boards |
| Double-sided protoboard 30 × 20 | 1 | 1 (display board) | 0 | | |

## Modules

| Item | Bought | Used on V4 | Left | Counted | Notes |
|---|---|---|---|---|---|
| Black Pill STM32F401CCU6 | 1 | 1 | 0 | | |
| Mini560 3.3 V buck | 1 | 1 | 0 | | |
| TB6612FNG driver module | 1 | 1 | 0 | | |
| CD74HC4067 breakout board | 1 | 0 | 1 | | V4 uses the bare SOIC chip |
| 0.96" I2C OLED 128×64 (white) | 1 | 1 | 0 | | |
| Passive buzzer module, 3-pin | 1 | 1 | 0 | | |

## Chips and semiconductors

| Item | Package | Bought | Used on V4 | Left | Counted | Notes |
|---|---|---|---|---|---|---|
| 74HC4067 16-ch mux | SOIC-24 | 2 | 1 | 1 | | ⚠ 0 if the wing mux gets swapped instead of reflowed |
| TCRT5000 reflective sensor | THT | 25 | 16 | 9 | | |
| AO3400A N-MOSFET | SOT-23 | 10 | 1 | 9 | | |
| AO4407A P-MOSFET | SOIC-8 | 4 | 2 | 2 | | |
| 1808 5 A one-shot fuse | SMD | 10 | 1 | 9 | | Fits 1812 pads |
| Green LED | 0805 | 75 | 1 | 74 | | |

## Resistors and capacitors (0805 unless noted)

| Item | Bought | Used on V4 | Left | Counted |
|---|---|---|---|---|
| 10k | 100 | 9 | 91 | |
| 4K7 | 50 | 18 | 32 | |
| 2K2 | 50 | 3 | 47 | |
| 220 Ω | 50 | 16 | 34 | |
| 100 nF | 25 | 10 | 15 | |
| 100 pF NP0 | 50 | 4 | 46 | |
| 10 µF 16 V X5R | 5 | 2 | 3 | |
| 470 µF 25 V electrolytic (radial D8) | 4 | 1 | 3 | |

## Connectors, switches, headers

| Item | Bought | Used on V4 | Left | Counted | Notes |
|---|---|---|---|---|---|
| AMASS XT30UPB male + female set | 2 sets | 1 male (J1) | ~1 male + 2 female | | ⚠ check after wiring the battery side |
| XT30 extension, M–F, 5 cm | 1 | 1 | 0 | | |
| JST XH 6-pin housings (XH-6A) | 30 | ~4 | ~26 | | |
| JST XH 8-pin housings + headers | 6 pairs | ~2 pairs | ~4 pairs | | |
| JST XH 2.54 crimp box (housings + pins) | 230 pc | some | most | | |
| JST XH 8-pin bench lead, one-ended | 1 | 0 | 1 | | Bench only |
| E5204 panel toggle | 2 | 0 | 2 | | SK12D07 slide switch used instead |
| SK12D07 right-angle slide switch | 1 pack | 1 | rest of pack | | |
| 6 × 6 tactile switch | 2 × 10 | 3 | 17 | | |
| 1×40 male header strip | 8 | ~1 | ~7 | | |
| 1×40 female header strip | 7 | ~1 | ~6 | | |
| Fuse clip | 1 | 0 | 1 | | |

## Power

| Item | Bought | Used on V4 | Left | Counted | Notes |
|---|---|---|---|---|---|
| CODDAR 3S 350 mAh 90C LiHV, XT30 (55 × 17 × 19 mm) | 1 | 1 | 0 | | Charge to 12.6 V only |
| CODDAR LiHV 3S 550 mAh 90C, XT30 | 1 | spare | 1 | | Bought 9 Dec (Tokopedia) |
| Imax B3 10 W Pro balance charger | 1 | — | 1 | | 2S/3S, balance plug only |
| 1–8S LiPo low-voltage alarm | 1 | — | 1 | | |

## Drive

| Item | Bought | Used on V4 | Left | Counted | Notes |
|---|---|---|---|---|---|
| JGA25-370 12 V 1000 RPM with Hall encoder | 2 | 2 | 0 | | One has a chipped magnet |
| Ichibot sponge tyres (blue, ID 18 / OD 28) | Rp32.000 worth | 2 | ⚠ count | | |
| Ball Caster Metal MiniQ (3/8" ball) | 1 | 0 | 1 | | V4 uses the printed skid |

## Screws, nuts, washers, standoffs

| Item | Bought | Used on V4 | Left | Counted | Notes |
|---|---|---|---|---|---|
| M3 × 16 socket cap, black | 20 | 8 | 12 | | 8 Dec order |
| M3 × 12 socket cap (stainless 10 + black 10) | 20 | ~4 | ~16 | | 2 at H7, ~2 wing joint ⚠ |
| M3 × 8 socket cap | 10 | 0 | 10 | | |
| M3 nylock nut | 20 | ~12 | ~8 | | 10 frame + ~2 wing joint |
| M3 standoff 4 mm | 4 | ⚠ | ⚠ | | Concept 15 frame doesn't use them |
| M3 standoff 8 mm | 6 | ⚠ | ⚠ | | Wing-tip guards, if fitted |
| M2 × 10 button head | 20 | 0 | 20 | | Needs a 1.27 mm key |
| M2 × 10 socket cap, black | 10 | 2 | 8 | | 8 Dec order; skid (1.5 mm key) |
| M2 nut | 20 | 2 | 18 | | |

## Wiring

| Item | Bought | Left | Counted | Notes |
|---|---|---|---|---|
| AWG26 silicone wire, 6 colours | 0 | | | Not bought (was in the cart only) |

## Tools and consumables

| Item | Have | Notes |
|---|---|---|
| ST-LINK V2 | 1 | |
| T12 soldering iron, solder | 1 | |
| Hot air station | 1 | |
| Tweezers, multimeter, calipers | 1 each | |
| Kaisi 1212 PCB holder | 1 | |
| Ezren EZ-0620 probe pin kit | 1 | |
| Allen keys 1.5 / 2 / 2.5 / 3 mm (3Din) | 1 each | 8 Dec order |
| Soldering tip tinner | 1 | |
| Desoldering wick 3.5 m | 2 | |
| IPA 99%, 1 litre | 1 | |
| Magnifier lamp | ⚠ | Check if the SR-65 was bought |
| JST XH crimper | 0 | Ezren EZ-28B was in the cart only |
