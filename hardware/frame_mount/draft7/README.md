# Frame draft 7 (pre-print recheck, 6 Dec 2026)

Same layout as draft 6 (164.5 x 198.3 mm, battery upright between the motor ends). Changes:

1. Encoder plug: the window is now a slot open at the inner end of the sleeve, 19 mm wide (plug 13.7) and running 8 mm past the encoder PCB. The plug and cable can come straight up.
2. Battery: open-back cradle. Front wall, two 1.2 mm side walls, and a floor that runs 3 mm past the pack. There is no back wall, so the 19.3 mm side can be any size. Side clearance is 0.6 mm each side. Hold it with a 10 mm velcro strap wrapped round the pack and the cradle in the top 11 mm of the cradle walls, which sits above the encoder magnets.
3. Clamp:
   - Rear-top tabs: the tabs now reach r 20, so the M2 nut pocket keeps a 1.6 mm wall (draft 6 had 0.1 mm). The screw goes in from the cap side into an M2 nut in the fixed tab, and the button head has a flat seat.
   - Front-bottom: the 45 deg tabs are gone. They ran into the floor and the screw heads sat below the 2 mm floor clearance. Each cap now has a 2 mm flange under a block below the cross strip. An M2x10 goes in vertically from below, with the head recessed 1 mm (1.9 mm above the floor), into an M2 nut pushed into a slot from the front.
   - The draft 6 ribs under the cross strip are removed. They had no job and blocked the nut pockets.
4. Wheel: the web is now on the outer side, so the face-bracket M3 heads sit inside the open wheel (in draft 6 they hit the web). Hub r 5. The set-screw hole is removed. The D bore is a press fit; add a drop of CA glue if it's loose.
5. Skid 9.5 mm is included in the assembly, on wing H15/H16.

Clash check: no clashes with the boards, placeholders, wing or skid. Modelled screw heads, the strap band and the battery are clear. The only overlap is the motor shaft against the wheel D-flat (the shaft is modelled round).
Rear-top M2 heads reach 0.7 mm past the wheels, so the robot is 199.0 mm long (limit 200).

## Hardware (all M2 = M2x10 button head)
| Where | Parts |
|---|---|
| Board to frame H7-H10 | 4x M3x8 SHCS from the top + 4x plain M3 nut in the plate pockets (or M3x12 + nylock under the plate) |
| Motor face | 4x M3x8 SHCS (goes 5.5 mm into the gearbox) |
| Clamps | 8x M2x10 + 8x M2 nut |
| Skid | 2x M2x10 + 2x M2 nut |
| Battery | 1x velcro strap, 10 mm wide |

## Print
- frame_plate: PETG, as modelled (cradle floor on the bed), with supports under the plate, bridge and sleeves.
- motor_cap x2: flat bottom (flange + trimmed bottom) on the bed.
- wheel x2: outer face on the bed.
- skid_9p5mm: printed dome up (STL already flipped).
