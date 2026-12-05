# Frame draft 6 (5 Dec 2026): CODDAR 3S 350 upright between the motors

frame_draft6_assembly.step and frame_plate.step use the board STEP coordinates (origin = main board H1, board underside z = 0). In Fusion, use Replace Component on the frame so it keeps the same position.

## Changes from draft 5
- Battery (measured 54.1 × 17.1 × 19.3 mm) stands on end in a cup between the motor ends, lead out of the top. The cup holds the lower 30 mm, with velcro slots front and rear, side windows and a floor window. Battery top about 58 mm off the floor; its centre of mass is about 2 cm lower than on the draft 5 deck.
- No deck: the encoder plugs and their cables are fully open above.
- Gap between the motors 22.9 mm; **robot 164.5 × 198.3 mm** (wheels are the widest part again).
- Full-length sleeves kept, with plug windows. Caps: 4× M2 per motor.
- Clash check clean against the main board, modules and wing.

## Why the clamp split is still tilted
Behind the motors there is no room: the sleeve already reaches the 200 mm length limit. In front, the main board's rear edge sits right at axle height. A level split needs screw flanges at one of those two spots. The 45° split puts the tabs up and back (above the length limit line) and low at the front (under the board).

## Print list
| File | Qty |
|---|---|
| frame_plate.stl | 1 (supports under the sleeves) |
| motor_cap_x2.stl | 2 |
| wheel_x2.stl | 2 |

## Hardware
4× M3 + nuts (board to plate), 4× M3 × 5 (bracket to gearbox face), 8× M2 × 10 + M2 nuts (caps), 4× O-rings, 2× M2 set screws, velcro strap, XT30 extension.
