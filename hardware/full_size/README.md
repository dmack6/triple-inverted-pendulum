# Triple inverted pendulum: printed parts (budget build)

All parts come from one parametric file, `pendulum.scad`. The STLs in this folder are ready to slice.
To change a size (dowel diameter, bearing fit, encoder board size), edit the values at the top and re-export:

    openscad -D 'part="link_top"' -o link_top.stl pendulum.scad

## What to print

| File | Qty | What it is |
|---|---|---|
| link_top.stl | 3 | Top of each link. Hex pocket locks the M8 bolt head so bolt and link turn together. |
| link_bottom.stl | 2 | Bottom of links 1 and 2. Holds two 608 bearings plus ears for the encoder mount. |
| tip_end.stl | 1 | Bottom of link 3. Pocket takes M8 washers or nuts as an optional tip mass. |
| pivot_block.stl | 1 | Joint 1 on the cart. Encoder 1 sits on the pedestal behind the bearings. |
| encoder_mount.stl | 2 | Holds an AS5600 board facing the magnet at joints 2 and 3. |
| magnet_cap.stl | 3 | Pushes onto the M8 nut and holds the 6 × 2.5 mm magnet on the joint axis. |
| race_shim.stl | 9 | 1 mm inner-race shims: 3 per joint (outside, between bearings, under the nut). |
| spacer_j2.stl | 1 | Joint 2 only (goes where the outer shim would). Spaces link 2 forward so the joint-3 encoder can pass link 1. |
| cart_plate.stl | 1 | Rides on 4 V-wheels on the rail's front face. Bottom wheel holes are slotted for preload. Belt jaws are built in. |
| belt_cap.stl | 2 | Clamps the belt ends onto the cart plate's jaws. |
| motor_mount.stl | 1 | Slides over one rail end, holds the NEMA 17, stands on the desk. |
| idler_mount.stl | 1 | Other rail end. Slotted M5 axle hole for belt tension. |
| idler_spacer.stl | 1 | Centres the idler on the belt line. |

Total: about 300 g of PLA.

Settings: PLA or PETG, 0.2 mm layers, 4 walls, 40 % infill, no supports.
Print each part in the orientation the STL opens in. The pivot block's bearing bridge prints as a short flat bridge.

## Link lengths (joint to joint)

The default is 250 / 200 / 150 mm, sized so the chain hangs from a standard desk.
Cut the 3/8 in dowel to:

| Link | Centre to centre | Dowel length |
|---|---|---|
| 1 | 250 mm | 214 mm |
| 2 | 200 mm | 164 mm |
| 3 | 150 mm (to tip centre) | 124 mm |

Dowel length = link length − 36 (links 1–2) or − 26 (link 3).
Push each dowel fully into both sockets. Drill 3 mm through the dowel at each cross-pin hole and fit an M3 × 20 screw and nut. A drop of CA glue helps.

## Stack order through each joint (front to back)

    bolt head in hub pocket → link_top hub → shim (joint 2: spacer_j2) → 608 → shim → 608 → shim → M8 nut → magnet_cap | air gap | AS5600 on encoder mount

- Joints 1 and 3 use M8 × 35 hex bolts. Joint 2 uses M8 × 55.
- The bolt end must finish flush with the nut. Grind it down if it sticks out.
- Tighten the nut enough to clamp the inner races, then stop: the joint must still coast freely.
- Lock the nut with blue threadlocker, then press on the magnet cap. Glue the magnet into the cap.
- Magnet-to-chip gap is about 1.5 mm. The AS5600 works between 0.5 and 3 mm.

## Rail and cart

- Wheels: 4 × 24 mm POM V-wheels on M5 × 25 socket screws with nylock nuts. Screw heads sit in 3 mm counterbores on the cart plate's front; the bosses on the back act as spacers.
- Idler: M5 × 25 screw through the slotted hole, idler_spacer, idler, plain M5 nut from the screw kit.
- Preload: slide the bottom wheels down their slots until the cart has no play, then tighten.
  If your wheels span differently, change `wheel_span`.
- Fixing the end mounts: they slide over the rail ends and lock with M3 screws through the top.
  Screw or clamp each foot to the desk with the foot's front edge on the desk edge, so the chain hangs clear.
- Belt: open GT2 belt. Clamp one end at each top corner of the cart, around the motor pulley and idler.
  Set the motor pulley's position on the shaft to line up with the belt.

## Electronics notes

- The AS5600 has one fixed I2C address. Put encoder 1 on the ESP32's I2C0 bus, encoder 2 on I2C1, and encoder 3 on a software I2C bus using two spare pins.
  (Alternatively, add a TCA9548A multiplexer.)
- There are no slip rings in the budget build. Leave a slack wire loop at joints 1 and 2, and limit each joint to about ±1.5 turns in software.
  Unwind between runs.
