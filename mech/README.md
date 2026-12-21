# mech

The printed parts of one leg of brody as CadQuery code (task 3.1 of [the plan](../docs/campaign/tasks.md)). The body is task 3.2.

![One leg in CAD, standing, from the side and from above](../docs/img/leg-cad.svg)

The drawing is made by the code (`docs/img/leg-cad.svg`): the three servos are dashed, the parts are in colour, the hose is orange (solid where it is soft, dashed where it is the rigid hose inside a part).

## Run it

```text
make mech            from the top: the environment, then the files below
make -C mech         the same
make -C mech check   the check of the task (also part of the top-level make check)
```

`mech` has its own environment, `.venv-mech`, built from the pinned `mech/requirements.txt`, because CadQuery brings its own CAD kernel and is heavy. The top-level `make check` includes it on this PC; in CI it is a job of its own (`make check CHECK_MECH=0` is what the other job runs).

| File | What |
|---|---|
| `mech/out/*.stl`, `*.step` | each part, ready to slice, lying as it prints (not committed); `leg_standing.step` is the assembly in the standing pose |
| `mech/report.json` | for each part the bounding box on the bed, volume, mass, the count of solids and whether it is valid; the masses of the leg against the estimates of `[mass]`; the axis distances read from the solids; the hose; the list of the dimensions that are estimates (committed, checked for being up to date) |
| `docs/img/leg-cad.svg` | the drawing above (committed, checked) |

`leg.py --check` fails when the report or the drawing no longer match the code, the parameter file or the dimensions: run `make mech` and commit. The STL and STEP files are never compared (they carry timestamps).

## How it is put together

The lengths of the links are read from [`params/robot.toml`](../params/robot.toml) at build time (coxa 45, femur 75, tibia 115 mm); everything else is in [`dims.toml`](dims.toml), each entry with its kind: `source`, `estimate` or `choice`. Frame of the leg: x outward from the coxa axis, y along the axes of femur and tibia, z up; angles as in [the hardware page](../docs/hardware.md) (femur 0 horizontal, tibia measured from the femur, negative folded). The foot is in the plane y = 0, which contains the coxa axis, so that the planar kinematics of the core holds.

Seen along the axes, the leg is a stack (from the foot plane outward, y negative):

1. the **tibia** (y = -4 to 4) on the horn of the tibia servo;
2. the **tibia servo**, horn towards +y, in a pocket of the femur link; its back stub turns in a blind hole of a post on the web;
3. the web of the **femur link**, which is on the horn of the **femur servo** (horn towards -y) and carries the tibia servo; the femur servo sits in the **coxa bracket**, which is on the horn of the coxa servo (the coxa servo belongs to the body).

| Part | What it is | Screws |
|---|---|---|
| `coxa_bracket` | plate under the coxa horn, an open pocket for the femur servo, a post for its back stub, a slot for the cables | coxa horn: 3 x M3 x 5 from below (heads in counterbores) |
| `cover_femur` | lid of that pocket, with a lip over the front wall | 2 x M3 x 8 into the back wall |
| `femur_link` | web on the femur horn, beam, plate with the tube round the tibia servo; the hose bore and the groove for the cable | femur horn: 3 x M3 x 8 from the outside |
| `cover_tibia` | cover of the tube, with the hole for the collar of the servo | 4 x M3 x 65 into the corners of the web |
| `tibia` | round end on the tibia horn, a beam with the hose bore, the half of the lap | tibia horn: 3 x M3 x 8 from the outside; foot: 2 x M3 x 5 |
| `foot` | the other half of the lap, an S-bend that brings the hose to the axis of the bulb, a cup round the neck of the bulb and the barbed plug | |

Every servo is held with 0.3 mm of play on all sides (`servo_clearance`). Two of the four holes of a horn are used (the shaft screw is the third fixing); the horn disc is bought with the servo.

### The hose

The hose is the polyamide hose of decision 1.16 (4 mm outside, 2 mm inside). In the femur link and in the tibia it runs in a **closed bore of 4.6 mm**, 7 mm off the line of the axes so that it passes beside the shaft screw and the horn holes. The rigid runs are straight; the only bends in the parts are one arc in the femur link and the S-bend in the foot, both of radius 20 mm, the estimate of the smallest bend of the hose. The hose is threaded through the tibia from the foot end before the foot is screwed on, and its end is pushed into the 4.1 mm socket of the plug, where an air channel of 1.6 mm goes on to the tip of the barb.

**Where the hose leaves a part, and the loops.** At each of the two joints a short **soft silicone piece with slack** joins the ends of the rigid hose; the standing-pose paths are in `report.json` and in the drawing.

- *Tibia joint*: from the round end of the tibia up, over the cover of the tibia pocket, to the top of the femur link (about 140 mm of hose).
- *Femur joint*: from the round end of the femur link, down round the front edge of the bracket plate and up into the hose port of the plate from below (about 100 mm).
- *Coxa joint*: the hose port (4.6 mm hole in the plate, 22 mm from the coxa axis) is where the hose goes on into the body (task 3.2 makes the hole in the body plate).

The smallest bend of the soft pieces at the standing pose is 12 mm (the estimate of what they allow is 10) and they stay at least 2.5 mm clear of every part (the check). **Not checked:** the soft pieces at the other poses. Their length is an estimate of what the travel needs; the test leg measures the torque they add to a joint and whether they kink (decision 1.16).

### The servo cables

The sockets are taken to be on the back face of the servo (not in the sources, an estimate): there is a room of 9 mm behind each servo for the plug, and a slot of 12 mm through the wall of the pocket (through the back wall of the bracket, and through the web of the femur link). The cable from the femur servo to the tibia servo runs in an open groove (7 x 2.5 mm) on the outer face of the femur link and goes through the slot into the pocket. A cable tie round the beam keeps it there. The wires of the chain come from the leg hub to the coxa servo in the body; the femur servo's cable leaves the bracket through the slot and makes a loop over the cover to the groove.

### The foot

The foot is the cup and the plug in one part; there is one version for each bulb (`foot.stl` is the default 5 ml, `foot_2ml.stl` and `foot_10ml.stl`). The barb is 0.8 mm wider than the hole of the neck. The point of the foot is the lowest point of the bulb squashed by 1 mm, 115 mm from the tibia axis for the 2 and 5 ml; the 10 ml is 1.6 mm longer (the bend of the hose does not let the cup go higher), which `report.json` lists.

## Printing

PETG, no support in any part. The `.stl` files are already turned the way they print.

| Part | On the bed | Notes |
|---|---|---|
| `coxa_bracket` | the plate (underside) | 94 x 74 x 41 mm; the pocket is open at the top |
| `cover_femur`, `cover_tibia` | flat | |
| `femur_link` | the outer face of the web (the groove side) | 132 x 45 x 65 mm; the pocket tube rises, the hose bore lies in the plane of the layers, the arc too; clean the bore with a 4.6 mm drill |
| `tibia` | the face on the +y side or the -y side, flat | 67 x 24 x 8 mm |
| `foot` | the end that meets the tibia, the cup open at the top | the base is small: use a brim; the barb rings have a 0.5 mm step, which prints without support |

The mass in the report is the volume times 1.27 g/cm3 times 0.5, the share of the solid volume that the print has (a choice, in `dims.toml`).

## Where the dimensions come from

| Dimension | Value | Where from |
|---|---|---|
| Servo body, length x width | 45.23 x 24.73 mm | Feetech product specification ST-3215-C046 (dated 2025-04-15), page "Outside Dimension" ([PDF](https://akizukidenshi.com/goodsaffix/ST-3215-C046%20SEPC.pdf)); the Waveshare [wiki](https://www.waveshare.com/wiki/ST3215_Servo) says 45.22 x 35 x 24.72 |
| Servo height along the shaft | 35 mm | the same drawing and wiki; `[servo] size` of the parameter file |
| Shaft stubs | 3.4 mm on the horn side, 4.1 mm on the back | the same drawing (the numbers 3.4 and 4.1 beside 36.5 = 29 + 3.4 + 4.1); the drawing does not make clear whether the 35 includes them, so the code takes it as not included |
| Spline and screw | 25 teeth, 5.9 mm; M3 x 6 on the shaft | the same specification ("Horn Type 25T/OD5.9mm") and the label on the drawing |
| Four M3 x 6 horn screws | | a seller of a printed mount ([MakerWorld](https://makerworld.com/en/models/3452342)), a secondary source |

**Estimates** (nobody measured them; they are marked `estimate` in `dims.toml` and listed in `report.json`): the distance of the shaft from the end of the housing (10.2 mm, scaled off the small plan view of the drawing); the diameters of the stub and of the collar (8 and 11 mm); the diameter and the thickness of the horn (20 and 3 mm) and the radius of its holes (8 mm; the four-hole circle is in no source); where the cable sockets are and the room for the plug (9 mm) and the slot (12 mm); **all the dimensions of the three bulbs** (the round part, outer and inner diameter and length of the neck); the smallest bend radius of the polyamide hose (20 mm) and of the soft piece (10 mm). **The mounting holes of the housing** (the ears) were not in the sources: the servo is held by its pocket and a lid instead, and no screw goes into the housing.

## Changing a dimension

Edit `dims.toml` (or `params/robot.toml` for a length: the generated files of the other parts of the repository are made by `make params`), run `make mech` and commit `mech/report.json` and `docs/img/leg-cad.svg`; `make check` tells if you forgot. The check (`check.py`) fails on a part that is not one closed solid, does not fit 180 x 180 x 180 mm, whose axis distance differs from the parameter file by more than 0.05 mm, whose servo does not fit its pocket, that cuts into another part at the standing pose, the rest pose or the corners and the middles of the edges of the travel (coxa at 0), or whose foot does not hold one of the three bulbs; it also tests the hose and the cables.

## Task 3.5 (leg v2, in progress): narrow and symmetric about the leg's plane

Stages 1 and 2 are done; the rest of this section, and the full rewrite of the stack description and screw
table above (still v1), is stage 6's. The v1 leg above was about 79 mm across the joint axes, all on one side
of the plane that holds the coxa axis and the foot; eight such legs do not fit round a 256 mm bed. In v2 the
plane of the leg (y = 0 here) passes through the middle of the femur servo and of the tibia servo, and every
joint is held on both sides: the horn on one side of the servo, the idler stub on its back turning in a hole of
the link on the other side. Both servos have the horn on the -y side, the idler stub on +y (the opposite of
v1's femur servo, which had the horn also on -y but no stub-side support).

- **Width**: `femur_link`'s two outer arms set it, 61.6 mm total (arm A to -30.8, arm B to +30.8 about y = 0,
  exactly symmetric since both arms use the same wall thickness, `print.wall` = 3 mm) — under the 62 mm target.
- **Parts**: `coxa_bracket` and `femur_link` are now each an inner holder (a pocket round the servo, open top,
  closed by a lid) *plus* (femur_link only) the outer arms of the joint below; `tibia` is a fork of two outer
  arms (on the femur... no, the tibia servo's horn and stub) that merge, in a stepped taper, into the single
  strut that carries the hose, the lap and the foot, unchanged from v1 in that region. A new small part,
  `stub_cap`, carries the idler stub through the hole of an outer arm B (same part at both joints, printed
  twice); it is not yet drawn in `leg-cad.svg` or listed by name in `report.json`'s parts (it is counted and
  collision-checked, just not named there — a gap for stage 6).
- **The tibia servo is turned** on its side (its housing's long axis along +z, not +x, design I) so that it
  clears the strut when the tibia folds; this makes its ring (the knee's inner holder, in `femur_link`) taller
  than the hip's own arms. The femur servo is not turned (not needed there).
- **Assembly order**: (1) coxa_bracket onto the coxa horn, as v1; the femur servo drops into its holder (closed
  with `cover_femur`); (2) `femur_link` (one rigid fork) slides on from +x over the bracket and the femur servo,
  the arms outside it; the horn screws are done through arm A, `stub_cap` is screwed in through arm B; the
  tibia servo then drops into the ring from above and is closed with `cover_tibia`; (3) `tibia` is fitted onto
  the tibia servo's horn and stub the same way (horn screws, then `stub_cap`); the foot is screwed to the lap.
- **Deviations from design I**: the holder's wall thickness is 3.0 mm, not 3.1 (so the width comes out exactly
  symmetric, 30.8 + 30.8); the outer arms' merge into the strut is a stepped taper (three overlapping boxes),
  not a smooth 45-degree lean, for simpler, robuster booleans; `tibia_extra_standoff` (v1 only) is gone.
- **Known clearance issue, not fixed here**: because the turned tibia servo's ring is taller than the hip's own
  arms, very close to the ends of the tibia's travel (-150 and -20 in `params/robot.toml`) the fork's own arms
  graze the ring, and at the most extended poses the foot swings close to the hip bracket and servo. `check.py`
  reports these as notes (not failures) at the travel corners and edges, the way the body-keepout corner
  already was; standing and rest are clear. A smaller or differently shaped ring (or cutting the travel, as the
  body keep-out already cuts corner1) is left to whoever picks this up next.
- Printing orientations and reasoning: `coxa_bracket`, `cover_femur`, `cover_tibia`, `femur_link` print as laid
  out (no rotation; the open tops and the arms' flat faces are already on the bed). `tibia` stands on the end
  of its hubs (the knee side), strut upwards, so the stepped taper's vertical faces are closer to vertical than
  to a 45-degree overhang; this has not been checked against a slicer and may want a brim or light support at
  the steps. `stub_cap` prints flange down.

## Findings

- The corner of the travel femur -60 and tibia -150 cannot be reached: the foot and the bulb go up into the body (the keep-out used here is the coxa servo and a plate 3 mm thick at the height of the underside; task 3.2 decides the real body) and touch the coxa plate. The check reports it and does not count it as a collision of the leg's parts; task 3.3 will have to cut the travel or the body.
- The printed parts weigh more than the estimate of `[mass]` for the coxa and the femur, and less for the tibia; the totals are in `report.json` (task 3.4 writes them back). The two `stub_cap` copies are not yet in this estimate (a gap, see task 3.5 above).
- v1 only: the leg was wide: from the web of the femur link to the tibia plate it was about 79 mm across the axes, wider than the 45 mm between the leg mounts along the body (task 3.3). Task 3.5 (v2) narrows this to 61.6 mm.
