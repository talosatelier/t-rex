# Screws

**107 screws, all 2 mm. No nuts, no inserts.** Nobody has assembled this robot yet: every number here comes from the CAD and from datasheets, not from a real build.

The lengths fit the parts in `cad/` today. The thigh, the hip bracket and the shin are being redesigned for V1, so their screws **may change**: they are marked below. We suggest you wait for V1 before you buy anything.

## What to get

| Type | Length | How many | Where |
|---|---|---|---|
| **Flat head** (countersunk), for plastic | 2 × 4 | 1 | neck |
| | 2 × 5 | 15 | neck and head |
| | 2 × 8 | 8 | hips to torso |
| | 2 × 10 | 11 | 9 in neck and head, 2 in the torso |
| **Pan head**, self-tapping, for plastic | M2 × 4 | 16 | feet |
| | M2 × 6 | 32 | legs (24 may change) |
| | M2 × 8 | 6 | legs (all may change) |
| | M2 × 10 | 18 | legs (12 may change) |

- **Flat head: ART 9090 A2 TX6**, by Schäfer + Peters, a stainless screw made for thermoplastics. Head 4.0 mm wide and 1.3 mm high, in lengths of 4, 5, 6, 8 and 10 mm among others (their leaflet "9090 + 9091 + 9191", the page of article 9090 A2 TX). The length includes the head.
- **Pan head:** the kind ROBOTIS calls "PHS M2 TAP". Two shops, [OpenELAB](https://openelab.io/products/dynamixel-xl330-m288-t) and [RoboSavvy](https://robosavvy.co.uk/robotis-openrb-150-starter-kit-12852.html), list 6 of M2 × 6 and 10 of M2 × 8 in the box of each XL330-M288-T. If yours bring them, 15 servos have more than enough of those two lengths: check before you buy. **Neither shop lists M2 × 4 or M2 × 10.** The length does not include the head. Head: 4.2 mm wide at most, or it does not fit in the thigh.
- **Do not use ordinary machine screws** (DIN 965, DIN 7985). The holes of the servo have no thread: the screw has to form it in the plastic, and the drawing of ROBOTIS asks for an "M2 Tapping Screw". We found no test of any of these screws in a real XL330.

**Tools:** a TX6 screwdriver for the flat heads and a small Phillips for the pan heads (PH0 or PH1: try it on the screw). The shaft has to be 4 mm thick at most.

## Before you turn one
- **Never let a screw go more than 3.0 mm into a servo horn or an idler.** That is the depth of the hole in the drawing of ROBOTIS, and the case is right behind. Measure the screw first, and do not swap lengths. With the M2 × 6 of the legs it is 3.0 mm exactly.
- **By hand, and stop as soon as the head sits.** ROBOTIS does not publish a torque, and neither do we.
- The screws that hold the case of the servo together stay where they are.

## Where each one goes

"Horn" is the output disc of the servo. "Idler" is the free disc on its back: servos 3, 4, 9, 10, 11 and 12 need one, and it is not in the box of the servo. "Body" is the case. Servo numbers are those of the [wiring](../wiring/README.md). "Thread" is how much of the screw works inside the servo, from the CAD and without taking off the tip. For the flat heads it can be up to 0.3 mm less, depending on the exact shape of the head.

### Torso: 10 flat head

| Servo | Goes through | Into | Screws | Thread (mm) | How to reach it |
|---|---|---|---|---|---|
| 1 and 2, hip yaw | `torso_frame` | body | 4 × **2 × 8** each | 2.4 | From below, before the legs go on |
| 11, neck | `torso_frame` | body | 2 × **2 × 10** | 2.3 | From the left, with the chest and the back shell off |

### Neck and head: 25 flat head

| Servo | Goes through | Into | Screws | Thread (mm) | How to reach it |
|---|---|---|---|---|---|
| 11, neck | `head_neck_yoke` | horn | 3 × **2 × 5** and 1 × **2 × 4** | 2.3 and 2.4 | **The 2 × 4 is the lowest one:** the part is thinner there and a 2 × 5 would go in too far. Turn the neck 30° or more to reach it |
| | `head_neck_yoke` | idler | 2 × **2 × 5** | 2.4 | |
| 12, head pitch | `head_neck_yoke` | body | 3 × **2 × 10** | 4.1 left, 3.1 right | Two on the left side, one on the right. Tilt the head back 20° and turn it 35°, one way for each side, or the jaw is in the way |
| | `head_head_yoke` | horn | 2 × **2 × 5** | 2.7 | |
| | `head_head_yoke` | idler | 2 × **2 × 5** | 2.7 | |
| 13, head yaw | `head_head_yoke` | horn | 2 × **2 × 5** | 2.3 | |
| | `head_neck_bridge` | body | 2 × **2 × 10** | 3.0 | |
| 14, head roll | `head_neck_bridge` | horn | 2 × **2 × 5** | 2.7 | |
| | `head_frame` | body | 2 × **2 × 10** | 3.6 | |
| 15, jaw | `head_jaw_crank` | horn | 2 × **2 × 5** | 2.8 | The closest to the 3.0 limit of the flat heads: measure these two |
| | `head_frame` | body | 2 × **2 × 10** | 3.5 | |

The holes of the servo body start with a wider stretch where the screw does not bite: 3.5 mm on the side of the horn and 4.5 mm on the other. That is why the body screws here are 10 mm long: with 8 mm, some would bite only 1 mm.

### Legs: 72 pan head, 36 in each leg

The table is for the left leg. The right one is its mirror: servos 2, 4, 6, 8 and 10.

| Servo | Goes through | Into | Screws | Thread (mm) | Notes |
|---|---|---|---|---|---|
| 1, hip yaw | `leg_hip_link` | horn | 4 × **M2 × 6** | 3.0 | |
| 3, hip roll | `leg_hip_link` | body | 1 × **M2 × 10** | 4.1 | The upper one |
| | `leg_hip_block` and `leg_hip_link` | body | 2 × **M2 × 10** | 3.3 | They hold the block and the servo together |
| | `leg_hip_bracket` | horn | 4 × **M2 × 6** | 3.0 | **May change** |
| | `leg_hip_bracket` (slot) | idler | 2 × **M2 × 8** | 3.0 | **May change.** Put them in on the bench and leave 5 mm out under the head: the slot of the bracket slides over them. Nothing tightens this joint, [a known problem](status.md) |
| 5, hip pitch | `leg_hip_bracket` | horn | 4 × **M2 × 6** | 2.9 | **May change.** Before the thigh goes on |
| | `leg_thigh` | body | 2 × **M2 × 10** | 3.7 | **May change** |
| 7, knee | `leg_thigh` | body | 2 × **M2 × 10** | 3.7 | **May change** |
| | `leg_shin` | horn | 4 × **M2 × 6** | 3.0 | **May change** |
| 9, ankle | `leg_shin` | body | 2 × **M2 × 10** | 4.0 and 3.5 | **May change.** One on each side |
| | `leg_foot` | horn | 4 × **M2 × 4** | 2.2 | |
| | `leg_foot` | idler | 4 × **M2 × 4** | 2.2 | |
| none | `leg_cover` | `leg_thigh` | 1 × **M2 × 8** | - | **May change.** Into the printed plastic of the thigh, in a 1.6 mm hole |

### No screws
Tail, chest, arms, back shell, battery tray and its cover, boards, sensor, wire splice box, skull, jaw, tongue, eyes, camera, jaw rod, soles and claws. They clip, slide or hook in.

## What we have not checked
- **How hard any of these screws holds in the plastic of the servo, and for how long:** we have no number, and nobody has tested it.
- **The flat head screw is up to 2.1 mm thick** and the entrance of the servo body is 2.0 mm, so it may rub on the way in.
- **The real length of the screws.** Makers allow some tolerance, and with the horns it matters: measure them.
