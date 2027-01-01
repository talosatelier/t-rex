# What is checked and what is not

**Beta, 28 December 2026.** New head, chest, arms and neck, with the first version of the feet.

## Checked, in simulation or by calculation
- **Walking** (policy `remata_2_3350`), with the weights of this version: flat ground, 0, 0.05, 0.10, 0.15 and 0.18 m/s, 64
  robots at each speed, none falls. On ±3 mm bumps, 80 robots at 0.10 and 0.18 m/s, none falls. At 0.05 m/s it only makes half
  of the speed it is asked for.
- **The weaker motor:** with the curve the servo maker publishes, 64 robots at 0.10 m/s and 64 at 0.18, none falls.
- **Turning:** a 34-second route with turns, 16 robots, none falls. A program corrects the heading, as a person with a remote
  control would.
- **STEP files:** each one has the same volume and outer size as its STL.

## V1 preview
- **Walking with the new curved soles** (policy `model_5850`): none falls in 15 tests of 64 robots.
  [The numbers, and what is missing](../v1-preview/README.md).

## Known problems
- **The legs are too weak for long walks,** by our own calculation: thigh, hip bracket and shin. V1 changes their shape.
- **The first feet** are too weak as well, printed standing up.
- We used to give hours here. They came from a calculation with a mistake in it, so we took them out while we redo it.
- **The rear support of the hip roll servo is loose.** Its slot is 2.3 mm wide for a 2 mm screw, and nothing tightens it.
- **The leg joints have some play.** The holes are 2.4 mm for 2 mm screws, so a part can turn a little if a screw loosens.
- **Ten of the 15 servos have their case held by only two screws:** hip pitch, knee and ankle in both legs, neck, head yaw, head
  roll and jaw. Two screws make a line, and the servo can turn a little around it until its case touches the part. V1 has to
  fix it.
- **In some extreme poses, parts of the leg overlap** the battery tray, the casing or the foot, by up to 0.6 mm in the model.
  We used to say here that the shin passes less than 0.5 mm from the tray while walking: that came from an old walk. With the
  walk of the V1 preview it stays more than 4 mm away, in simulation. With the walk of this beta it is not measured.
- **The tongue and the jaw overlap** by about 7 mm³.
- **The neck is too weak as drawn,** by our own calculation, now with its mistake corrected. Part of the problem is the gap
  between the neck and its servo: tightening the screws to close it bends the part. V1 changes its shape.
- **The torso frame** that holds the neck is still being worked out again, and its ring was never checked.
- **The roar** falls over in 40 of 48 tests with the motor curve published by the maker.
- **With the new curved soles, the ball motion of this beta falls over:** 48 of 48 tests, always forwards. With the flat soles of
  the beta and the same weight, 48 of 48 pick it up. The motion has to be written again for the new soles.

## Not done
- Nothing has been printed, weighed, wired or run on a real robot. All the weights are calculated.
- There is no program for the real robot yet: only the simulation.
- The robot does not see the ball: it repeats the same motion, so the ball has to be in its exact place. In an earlier version of
  the motion, a ball 1 cm too close was picked up only 58 % of the time.
- The roar and the ball were tested with a robot 7 g lighter than this one (1113 g instead of 1120 g).
- There are no print settings and no assembly guide. There is a [list of the screws](screws.md): nobody has put them in yet.
- Tail and sound: the tail does not move and the roar is silent.
