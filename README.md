<div align="center">

# TALOS T-rex

### A small walking T-rex, designed with [TALOS](https://github.com/talosatelier/talos)

**Beta. Designed and simulated. Nobody has printed or built it yet.**

![Status: beta](https://img.shields.io/badge/status-beta-4B0BA0)
[![License: MIT](https://img.shields.io/badge/license-MIT-555)](LICENSE)

</div>

![The T-rex walks, roars and picks up a ball, in simulation](media/trex-beta.webp)

<p align="center"><sub>Everything here is a physics simulation. Walking is learned. The roar and the ball are motions written by hand.</sub></p>

> [!IMPORTANT]
> **Nobody has printed it yet. Want to be the first?** Print it, check it and tell us how it went: what fits, what does not
> and what breaks. Every report makes the next version better. Open an [issue](https://github.com/talosatelier/t-rex/issues)
> or write in [Discussions](https://github.com/talosatelier/t-rex/discussions).
>
> **Before you start, what we already know:**
> - By our own calculation, the legs of this version are too weak for long walks. V1 changes their shape. If you want a robot
>   that walks, wait for V1 before you buy the servos.
> - There are no print settings and no assembly guide yet, only a [list of the screws](docs/screws.md).
> - The [wiring](wiring/README.md) has never been tried with real wire. Do not solder from it, and do not connect a battery.

## What you can do today

**Watch it move**, on any computer with Python:

```sh
git clone https://github.com/talosatelier/t-rex
cd t-rex/robot
pip install mujoco numpy
python view.py clips/walk.npz    # or clips/roar.npz, clips/ball.npz
```

**Open the CAD.** 47 printed parts in [`cad/`](cad/PARTS.md): STL for all of them, STEP for the mechanical ones.

**Train it.** The robot, the rewards and the walking policy are in [`training/`](docs/training.md).

## What works, and how we know

| Motion | How it is made | Result in simulation |
|---|---|---|
| **Walk** | Learned (reinforcement learning) | 0 of 64 robots fall at each speed from 0 to 0.18 m/s, on flat ground |
| **Roar** | Written by hand | 0 of 48 fall with our motor model, 40 of 48 with the weaker curve its maker publishes |
| **Pick up a ball** | Written by hand | 93 of 96 pick it up, 1 falls. Soft 36 mm ball, placed in front of the robot |

Every robot in those tests has slightly different weights, friction and motors. None of this has run on a real robot.

## V1, coming soon

**It already walks with its new feet, in simulation.** The soles, the policy and a video are in the
[V1 preview](v1-preview/README.md). Still to come:

- Stronger legs.
- The roar and the ball, with the new feet.
- The definitive wiring, print settings and an assembly guide.

## What is in each folder

| Folder | What it has |
|---|---|
| [`cad/`](cad/PARTS.md) | The printed parts, STL and STEP |
| `robot/` | The whole robot for [MuJoCo](https://mujoco.org), the viewer and the three recordings |
| [`training/`](docs/training.md) | What we trained the walk with, and the trained policy |
| [`v1-preview/`](v1-preview/README.md) | The new feet, and the policy that walks with them |
| [`wiring/`](wiring/README.md) | The wiring, as drawn today |
| [`docs/`](docs/status.md) | What is checked and what is not |

The robot has 15 Dynamixel XL330-M288-T servos, an OpenRB-150 board, a Raspberry Pi Zero 2 W and one camera battery. It also
needs [107 screws](docs/screws.md) and 6 idlers, the free discs on the back of some servos, which are sold apart.
In the 3D model, the servos, the OpenRB board and the 5 V converter are plain blocks: we do not redistribute their makers'
files. Download them from [ROBOTIS](https://www.robotis.com) and [Pololu](https://www.pololu.com/product/4091).

## Made your own version? Show it to us

Change it, share it, sell it: the license lets you. If you redesign it, we would love to see it in
[Discussions](https://github.com/talosatelier/t-rex/discussions). Ideas, questions and fixes are welcome too.

## License

[MIT](LICENSE), except what comes from others: see [NOTICE](NOTICE.md).
