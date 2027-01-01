# V1 preview: walking with new feet

![The T-rex walks with its new feet, in simulation](../media/trex-v1-preview.webp)

**A preview, not V1.** It is the beta with a new curved rubber sole, and a policy that learned to walk with it.
Everything here is a simulation: nothing has been printed.

## Watch it

```sh
cd robot
python view.py ../v1-preview/walk.npz
```

## How well it walks

Flat ground, 64 robots in each test, 10 seconds, at 0, 0.05, 0.10, 0.15 and 0.18 m/s, with soft, medium and hard rubber
(11, 17 and 40 N/mm). We wrote down what it had to pass before training.

| Test | Result |
|---|---|
| Falls | **None** in the 15 tests |
| Speed, asked for 0.10 m/s or more | 98 to 108 % of what it is asked for |
| Speed, asked for 0.05 m/s | Only 26 to 44 % |
| With the weaker motor curve its maker publishes | 0 of 50 fall at 0.10 m/s, and 0 of 50 at 0.18 |
| With pushes | 0 of 50 fall at 0.10 m/s, and 0 of 50 at 0.18 |

The policy of the beta fell almost every time on these soles with soft rubber: it had to learn again.

## Not done yet

- **The legs are still those of the beta,** and by our own calculation they are too weak for long walks.
  Nobody has printed it yet. If you do, tell us [how it went](https://github.com/talosatelier/t-rex/issues).
- **The sole is only its outer shape.** How stiff it is depends on how it is printed inside, and nobody has tested that.
- **The ball motion of the beta does not work with these feet:** it falls over in 48 of 48 tests. It has to be written again.
- **Bumps slow it down.** On ±3 mm bumps, asked for 0.10 m/s, with medium rubber (20 N/mm): 1 of 192 falls and it makes
  0.08 m/s. With the weaker motor curve, 2 of 192 fall and it makes 0.06 m/s.
- Not tested with these feet: turning and the roar.

## Files

| File | What it is |
|---|---|
| `cad/` | The two curved soles, STL, in their place on the robot. The rest of the parts are in [`../cad`](../cad/PARTS.md) |
| `trex_v1.xml`, `walk.npz` | The robot to look at, and the recording |
| `robot_montado.json` | The robot to train with |
| `policy/model_5850.pt` | The policy: 2500 more iterations from the one of the beta, 2.7 hours on one T4 |
| `plan.json` | The settings of the training |

To train or measure with it, follow [the guide](../docs/training.md) after copying the robot:

```sh
cp v1-preview/robot_montado.json training/robots/robot_montado.json
cd training
python robot_a_mjcf.py robots/robot_montado.json salida/modelos
python evalua.py montado_5V ../v1-preview/policy/model_5850.pt --nombre v1 --velocidades 0,.1,.15 --por 16
```
