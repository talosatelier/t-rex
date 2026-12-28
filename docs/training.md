# Training

The walk was trained with [mjlab](https://github.com/mujocolab/mjlab) (MuJoCo Warp) on two T4 GPUs. The code comes from
[microduck_rl](https://github.com/pollen-robotics/microduck_rl) by Pollen Robotics, adapted to this robot. **File names, options and comments are in Spanish
for now.**

```sh
cd training
uv venv --python 3.12 && uv pip install --no-deps -r requisitos.txt
python robot_a_mjcf.py robots/robot_montado.json salida/modelos      # makes the simulation model

# measure the trained policy (add APARATO=cpu to run without a GPU)
python evalua.py montado_5V politicas/remata_2_3350/model_3350.pt --otro-robot --nombre test --velocidades 0,.1,.15 --por 16

# keep training from it
python entrena.py montado_5V --nombre mine --desde politicas/remata_2_3350/model_3350.pt --mas 1000
```

| File | What it is |
|---|---|
| `robots/robot_montado.json` | The robot: every part with its weight, joints, limits and contact shapes |
| `tarea.py` | The task: rewards, limits, and what changes from robot to robot |
| `entrena.py`, `evalua.py`, `corre.py` | Train, measure, and run a whole session |
| `politicas/remata_2_3350/` | The policy of the video. It was trained with the previous weights (1073 g) and measured with these (1120 g) |
| `plan.json` | The settings of the runs and what they had to pass |
