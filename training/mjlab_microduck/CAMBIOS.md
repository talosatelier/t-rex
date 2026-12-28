Subconjunto de https://github.com/pollen-robotics/microduck_rl (Apache-2.0, ver LICENSE). Copyright Pollen Robotics.

- Sin cambios: `actuator/`, `tasks/mdp.py`, `tasks/microduck_velocity_env_cfg.py`, `tasks/symmetry.py`.
- CAMBIADO `robot/microduck_constants.py`: solo queda lo que importa la tarea de andar. No carga el robot de Pollen.
- CAMBIADO `tasks/__init__.py`: solo queda `MicroduckOnPolicyRunner`. No registra las demás tareas ni envía trabajos a otros servicios.
- No se incluyen sus mallas (CC BY-NC-SA 4.0), sus MJCF ni sus políticas.
