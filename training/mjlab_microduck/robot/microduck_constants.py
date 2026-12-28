"""Versión recortada (CAMBIADA) de robot/microduck_constants.py de microduck_rl (Pollen Robotics, Apache-2.0).

La configuración de la tarea importa este nombre y después tarea.py pone en su sitio el robot de robot_montado.json.
"""
from mjlab.entity import EntityCfg


def sin_robot():
    raise RuntimeError('aquí no va el robot de Pollen: tarea.py tiene que poner el suyo')


MICRODUCK_WALK_ROBOT_CFG = EntityCfg(spec_fn=sin_robot)
