"""Lo que cambia de un robot simulado a otro: masas, centros de masas y retraso del servo. Lo usan tarea.py, ../../codigo/tarea.py y, si quiere, la ventana D: una sola versión.

Por qué existe (medido el 22-12-2026 en el modelo montado, tmp/dr/mide.log): se pedían ±5 mm en el centro del tronco y salían 0,0, porque `randomize_mass_inertia`
(pseudo_inertia) reescribe el centro desde el valor de fábrica y corría después de `randomize_com`; la masa solo variaba en el tronco; `randomize_head_com` movía además la
cadera DERECHA (`bearing_roll`, que en MicroDuck es de la cabeza) y no la izquierda; y el retraso se sorteaba en cada paso de 5 ms. Lo vigila prueba_azar.py.
"""
from __future__ import annotations
import math
from mjlab.envs.mdp import dr
from mjlab.managers import EventTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg

# El retraso se sortea al empezar cada intento y se queda fijo, uno por robot. per_env_phase=False es obligatorio: con True y un periodo enorme no se sortea nunca y queda en CERO.
RETRASO = dict(delay_min_lag=3, delay_max_lag=6, delay_update_period=10 ** 9, delay_per_env_phase=False)      # pasos de 5 ms: 15 a 30 ms
VIEJOS = ('base_com', 'randomize_com', 'randomize_head_com', 'randomize_mass_inertia')


def varia_masas(cfg, varia):
    """varia: {cuerpo del MJCF: {'masa': ± en tanto por uno, 'centro_mm': [±x, ±y, ±z]}} — lo saca robot_a_mjcf.py del origen de cada pieza («varia» de modelos/<robot>.json).
    Un solo suceso por eslabón cambia masa, inercia y centro a la vez, así que ninguno pisa a otro. Se sortea una vez por robot (startup)."""
    for k in VIEJOS: cfg.events.pop(k, None)
    for c, v in varia.items():
        t = [(-x / 1000, x / 1000) for x in v['centro_mm']]; m = v['masa']
        cfg.events[f'masa_{c}'] = EventTermCfg(func=dr.pseudo_inertia, mode='startup', params={'asset_cfg': SceneEntityCfg('robot', body_names=(f'^{c}$',)), 'alpha_range': (math.log(1 - m) / 2, math.log(1 + m) / 2), 't1_range': t[0], 't2_range': t[1], 't3_range': t[2]})
    return cfg
