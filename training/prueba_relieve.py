#!/usr/bin/env python3
"""El suelo irregular se entrena de verdad: nadie nace «fuera del terreno». Nace de un fallo real (22-12-2026, lo vio la ventana D): pon_relieve crea 4 columnas de suelo
y declaraba 1; mjlab calcula el borde con lo declarado y cortaba a unos 50 de cada 64 robots en cada paso, como «fin por tiempo», sin contar como caída.

  APARATO=cpu python prueba_relieve.py [caso] [abierto|todos]      (sin caso: el primero de plan.json cuyo robot exista; sin parte: las dos. Cada parte puede ir en su proceso)

1. Las filas y columnas declaradas son las que el generador ha construido.
2. Con el suelo recién abierto y con todos los escalones abiertos, 0 robots fuera del terreno en 5 pasos, y los robots ocupan todas las columnas.
"""
import json, os, sys
import torch
import robot_a_mjcf as G
AQUI = os.path.dirname(os.path.abspath(__file__)); D = os.environ.get('APARATO', 'cuda:0'); PLAN = json.load(open(os.environ.get('PLAN', f'{AQUI}/plan.json'))); arg, sys.argv = sys.argv[1:], sys.argv[:1]
PARTES = {'abierto': ('recién abierto', 100), 'todos': ('con todos los escalones abiertos', 0)}; partes = [p for p in PARTES if p in arg] or list(PARTES); arg = [x for x in arg if x not in PARTES]
caso = arg[0] if arg else next(c for c, x in PLAN['casos'].items() if os.path.exists(f"{AQUI}/robots/{x['robot']}"))
import tarea as T
G.genera(f"{AQUI}/robots/{PLAN['casos'][caso]['robot']}", f'{T.SALIDA}/modelos')
from mjlab.envs import ManagerBasedRlEnv
N, ESC, bien = 64, (0., 1., 2., 3.), True


def ok(c, t):
    global bien; bien &= bool(c); print('BIEN' if c else 'MAL ', t, flush=True)


for que, cada in (PARTES[p] for p in partes):
    cfg = T.pon_relieve(T.hace_cfg(caso, N), ESC, 0, cada); cfg.seed = 1; env = ManagerBasedRlEnv(cfg=cfg, device=D); env.reset(); t = env.scene.terrain; g = t.cfg.terrain_generator
    hechas = tuple(t.terrain_origins.shape[:2]); ok((g.num_rows, g.num_cols) == hechas, f'{que}: declaradas {(g.num_rows, g.num_cols)} filas y columnas, construidas {hechas}')
    a = torch.zeros(N, env.action_manager.total_action_dim, device=D); n = []
    for _ in range(5): env.step(a); n.append(int(env.termination_manager.get_term('out_of_terrain_bounds').sum()))
    ok(sum(n) == 0, f'{que}: fuera del terreno en los 5 primeros pasos, de {N}: {n}')
    ok(len(set(t.terrain_types.tolist())) == hechas[1], f'{que}: columnas ocupadas {sorted(set(t.terrain_types.tolist()))}, escalones ocupados {sorted(set(t.terrain_levels.tolist()))}'); env.close()
print('TODO BIEN' if bien else 'HAY FALLOS'); sys.exit(0 if bien else 1)
