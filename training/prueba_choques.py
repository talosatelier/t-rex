#!/usr/bin/env python3
"""Los choques del fichero del robot llegan vivos a la simulación. Nace de un fallo real: mjlab apagaba muslo, tibia y pie, y se entrenó un día entero con las patas atravesándose.

  APARATO=cpu python prueba_choques.py [caso]      (sin caso: el primero de plan.json cuyo robot exista)

1. Cada forma conserva en el modelo compilado el contype/conaffinity de su MJCF, y lo de solo dibujo sigue en 0/0.
2. En 400 posturas al azar chocan las mismas parejas que en el MJCF, y hay de verdad posturas con las patas cruzadas (control).
3. Cada pareja de «chocan_entre_si» choca de verdad en la simulación en alguna postura (se buscan también fuera de los topes: dentro, algunas no llegan a tocarse).
4. El sensor `self_collision`, el que usan el premio y la medida, da 0 de pie y contacto con las patas cruzadas.
5. Sobra sitio en njmax y nconmax con el robot moviéndose al azar, cayéndose y enredándose.
"""
import json, os, sys
import mujoco, numpy as np, torch
import robot_a_mjcf as G
AQUI = os.path.dirname(os.path.abspath(__file__)); D = os.environ.get('APARATO', 'cuda:0'); PLAN = json.load(open(os.environ.get('PLAN', f'{AQUI}/plan.json'))); arg, sys.argv = sys.argv[1:], sys.argv[:1]
caso = arg[0] if arg else next(c for c, x in PLAN['casos'].items() if os.path.exists(f"{AQUI}/robots/{x['robot']}"))
import tarea as T
G.genera(f"{AQUI}/robots/{PLAN['casos'][caso]['robot']}", f'{T.SALIDA}/modelos')
from mjlab.envs import ManagerBasedRlEnv
inf, ruta = T.datos(caso); crudo = mujoco.MjModel.from_xml_path(ruta); bien = True


def ok(c, t):
    global bien; bien &= bool(c); print('BIEN' if c else 'MAL ', t, flush=True)


def parejas(m, d, q, pre=''):
    """Pone la postura (tronco a 0,5 m) y devuelve las parejas de formas del robot que se tocan."""
    d.qpos[:] = 0
    for i in range(m.njnt):
        n = m.joint(i).name.removeprefix(pre); a = m.jnt_qposadr[i]
        if m.jnt_type[i] == mujoco.mjtJoint.mjJNT_FREE: d.qpos[a:a + 7] = [0, 0, .5, 1, 0, 0, 0]
        else: d.qpos[a] = q[n]
    mujoco.mj_fwdPosition(m, d); return {tuple(sorted(m.geom(g).name.removeprefix(pre) for g in (c.geom1, c.geom2))) for c in d.contact[:d.ncon]}


N = 16; cfg = T.hace_cfg(caso, N, dispersion=0.0); cfg.seed = 1; cfg.curriculum = {}
for k in list(cfg.terminations):
    if k != 'time_out': del cfg.terminations[k]
env = ManagerBasedRlEnv(cfg=cfg, device=D); env.reset(); m = env.sim.mj_model; pre = 'robot/'; geoms = [crudo.geom(i).name for i in range(crudo.ngeom)]
mal = {n: (a, b) for n in geoms if (a := (int(m.geom(pre + n).contype[0]), int(m.geom(pre + n).conaffinity[0]))) != (b := (int(crudo.geom(n).contype[0]), int(crudo.geom(n).conaffinity[0])))}
vivas = {n: (int(crudo.geom(n).contype[0]), int(crudo.geom(n).conaffinity[0])) for n in geoms if crudo.geom(n).contype[0]}; ok(not mal, f'las {len(geoms)} formas conservan sus choques: {vivas}' if not mal else f'formas cambiadas (simulación, MJCF): {mal}')
dib = [n for n in geoms if crudo.geom(n).group[0] == 2]; ok(all(int(m.geom(pre + n).contype[0]) == int(m.geom(pre + n).conaffinity[0]) == 0 for n in dib), f'lo de solo dibujo ({len(dib)} formas) no choca')
dc, dm = mujoco.MjData(crudo), mujoco.MjData(m); J = [crudo.joint(i).name for i in range(1, crudo.njnt)]; rng = np.random.default_rng(0); pie = inf['postura']
ok(not parejas(m, dm, pie, pre), 'de pie no se toca nada'); iguales, cruzada, n_cr = True, None, 0
for _ in range(400):
    q = {j: rng.uniform(*crudo.jnt_range[i + 1]) for i, j in enumerate(J)}; a, b = parejas(crudo, dc, q), parejas(m, dm, q, pre); iguales &= a == b
    x = [p for p in a if not any('foot_collision' in g for g in p)]; n_cr += bool(x)
    if len(x) > len(cruzada[1] if cruzada else []): cruzada = (q, x)
ok(iguales, 'en 400 posturas al azar chocan las mismas parejas que en el MJCF'); ok(n_cr > 0, f'control: en {n_cr} de ellas se tocan muslos, tibias o pies, no solo las suelas; la peor, {cruzada[1] if cruzada else None}')
rj = json.load(open(f"{AQUI}/robots/{PLAN['casos'][caso]['robot']}")); GR = {({'pie_L': 'left', 'pie_R': 'right'}[c['cuerpo']] + '_foot_collision' if c['tipo'] == 'suela' else c['nombre']): c['grupo'] for c in rj['choques']}; vistas, mal2 = {}, 0
for _ in range(1500):
    q = {j: float(np.clip(1.6 * rng.uniform(*crudo.jnt_range[i + 1]), -2, 2)) for i, j in enumerate(J)}; a = parejas(crudo, dc, q); b = parejas(m, dm, q, pre); mal2 += a != b
    for x in b:
        if x[0] in GR and x[1] in GR: k = tuple(sorted((GR[x[0]], GR[x[1]]))); vistas.setdefault(k, set()).add(x)
pide = {tuple(sorted(p)) for p in rj['chocan_entre_si']}; ok(pide <= set(vistas) and not mal2, f'las {len(pide)} parejas de grupos chocan en la simulación: ' + ', '.join(f"{'–'.join(k)} ({len(v)} parejas de formas)" for k, v in sorted(vistas.items())) + (f'; NUNCA {sorted(pide - set(vistas))}' if pide - set(vistas) else '')); ok(set(vistas) <= pide, 'y ninguna que no se haya pedido')
rob = env.scene['robot']; ids = torch.arange(N, device=D); L = list(rob.joint_names); base = rob.data.default_joint_pos.clone()
def sensor(q):
    p = base.clone()
    for j, v in q.items(): p[:, L.index(j)] = v
    r = rob.data.default_root_state.clone(); r[:, :3] = env.scene.env_origins; r[:, 2] += .5; r[:, 7:] = 0
    rob.write_root_state_to_sim(r, env_ids=ids); rob.write_joint_state_to_sim(p, torch.zeros_like(p), env_ids=ids); env.sim.forward(); env.scene.update(0.0); env.sim.sense() if hasattr(env.sim, 'sense') else None
    return int((env.scene['self_collision'].data.found.sum(-1) > 0).sum())
a = sensor(pie); b = sensor(cruzada[0]) if cruzada else 0; ok(a == 0 and b == N, f'sensor self_collision: de pie avisa en {a} de {N} robots; en la postura con más choques, en {b} de {N}')
env.reset(); nef = nac = 0
with torch.inference_mode():
    for i in range(150):
        env.step(torch.randn(N, 14, device=D) * 1.0); w = env.sim.wp_data; nef = max(nef, int(w.nefc.numpy().max())); nac = max(nac, int(w.nacon.numpy().max()))
ok(nef < .8 * cfg.sim.njmax and nac < .8 * cfg.sim.nconmax * N, f'sitio para contactos moviéndose al azar 3 s: {nef} restricciones por robot (tope {cfg.sim.njmax}) y {nac / N:.1f} contactos por robot de media en el peor paso (tope {cfg.sim.nconmax})')
print('TODO BIEN' if bien else 'HAY FALLOS'); sys.exit(0 if bien else 1)
