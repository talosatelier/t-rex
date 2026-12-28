#!/usr/bin/env python3
"""Cada junta corta en SU límite de corriente de entrada, el del caso en plan.json («L_A»). Nace de un hueco real (23-12-2026): el límite iba por modelo de motor y las 14 juntas, todas XL330, llevaban 1,75 A;
los cables y el convertidor del robot montado solo aguantan el reparto por junta (3 A por pierna).

  APARATO=cpu python prueba_limites.py [caso]      (sin caso: el primero de plan.json cuyo robot exista)

1. Con el servo pedido a fondo, parado y a ±3 rad/s, la corriente de entrada de cada junta llega a su límite y no lo pasa, en todos los robots y con cada modelo de motor.
2. Con un pedido pequeño ninguna corta, y sin límite todas pasan del suyo (controles).
3. Un caso al que le falta una junta se rechaza.
4. Si está el reparto de origen (torso/propuesta/limites_corriente.json; no va en el paquete), los números del caso son los suyos.
"""
import json, os, sys
import torch
import robot_a_mjcf as G
AQUI = os.path.dirname(os.path.abspath(__file__)); D = os.environ.get('APARATO', 'cuda:0'); PLAN = json.load(open(os.environ.get('PLAN', f'{AQUI}/plan.json'))); arg, sys.argv = sys.argv[1:], sys.argv[:1]
caso = arg[0] if arg else next(c for c, x in PLAN['casos'].items() if os.path.exists(f"{AQUI}/robots/{x['robot']}"))
import tarea as T
G.genera(f"{AQUI}/robots/{PLAN['casos'][caso]['robot']}", f'{T.SALIDA}/modelos')
from mjlab.actuator.actuator import ActuatorCmd
from mjlab.envs import ManagerBasedRlEnv
bien, N = True, 16; corta = lambda j: j.removeprefix('left_').removeprefix('right_')


def ok(c, t):
    global bien; bien &= bool(c); print('BIEN' if c else 'MAL ', t, flush=True)


L = PLAN['casos'][caso]['L_A']; mot = T.datos(caso)[0]['motores']; quiere = {j: L.get(corta(j), L.get(m)) for j, m in mot.items()}; por_junta = any(corta(j) in L for j in mot)
cfg = T.hace_cfg(caso, N); cfg.seed = 1; env = ManagerBasedRlEnv(cfg=cfg, device=D); env.reset(); rob = env.scene['robot']; vistas = {}; pasan = {}; libres = {}
for a in rob.actuators:
    nom = [rob.joint_names[i] for i in a._target_ids_list]; J = len(nom); z = torch.zeros(N, J, device=D)            # los nombres, de la columna que mueve cada uno en la simulación
    def corriente(e, w):
        a.compute(ActuatorCmd(position_target=z + e, velocity_target=z, effort_target=z, pos=z, vel=z + w)); return a.traza['i_entrada'].abs().cpu(), a.traza['toca_corriente'].cpu()
    X = [corriente(e, w)[0] for e in (3., -3.) for w in (0., 3., -3.)]; mayor = torch.stack(X).amax((0, 1)); menor = torch.stack([X[0], X[3]]).amin((0, 1)); toca = corriente(.002, 0.)[1].any(0)
    guarda, a.i_entrada = a.i_entrada, None; sin = corriente(3., 0.)[0].amin(0); a.i_entrada = guarda
    for k, j in enumerate(nom): vistas[j] = (float(menor[k]), float(mayor[k])); pasan[j] = bool(toca[k]); libres[j] = float(sin[k])
ok(set(vistas) == set(mot), f'están las {len(mot)} juntas'); mal = {j: (quiere[j], [round(x, 3) for x in v]) for j, v in vistas.items() if max(abs(v[0] - quiere[j]), abs(v[1] - quiere[j])) > 1e-3}
ok(not mal, f'cada junta corta en su límite: ' + ', '.join(f'{j} {v[1]:.2f}' for j, v in vistas.items()) + ' A' if not mal else f'no cortan en su límite (pedido, [menor, mayor] A): {mal}')
ok(not any(pasan.values()), 'control: con un pedido pequeño no corta ninguna'); poco = [j for j in mot if libres[j] <= quiere[j] + 1e-3]; ok(not poco, f'control: sin límite todas pasan del suyo (la que menos, {min(libres.values()):.2f} A)' if not poco else f'sin límite no pasan del suyo: {poco}')
if por_junta:
    q = dict(L); q.pop(corta(next(iter(mot)))); viejo = T.CASOS[caso]; T.CASOS[caso] = {**viejo, 'L_A': q}
    try: T.motores(caso); ok(False, 'se acepta un caso al que le falta una junta')
    except ValueError as e: ok(True, f'le falta una junta y se rechaza: {e}')
    T.CASOS[caso] = viejo
    pierna = sum(quiere[j] for j in mot if j.startswith('left_')); print(f'     una pierna, todo a la vez: {pierna:.2f} A; las {len(mot)} juntas: {sum(quiere.values()):.2f} A')
else: ok(caso != 'montado_5V', 'el caso lleva el límite por modelo de motor, no por junta')
f = f'{AQUI}/../../../torso/propuesta/limites_corriente.json'
if por_junta and os.path.exists(f):
    o = {s['junta_en_andar']: s['limite_A'] for s in json.load(open(f))['servos']}; dif = {j: (L.get(j), o.get(j)) for j in map(corta, mot) if L.get(j) != o.get(j)}; ok(not dif, 'los números son los del reparto de origen' if not dif else f'no son los del reparto (caso, origen): {dif}')
print('TODO BIEN' if bien else 'HAY FALLOS'); sys.exit(0 if bien else 1)
