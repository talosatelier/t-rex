#!/usr/bin/env python3
"""Lo que se pide que cambie de un robot simulado a otro, cambia de verdad en el modelo ya montado. Nace de tres fallos reales (22-12-2026): se pedían ±5 mm en el centro de masas del tronco y salían 0;
la masa solo variaba en el tronco; y el retraso del servo se sorteaba en cada paso de 5 ms en vez de ser el de cada robot.

  APARATO=cpu python prueba_azar.py [caso]      (sin caso: el primero de plan.json cuyo robot exista)

1. Cada eslabón varía en masa y en centro (x, y, z), llena su margen y no se sale de él; y sigue igual después de empezar otro intento.
2. Cada robot tiene un retraso de 3 a 6 pasos que no cambia dentro del intento.
3. Con motores mezclados, cada robot da exactamente el par y el rozamiento de su modelo de motor, y los dos modelos dan pares distintos (control).
"""
import copy, json, os, sys
import torch
import robot_a_mjcf as G
AQUI = os.path.dirname(os.path.abspath(__file__)); D = os.environ.get('APARATO', 'cuda:0'); PLAN = json.load(open(os.environ.get('PLAN', f'{AQUI}/plan.json'))); arg, sys.argv = sys.argv[1:], sys.argv[:1]
caso = arg[0] if arg else next(c for c, x in PLAN['casos'].items() if os.path.exists(f"{AQUI}/robots/{x['robot']}"))
import tarea as T
G.genera(f"{AQUI}/robots/{PLAN['casos'][caso]['robot']}", f'{T.SALIDA}/modelos')
from mjlab.envs import ManagerBasedRlEnv
bien, N = True, 128


def ok(c, t):
    global bien; bien &= bool(c); print('BIEN' if c else 'MAL ', t, flush=True)


inf, _ = T.datos(caso); cfg = T.hace_cfg(caso, N); cfg.seed = 1; env = ManagerBasedRlEnv(cfg=cfg, device=D); env.reset(); m = env.sim.mj_model; act = env.scene['robot'].actuators; L = lambda x: torch.as_tensor(x if torch.is_tensor(x) else x[...] if hasattr(x, '_tensor') else x.numpy()).clone().cpu()
# ---- 1. masas y centros
C = [b for b in range(1, m.nbody) if m.body(b).name.startswith('robot/')]; nom = [m.body(b).name.removeprefix('robot/') for b in C]; V = inf.get('varia', {})
def lee():
    ma, ip = L(env.sim.model.body_mass), L(env.sim.model.body_ipos); ma, ip = (x.expand(N, *x.shape[1:]) for x in (ma, ip)); return ma[:, C] / torch.tensor(m.body_mass[C]) - 1, (ip[:, C] - torch.tensor(m.body_ipos[C])) * 1000
r, c = lee(); quietos = [n for i, n in enumerate(nom) if r[:, i].abs().max() < 1e-4]; sin_centro = [n for i, n in enumerate(nom) if (c[:, i].abs().max(0).values < 1e-2).any()]
ok(not quietos, f'masa: varía en los {len(C)} eslabones' if not quietos else f'masa: no varía en {quietos}'); ok(not sin_centro, 'centro de masas: varía en todos, en x, y, z' if not sin_centro else f'centro de masas: no se mueve en {sin_centro}')
if V:
    mal = []
    for i, n in enumerate(nom):
        v = V[n]; x = torch.cat([r[:, i].abs().max()[None] / v['masa'], c[:, i].abs().max(0).values / torch.tensor(v['centro_mm']).clamp(min=1e-9)])
        if x.min() < .85 or x.max() > 1.001: mal.append((n, [round(float(k), 2) for k in x]))
    ok(not mal, 'cada eslabón llena su margen y no se sale (tronco: masa ±{:.1f} %, centro ±{} mm)'.format(100 * V['trunk_base']['masa'], V['trunk_base']['centro_mm']) if not mal else f'fuera de su margen o sin llenarlo (masa, x, y, z; 1 = todo el margen): {mal}')
else: ok(False, 'el modelo no dice cuánto puede variar cada eslabón')
k = min(3, len(C)); cr = float(torch.corrcoef(torch.stack([r[:, i] for i in range(k)])).fill_diagonal_(0).abs().max()); print(f'     sorteos sueltos: correlación máxima entre las masas de tres eslabones {cr:.2f}')
env.reset(); r2, c2 = lee(); ok(torch.equal(r, r2) and torch.equal(c, c2), 'empezar otro intento no cambia ni la masa ni los centros')
# ---- 2. retraso
B = [next(v for v in vars(a).values() if type(v).__name__ == 'DelayBuffer') for a in act]; a0 = torch.zeros(N, env.action_manager.total_action_dim, device=D)
def lags(n):
    s = []
    for _ in range(n): env.step(a0); s.append(torch.stack([b.current_lags.clone() for b in B]))
    return torch.stack(s)
env.reset(); x = lags(12); fijo = bool((x == x[0]).all()); vals = sorted(set(x.flatten().tolist())); ok(fijo, 'retraso: el de cada robot no cambia dentro del intento' if fijo else f'retraso: cambia dentro del intento; el primer robot, {x[:, 0, 0].tolist()}')
ok(vals == [3, 4, 5, 6], f'retraso: hay robots con {vals} pasos de 5 ms, {[int((x[0, 0] == v).sum()) for v in vals]} de cada'); env.reset(); y = lags(2); ok(y.min() >= 3 and not torch.equal(y[0], x[0]), 'retraso: cada intento sortea otro, y nunca es cero')
# ---- 3. motores mezclados
mz = [a for a in act if getattr(a, 'cual', None) is not None]
if not mz: ok(isinstance(PLAN['casos'][caso].get('xl330', 'm6'), str), 'motores: el caso no pide mezcla' if isinstance(PLAN['casos'][caso].get('xl330', 'm6'), str) else 'motores: el caso pide mezcla y no hay ningún robot mezclado')
for a in mz:
    from bam.model import load_model
    b = a._bam_model; P = [load_model(j).get_parameters() if j else None for j, _ in a.cfg.mezcla]; n = [int((a.cual == i).sum()) for i in range(len(P))]; ok(all(abs(k - p * N) <= 1 for k, (_, p) in zip(n, a.cfg.mezcla)), f'motores: {n} robots de cada modelo, de {N}')
    base = load_model(a.cfg._resolved_json_path).get_parameters(); P = [p or base for p in P]; J = len(a._target_names); g = torch.Generator().manual_seed(3); al = lambda e: (torch.rand(N, J, generator=g) * 2 - 1).to(D) * e; from mjlab.actuator.actuator import ActuatorCmd
    casos = [ActuatorCmd(position_target=al(.8), velocity_target=al(0), effort_target=al(0), pos=al(.8), vel=al(9.)) for _ in range(6)]
    def da(q): a._prev_motor_torque.zero_(); t = a.compute(q).clone(); return t, L(a._mjwarp_model.dof_frictionloss)[:, a._dof_ids.cpu()]
    mezcla = [da(q) for q in casos]; guarda = {k: getattr(b, k).value for k in ('kt', 'R', 'friction_base', 'load_friction_motor')}; extra = (a.friccion_base, a.tope); puro = []
    for p in P:                                                                  # el mismo servo, con los parámetros sueltos como los usa BAM y el recorte que pondría MuJoCo
        for k in guarda: getattr(b, k).value = p[k].value
        a.friccion_base = a.tope = None; lim = max(a.cfg.vin_range) * p['kt'].value / p['R'].value; puro.append([(t.clamp(-lim, lim), f) for t, f in map(da, casos)])
    for k, v in guarda.items(): getattr(b, k).value = v
    a.friccion_base, a.tope = extra; e = [max(float((mezcla[c][k].cpu() - puro[i][c][k].cpu())[(a.cual == i).cpu()].abs().max()) for c in range(6) for i in range(len(P))) for k in (0, 1)]; dif = max(float((puro[0][c][0] - puro[1][c][0]).abs().max()) for c in range(6))
    ok(max(e) < 1e-6, f'motores: cada robot da el par y el rozamiento de su modelo (peor diferencia {e[0]:.1e} y {e[1]:.1e} N·m)'); ok(dif > .05, f'control: en los mismos movimientos los dos modelos se separan hasta {dif:.2f} N·m')
print('TODO BIEN' if bien else 'HAY FALLOS'); sys.exit(0 if bien else 1)
