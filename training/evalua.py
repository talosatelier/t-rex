#!/usr/bin/env python3
"""Mide una política en un caso: caídas, velocidad, pares, saturación, calentamiento y paso. Sin reinicios: cada robot es un arranque.

  python evalua.py montado_5V politicas/D.pt --velocidades 0,.05,.1,.15,.2 --por 32 [--empujon 0.3] [--suelo 3] [--limite 0.2]
Salida: $SALIDA/evaluaciones/<nombre>.json y .npz (trayectorias para el vídeo).
"""
import argparse, json, math, os, sys
a = argparse.ArgumentParser(); a.add_argument('caso'); a.add_argument('politica'); a.add_argument('--nombre'); a.add_argument('--velocidades', default='0,.05,.1,.15,.2')
a.add_argument('--por', type=int, default=32, help='arranques por velocidad'); a.add_argument('--segundos', type=float, default=20.0); a.add_argument('--semilla', type=int, default=7)
a.add_argument('--empujon', type=float, default=0.0, help='± m/s de golpe cada 3-6 s, en x e y'); a.add_argument('--suelo', type=float, default=0.0, help='± mm de relieve'); a.add_argument('--malla', choices=('fina', 'gruesa'), default='fina', help='suelo por debajo de los baches: fina, tanto como alto tienen (lo de siempre; la suela la atraviesa); gruesa, 50 mm, la de entrenar')
a.add_argument('--limite', type=float, help='A de entrada, en vez del del caso (0 = sin límite)'); a.add_argument('--vin', type=float); a.add_argument('--xl330', default='m6', help='motor de todos los robots: m6 (BAM) o un json de modelos/. Medir nunca mezcla motores')
a.add_argument('--otro-robot', action='store_true', help='la política se entrenó con otro robot, y es a propósito'); a.add_argument('--giro', type=float, default=0.0); a.add_argument('--kp', type=float, default=200.0, help='ganancia P del servo (Pollen, 200; de fábrica, 400)'); a = a.parse_args(); sys.argv = sys.argv[:1]
import numpy as np, torch
from mjlab.envs import ManagerBasedRlEnv
import mjlab.tasks                                                             # noqa: F401
import mjlab.terrains as TG
from mjlab.terrains.terrain_generator import TerrainGeneratorCfg
import robot_a_mjcf as G
from tarea import GROSOR_MALLA, mayor_llegada, topes, SALIDA, CASOS, RECETA, datos, hace_cfg, robot, motores
import origen as O
D = os.environ.get('APARATO', 'cuda:0')          # APARATO=cpu para medir sin gráfica


def politica(ruta):
    if ruta.endswith('.onnx'):
        import onnx, onnxruntime as ort
        m = onnx.load(ruta)
        for v in (*m.graph.input, *m.graph.output): v.type.tensor_type.shape.dim[0].dim_param = 'N'
        s = ort.InferenceSession(m.SerializeToString(), providers=['CPUExecutionProvider']); n = s.get_inputs()[0].name
        return lambda o: torch.as_tensor(s.run(None, {n: o.cpu().numpy().astype(np.float32)})[0], device=D)
    e = torch.load(ruta, map_location=D, weights_only=False)['actor_state_dict']
    W = sorted({int(k.split('.')[1]) for k in e if k.startswith('mlp.')}); med, des = e['obs_normalizer._mean'], e['obs_normalizer._std']
    def f(o):
        x = (o - med) / (des + 1e-2)
        for i in W: x = torch.nn.functional.linear(x, e[f'mlp.{i}.weight'], e[f'mlp.{i}.bias']); x = torch.nn.functional.elu(x) if i != W[-1] else x
        return x
    return f


H = datos(a.caso)[0]['huella_robot']; suya = O.exige_politica(a.politica, H, a.otro_robot)
vel = [float(x) for x in a.velocidades.split(',')]; N = len(vel) * a.por
lim = 'caso' if a.limite is None else (a.limite or None)
cfg = hace_cfg(a.caso, N, vin=a.vin, limite=lim, dispersion=0.0, xl330=a.xl330, kp=a.kp); cfg.seed = a.semilla; cfg.episode_length_s = 1e6
for k in list(cfg.terminations):
    if k != 'time_out': del cfg.terminations[k]
cfg.curriculum = {}
cfg.events['reset_robot_joints'].params['position_range'] = (-0.05, 0.05)       # cada arranque, distinto
if a.empujon:
    cfg.events['push_robot'].params['velocity_range'] = {'x': (-a.empujon, a.empujon), 'y': (-a.empujon, a.empujon)}
else: cfg.events.pop('push_robot')
t = cfg.commands['twist']; t.resampling_time_range = (1e8, 1e8); t.rel_standing_envs = t.rel_heading_envs = t.rel_forward_envs = t.rel_turn_in_place_envs = 0.0; t.heading_command = False; t.ranges.heading = None
for k in ('head_pose', 'body_pose'): cfg.commands[k].ranges = tuple((0.0, 0.0) for _ in cfg.commands[k].ranges); cfg.commands[k].resampling_time_range = (1e8, 1e8)
if a.suelo:
    h = a.suelo / 1000
    cfg.scene.terrain.terrain_type = 'generator'
    cfg.scene.terrain.terrain_generator = TerrainGeneratorCfg(size=(14.0, 14.0), border_width=1.0, num_rows=2, num_cols=2, add_lights=False, curriculum=False, sub_terrains={
        'relieve': TG.HfRandomUniformTerrainCfg(proportion=1.0, noise_range=(0.0, 2 * h), noise_step=0.0005, vertical_scale=0.0005, horizontal_scale=0.05, border_width=0.25, **(dict(base_thickness_ratio=GROSOR_MALLA / (2 * h)) if a.malla == 'gruesa' else {}))})
    cfg.sim.njmax, cfg.sim.nconmax = 400, 80
env = ManagerBasedRlEnv(cfg=cfg, device=D); rob = env.scene['robot']; act = rob.actuators; J = list(rob.joint_names); nj = len(J)
_, _, z0 = robot(a.caso, motores(a.caso)); pol = politica(a.politica)
idj = [torch.as_tensor(x._target_ids_list, device=D) for x in act]; orden = torch.tensor([vel[i // a.por] for i in range(N)], device=D)
fz, sc = env.scene['feet_ground_contact'], env.scene['self_collision']
roza = [i for i, n in enumerate(rob.site_names) if n.startswith('roza_')]; pies = [rob.site_names.index(n) for n in ('left_foot', 'right_foot')]
masa = float(env.sim.mj_model.body_mass.sum())
REG = {k: [] for k in ('ang', 'motor', 'neto', 'corr', 'tens', 'ient', 'dq', 'cont', 'fz', 'pisada', 'llega')}; base = act[0]


def junta(clave):
    s = torch.zeros(N, nj, device=D)
    for x, i in zip(act, idj): s[:, i] = x.traza[clave].float()
    return s


viejo = env.scene.update
def nuevo(dt):
    viejo(dt); nv = env.sim.mj_model.nv; dof = rob.indexing.joint_v_adr
    motor = rob.data.qfrc_actuator; fr = base._dof_friction_force(nv)[:, dof]
    vis = base._as_tensor(env.sim.data.qfrc_passive)[:, dof]
    REG['ang'].append(rob.data.joint_pos.float().cpu()); REG['motor'].append(motor.half().cpu()); REG['neto'].append((motor + fr + vis).half().cpu()); REG['corr'].append(junta('toca_corriente').bool().cpu())
    REG['tens'].append(junta('toca_tension').bool().cpu()); REG['ient'].append(junta('i_entrada').half().cpu()); REG['dq'].append(rob.data.joint_vel.half().cpu())
    f = fz.data.force; f = f.norm(dim=-1) if f.dim() == 3 else f
    REG['pisada'].append(fz.toca[(fz.k - 1) % fz.cfg.cada].half().cpu()); REG['llega'].append(fz.velocidad_contactos().half().cpu()); REG['cont'].append((f > 0.02 * masa * 9.81).cpu()); REG['fz'].append(f.half().cpu())
env.scene.update = nuevo

obs, _ = env.reset(); tw = env.command_manager.get_term('twist')
def manda():
    tw.vel_command_b[:] = 0; tw.vel_command_b[:, 0] = orden; tw.vel_command_b[:, 2] = a.giro; tw.is_standing_env[:] = False
manda(); obs = env.observation_manager.compute(); org = env.scene.env_origins[:, 2]
pasos = int(a.segundos / env.step_dt); R5 = {k: [] for k in ('vx', 'vy', 'wz', 'incl', 'alto', 'roza', 'zpie', 'vpie', 'choque', 'q', 'acc', 'qpos', 'xy', 'recorta')}; AP = env.action_manager.get_term('joint_pos')


def recortada():      # qué órdenes ha cortado el tope, en el orden de J
    s = torch.zeros(N, nj, device=D); s[:, AP.target_ids] = ((AP.raw_action * AP.scale + AP.offset - AP._processed_actions).abs() > 1e-5).float(); return s


muerto = torch.full((N,), float('inf'), device=D); causa = np.array([''] * N, dtype=object)
with torch.inference_mode():
    for i in range(pasos):
        o = obs['actor'] if isinstance(obs, dict) else obs; ac = pol(o); obs = env.step(ac)[0]; d = rob.data
        g = d.projected_gravity_b; inc = torch.rad2deg(torch.acos((-g[:, 2]).clamp(-1, 1))); z = d.root_link_pos_w[:, 2] - org
        rz = (d.site_pos_w[:, roza, 2] - org[:, None]).min(1).values if roza else torch.ones(N, device=D)
        for c, m in (('vuelca', inc > RECETA['inclina_max']), ('se hunde', z < RECETA['altura_min'] * z0), ('roza', rz < 0), ('nan', ~torch.isfinite(z))):
            n = m & torch.isinf(muerto); muerto[n] = i * env.step_dt; causa[n.cpu().numpy()] = c
        for k, v in dict(recorta=recortada(), vx=d.root_link_lin_vel_b[:, 0], vy=d.root_link_lin_vel_b[:, 1], wz=d.root_link_ang_vel_b[:, 2], incl=inc, alto=z, roza=rz, zpie=d.site_pos_w[:, pies, 2] - org[:, None],
                         vpie=d.site_lin_vel_w[:, pies, :2].norm(dim=-1), choque=sc.data.found.sum(-1) > 0, q=d.joint_pos, acc=ac, xy=d.root_link_pos_w[:, :2],
                         qpos=torch.cat([d.root_link_pos_w - env.scene.env_origins, d.root_link_quat_w, d.joint_pos], 1)).items(): R5[k].append(v.float().cpu())
S = {k: torch.stack(v).numpy() for k, v in REG.items()}; R5 = {k: torch.stack(v).numpy() for k, v in R5.items()}; muerto = muerto.cpu().numpy()
dt, dtp = env.physics_dt, env.step_dt; T5, TS = np.arange(pasos) * dtp, np.arange(S['motor'].shape[0]) * dt; W = 2.0; PISA = mayor_llegada(S['pisada'].astype(np.float32), S['llega'].astype(np.float32), round(.08 / dt))      # velocidad vertical, en cada pisada, del punto de la suela que más deprisa llega en los 80 ms siguientes al primer toque
SIGNO = {v[0]: v[1] for v in G.JUNTA.values()}; TOPES = topes(a.caso); pasado = lambda q, j: np.degrees(np.maximum(TOPES[J[j]][0][0] - q, q - TOPES[J[j]][0][1])); base_n = lambda n: n.replace('left_', '').replace('right_', ''); tipos = list(dict.fromkeys(base_n(j) for j in J))


def pasos_de(c, vivo):
    """Pisadas de un robot (contacto a 200 Hz): periodo del ciclo (mismo pie), aire. Contactos o vuelos de menos de 40 ms se funden."""
    per, aire = [], []
    for p in (0, 1):
        x = c[:, p].copy(); k = int(.04 / dt); b = np.flatnonzero(np.diff(x.astype(int))) + 1; e = np.r_[0, b, len(x)]
        for u, v in zip(e[:-1], e[1:]):
            if v - u < k and u > 0 and v < len(x): x[u:v] = x[u - 1]
        s = np.flatnonzero(~x[:-1] & x[1:]); l = np.flatnonzero(x[:-1] & ~x[1:])
        per += list(np.diff(s) * dt); aire += [(s[s > q][0] - q) * dt for q in l if (s > q).any()]
    return per, aire


def bloque(sel):
    """sel: robots de una o varias órdenes. Solo cuenta desde los 2 s hasta que cae."""
    m5 = (T5[:, None] >= W) & (T5[:, None] < muerto[None, sel] - .3); ms = (TS[:, None] >= W) & (TS[:, None] < muerto[None, sel] - .3)
    o = dict(arranques=int(len(sel)), caen=int(np.isfinite(muerto[sel]).sum()), caidas_pct=round(100 * float(np.isfinite(muerto[sel]).mean()), 1),
             causas={c: int((causa[sel] == c).sum()) for c in set(causa[sel]) if c}, tiempo_hasta_caer_s_mediana=round(float(np.median(muerto[sel][np.isfinite(muerto[sel])])), 2) if np.isfinite(muerto[sel]).any() else None)
    o['por_robot'] = [dict(cae=bool(np.isfinite(muerto[s])), **({} if m5[:, k].sum() < 50 else dict(vx=round(float(R5['vx'][:, s][m5[:, k]].mean()), 4), vy=round(float(R5['vy'][:, s][m5[:, k]].mean()), 4), giro=round(float(R5['wz'][:, s][m5[:, k]].mean()), 4),
        altura_pct_p5=round(100 * float(np.percentile(R5['alto'][:, s][m5[:, k]], 5)) / z0, 1), inclinacion_p95=round(float(np.percentile(R5['incl'][:, s][m5[:, k]], 95)), 2)))) for k, s in enumerate(sel)]
    if m5.sum() < 100: return o
    P = lambda x, *q: [round(float(v), 4) for v in np.percentile(x, q)] if len(x) else [None] * len(q)
    v = [R5['vx'][:, s][m5[:, k]].mean() for k, s in enumerate(sel) if m5[:, k].sum() > 50]; med = float(orden.cpu().numpy()[sel].mean())
    if not v: return o
    o.update(orden_m_s=round(float(med), 3), vx_m_s=round(float(np.mean(v)), 4), vx_p10_p90=P(v, 10, 90), cumple_pct=round(100 * float(np.mean(v)) / med, 1) if med > 0 else None,
             vy_m_s=round(float(R5['vy'][:, sel][m5].mean()), 4), giro_rad_s=round(float(R5['wz'][:, sel][m5].mean()), 3), inclinacion_deg_p50_p95=P(R5['incl'][:, sel][m5], 50, 95),
             altura_pct_de_pie=round(100 * float(R5['alto'][:, sel][m5].mean()) / z0, 1), altura_pct_p5=round(100 * float(np.percentile(R5['alto'][:, sel][m5], 5)) / z0, 1), altura_tronco_mm=round(float(R5['alto'][:, sel][m5].mean() * 1000), 1), punto_mas_bajo_cola_barbilla_mm=round(float(R5['roza'][:, sel][m5].min() * 1000), 1) if roza else None,
             choque_pata_pata_pct=round(100 * float(R5['choque'][:, sel][m5].mean()), 2), cambio_de_orden_rms_rad=round(float(np.sqrt((np.diff(R5['acc'][:, sel], axis=0)[m5[1:]] ** 2).mean())), 3))
    per, aire, doble, vuelo, alto, resb = [], [], [], [], [], []
    for k, s in enumerate(sel):
        x = S['cont'][ms[:, k]][:, s]
        if len(x) < 400: continue
        p, w = pasos_de(x, None); per += p; aire += w; doble.append((x[:, 0] & x[:, 1]).mean()); vuelo.append((~x[:, 0] & ~x[:, 1]).mean())
        c5 = S['cont'][3::4][:pasos][:, s][m5[:, k]]; z, vp = R5['zpie'][:, s][m5[:, k]], R5['vpie'][:, s][m5[:, k]]
        for q in (0, 1):
            e = np.r_[0, np.flatnonzero(np.diff(c5[:, q].astype(int))) + 1, len(c5)]
            alto += [z[u:w_, q].max() for u, w_ in zip(e[:-1], e[1:]) if not c5[u, q] and w_ - u >= 2]; resb += list(vp[c5[:, q], q])
    if per:
        T = float(np.median(per)); o['paso'] = dict(periodo_ciclo_s=round(T, 3), aire_s=round(float(np.median(aire)), 3) if aire else None, zancada_mm=round(1000 * T * float(np.mean(v)), 1), paso_mm=round(500 * T * float(np.mean(v)), 1),
            doble_apoyo_pct=round(100 * float(np.mean(doble)), 1), sin_apoyo_pct=round(100 * float(np.mean(vuelo)), 1), alza_pie_mm_p10_p50=[round(1000 * x, 1) for x in P(alto, 10, 50)] if alto else [None, None],
            pisadas_por_segundo=round(len(per) / max(1e-9, ms.sum() * dt), 2), resbalon_en_apoyo_m_s_p50_p95=P(resb, 50, 95) if resb else None)
    fz_ = S['fz'][:, sel].astype(np.float32)[ms]; c_ = S['cont'][:, sel][ms]      # si algo que no son las suelas sostuviera al robot, esto bajaría de 100
    o['fuerza_en_las_suelas_pct_del_peso'] = round(100 * float(fz_.sum(-1).mean()) / (masa * 9.81), 1); o['en_el_suelo_pct_izq_der'] = [round(100 * float(x), 1) for x in c_.mean(0)]
    x, y = (1000 * v[:, sel][ms] for v in (PISA, S['pisada'].astype(np.float32))); y = y[x > 0]; x = x[x > 0]
    o['pisada_mm_s'] = dict(pisadas=int(len(x)), mediana=round(float(np.median(x)), 0), p95=round(float(np.percentile(x, 95)), 0), pasa_215_pct=round(100 * float((x > 215).mean()), 1), primer_toque_mediana=round(float(np.median(y)), 0), palmada_pct=round(100 * float(((y <= 215) & (x > 215)).mean()), 1)) if len(x) >= 20 else dict(pisadas=int(len(x)))      # palmada: primer toque a menos de 215 y otro punto a más
    o['vaiven_cabeza_deg'] = {}      # de cada arranque, del percentil 5 al 95: [mediana, peor]
    for j in ('neck_pitch', 'head_pitch', 'head_yaw', 'head_roll'):
        x = R5['q'][:, sel][:, :, J.index(j)]; V = [float(np.degrees(np.subtract(*np.percentile(x[m5[:, k], k], (95, 5))))) for k in range(len(sel)) if m5[:, k].sum() >= 50]
        if V: o['vaiven_cabeza_deg'][j] = [round(float(np.median(V)), 1), round(max(V), 1)]
    o['juntas'] = {}
    for t_ in tipos:
        js = [i for i, n in enumerate(J) if base_n(n) == t_]; X = {k: np.concatenate([S[k][:, sel][:, :, j][ms] for j in js]).astype(np.float32) for k in ('motor', 'neto', 'corr', 'tens', 'ient', 'dq')}
        am, an = np.abs(X['motor']), np.abs(X['neto']); q = np.degrees(np.concatenate([R5['q'][:, sel][:, :, j][m5] * (1 if J[j].startswith('left') or len(js) == 1 else -1) for j in js]))
        rms = [float(np.sqrt((S['motor'][ms[:, k]][:, s, j].astype(np.float32) ** 2).mean())) for j in js for k, s in enumerate(sel) if ms[:, k].sum() > 400]
        porr = [round(max(float(np.sqrt((S['motor'][ms[:, k]][:, s, j].astype(np.float32) ** 2).mean())) for j in js), 4) for k, s in enumerate(sel) if ms[:, k].sum() > 400]
        def empuja(j, aprieta=True):      # % del tiempo a menos de 0,5° de su tope; con `aprieta`, solo si el motor empuja hacia él
            lo, hi = TOPES[J[j]][0]; q_, t__ = R5['q'][:, sel][:, :, j][m5], S['motor'][3::4][:pasos][:, sel][:, :, j][m5]
            return 100 * float((((q_ > hi - .009) & ((t__ > .05) | (not aprieta))) | ((q_ < lo + .009) & ((t__ < -.05) | (not aprieta)))).mean())
        def golpes(j):      # llegadas a la pared por minuto y robot, mirando cada 5 ms, y a qué velocidad (rad/s)
            x, v = S['ang'][:, sel][:, :, j], np.abs(S['dq'][:, sel][:, :, j]); p = (x > TOPES[J[j]][1][1] - .002) | (x < TOPES[J[j]][1][0] + .002); g_ = p[1:] & ~p[:-1] & ms[1:]
            return round(60 * float(g_.sum()) / max(1e-9, float(ms.sum()) * dt), 2), round(float(np.percentile(v[1:][g_], 95)), 2) if g_.any() else 0.0
        ANG = {J[j]: [round(float(x), 1) for x in np.percentile(np.degrees(S['ang'][:, sel][:, :, j][ms]) * SIGNO[J[j]], (0, 1, 99, 100))] for j in js}; GP = [golpes(j) for j in js]
        o['juntas'][t_] = dict(golpes_pared_min=max(x[0] for x in GP), golpe_rad_s_p95=max(x[1] for x in GP), angulo_min_p1_p99_max=ANG, empuja_tope_pct=round(max(empuja(j) for j in js), 1), pegada_tope_pct=round(max(empuja(j, False) for j in js), 1), pasa_tope_deg_p99_max=[round(float(x), 2) for x in np.percentile(np.concatenate([pasado(R5['q'][:, sel][:, :, j][m5], j) for j in js]), (99, 100))], pared_pct=round(max(100 * float(((R5['q'][:, sel][:, :, j][m5] > TOPES[J[j]][1][1] - .004) | (R5['q'][:, sel][:, :, j][m5] < TOPES[J[j]][1][0] + .004)).mean()) for j in js), 2), recorta_pct=round(100 * max(float(R5['recorta'][:, sel][:, :, j][m5].mean()) for j in js), 1), motor_rms_por_robot=porr, neto_p50_p95_max=P(an, 50, 95, 100), motor_p50_p95_max=P(am, 50, 95, 100), toca_limite_pct=round(100 * float(((X['corr'] + X['tens']) > 0).mean()), 2), toca_corriente_pct=round(100 * float(X['corr'].mean()), 2),
            toca_tension_pct=round(100 * float(X['tens'].mean()), 2), motor_rms=round(float(np.mean(rms)), 4) if rms else None, motor_rms_peor=round(float(np.max(rms)), 4) if rms else None, i_entrada_p95_max=P(np.abs(X['ient']), 95, 100), vel_p95_rad_s=P(np.abs(X['dq']), 95)[0], recorrido_deg_p1_p99=[round(float(x), 1) for x in np.percentile(q, (1, 99))])
    tot = np.clip(S['ient'][:, sel].astype(np.float32), 0, None).sum(-1)[ms]; o['corriente_total_media_A'] = round(float(tot.mean()), 2); o['corriente_total_p95_max_A'] = P(tot, 95, 100)     # 14 servos, sin mandíbula ni placa
    return o


idx = np.arange(N); sal = dict(caso=a.caso, que=CASOS[a.caso]['que'], politica=os.path.basename(a.politica), robot=CASOS[a.caso]['robot'], huella_robot=H, politica_sha=O.sha(a.politica), politica_robot=suya and (suya.get('huella_robot') or suya.get('robot')), masa_modelo_g=round(masa * 1000, 1), segundos=a.segundos, empujon_m_s=a.empujon, relieve_mm=a.suelo, malla=a.malla if a.suelo else None, malla_mm=sorted({round(1000 * float(x), 2) for x in env.sim.mj_model.hfield_size[:, 3]}),
    limite_A=CASOS[a.caso]['L_A'] if lim == 'caso' else lim, vin_V=a.vin or CASOS[a.caso]['V'], xl330='BAM m6' if a.xl330 == 'm6' else a.xl330, kp=a.kp, giro_pedido=a.giro, por_orden={f'{v:.2f}': bloque(idx[i * a.por:(i + 1) * a.por]) for i, v in enumerate(vel)})
mov = np.concatenate([idx[i * a.por:(i + 1) * a.por] for i, v in enumerate(vel) if v > 0]) if any(v > 0 for v in vel) else idx
sal['en_marcha'] = bloque(mov); sal['todo_caidas_pct'] = round(100 * float(np.isfinite(muerto).mean()), 2); sal['todo_arranques'] = N
n = a.nombre or f'{a.caso}'; os.makedirs(f'{SALIDA}/evaluaciones', exist_ok=True); json.dump(sal, open(f'{SALIDA}/evaluaciones/{n}.json', 'w'), indent=1, ensure_ascii=False, default=float)
el = np.concatenate([idx[i * a.por:i * a.por + 3] for i in range(len(vel))])
np.savez_compressed(f'{SALIDA}/evaluaciones/{n}.npz', juntas=J, qpos=R5['qpos'][:, el], cont=S['cont'][3::4][:pasos][:, el], orden=orden.cpu().numpy()[el], muerto=muerto[el], dt=dtp, motor=S['motor'][:, el], corr=S['corr'][:, el] | S['tens'][:, el])
for v, b in sal['por_orden'].items():
    j = b.get('juntas', {}); print(f"[eval] {n} orden {v}: caen {b['caen']}/{b['arranques']} vx {b.get('vx_m_s')} ({b.get('cumple_pct')} %) paso {b.get('paso', {}).get('periodo_ciclo_s')} s alza {b.get('paso', {}).get('alza_pie_mm_p10_p50')} pisa a {b.get('pisada_mm_s', {}).get('mediana')} mm/s (p95 {b.get('pisada_mm_s', {}).get('p95')}; {b.get('pisada_mm_s', {}).get('pasa_215_pct')} % por encima de 215; primer toque {b.get('pisada_mm_s', {}).get('primer_toque_mediana')})",
        ' '.join(f"{k}:{x['neto_p50_p95_max'][1]:.2f}/{x['toca_limite_pct']:.0f}%" for k, x in j.items() if 'neck' not in k and 'head' not in k))
