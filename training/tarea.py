"""Tarea de andar: la receta de microduck_rl (Pollen Robotics, Apache-2.0) con los cambios de RECETA (abajo).

El robot no está aquí: sale de robots/<fichero>.json a través de robot_a_mjcf.py. Los casos (robot, tensión y límite de corriente) están en plan.json.
"""
from __future__ import annotations
import json, math, os
from copy import deepcopy
from dataclasses import dataclass, fields, replace
import mujoco, numpy as np, torch
from mjlab.entity import EntityArticulationInfoCfg, EntityCfg
from mjlab.managers import CurriculumTermCfg, RewardTermCfg, TerminationTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg
from mjlab.utils.spec_config import CollisionCfg
from mjlab_microduck.tasks.microduck_velocity_env_cfg import MicroduckRlCfg, make_microduck_velocity_env_cfg
from mjlab.terrains import BoxFlatTerrainCfg, HfRandomUniformTerrainCfg
from mjlab.terrains.terrain_generator import TerrainGeneratorCfg
from mjlab.envs.mdp.actions import JointPositionAction, JointPositionActionCfg
from mjlab.envs.mdp.curriculums import reward_curriculum
from mjlab.managers.metrics_manager import MetricsTermCfg
from mjlab.sensor import ContactSensor, ContactSensorCfg
import robot_a_mjcf as G
from azar import RETRASO, varia_masas
from motor import MotorConLimiteCfg

AQUI = os.path.dirname(os.path.abspath(__file__))
SALIDA = os.environ.get('SALIDA', f'{AQUI}/salida')                            # políticas, medidas, registros y modelos generados
PLAN = json.load(open(os.environ.get('PLAN', f'{AQUI}/plan.json')))
CASOS = PLAN['casos']                                                          # {nombre: robot (fichero de robots/), V, L_A (por junta, sin left_/right_, o por modelo de motor), xl330 (motor o mezcla), que}
RECETA = dict(version=3, cabeza=-3.0, std_vel2=0.04, un_pie=1.5, vx=(-0.10, 0.30), vy=(-0.10, 0.10), wz=(-0.6, 0.6), std_balanceo=0.15, par2=-0.3, altura_min=0.75, inclina_max=45.0)


def datos(caso):
    """Lo que robot_a_mjcf.py sacó del fichero del robot: postura, altura, motor de cada junta y con quién choca cada suela."""
    n = os.path.splitext(CASOS[caso]['robot'])[0]; return json.load(open(f'{SALIDA}/modelos/{n}.json')), f'{SALIDA}/modelos/{n}.xml'


def limites(caso, motor_de):
    """{junta: A de entrada} del caso. «L_A» va por junta ("knee": 0.9, las dos rodillas) o por modelo de motor ("xl330": 1.75). Si a alguna junta no le toca nada, o las hay de las dos clases, para."""
    L = CASOS[caso]['L_A']; J = {j: j.removeprefix('left_').removeprefix('right_') for j in motor_de}; sobra = set(L) - set(J.values()) - {'xl330', 'xc330'}
    if sobra: raise ValueError(f'{caso}: «L_A» nombra juntas que el robot no tiene: {sorted(sobra)}')
    por = J if set(L) & set(J.values()) else motor_de; falta = sorted(j for j in motor_de if por[j] not in L)
    if falta or (por is J and set(L) - set(J.values())): raise ValueError(f'{caso}: «L_A» sin límite para {falta}' if falta else f'{caso}: «L_A» mezcla juntas y modelos de motor')
    return {j: float(L[por[j]]) for j in motor_de}


def motores(caso, vin=None, limite='caso', dispersion=None, xl330='caso', kp=200.0):
    """vin: tensión nominal; dispersion: ± en el arranque de cada robot; limite: A de entrada para todos (None, sin límite).
    xl330: 'caso', lo que diga plan.json; 'm6', el de BAM; el nombre de un json de modelos/; o una mezcla {motor: parte de los robots} con 'm6' dentro."""
    c = CASOS[caso]; V = vin or c['V']; D = c.get('dispersion_V', 0.03) if dispersion is None else dispersion; M = datos(caso)[0]['motores']; modelos = sorted(set(M.values())); L = limites(caso, M); x = c.get('xl330', 'm6') if xl330 == 'caso' else xl330 or 'm6'
    comun = dict(kp_fw=kp, vin_range=(V * (1 - D), V * (1 + D) + 1e-6), vin_drop_gain_range=(0.0, 0.2) if D else (0.1, 0.1 + 1e-6), vin_min=V - 1.0, **RETRASO)
    fich = lambda n: None if n == 'm6' else f'{AQUI}/modelos/{n}.json'; bam = lambda n: dict(json_path=fich(n)) if fich(n) else dict(motor_name='xl330', model='m6')
    if isinstance(x, dict) and ('m6' not in x or abs(sum(x.values()) - 1) > 1e-9): raise ValueError(f'mezcla de motores {x}: tiene que llevar m6 y sumar 1')
    de = {'xl330': dict(**bam('m6'), mezcla=tuple((fich(n), p) for n, p in x.items())) if isinstance(x, dict) else bam(x), 'xc330': dict(json_path=f'{AQUI}/modelos/xc330_curva.json')}
    return tuple(MotorConLimiteCfg(target_names_expr=tuple(f'^{j}$' for j, y in M.items() if y == m), i_entrada_A={j: L[j] for j, y in M.items() if y == m} if limite == 'caso' else limite, **de[m], **comun) for m in modelos)


def robot(caso, act):
    R, ruta = datos(caso); z = R['z_tronco']; ch = R['suelas_choque']; art = EntityArticulationInfoCfg(actuators=act, soft_joint_pos_limit_factor=0.9)
    # disable_other_geoms=False: por defecto mjlab apaga todo choque que no se nombre aquí, y muslo, tibia y pie quedaban en 0/0. Lo vigila prueba_choques.py
    col = CollisionCfg(disable_other_geoms=False, geom_names_expr=(r'(left|right)_foot_collision',), condim=3, priority=1, friction={r'(left|right)_foot_collision': (1.0,)}, contype={k: v[0] for k, v in ch.items()}, conaffinity={k: v[1] for k, v in ch.items()})
    return EntityCfg(spec_fn=lambda: con_paredes(ruta, topes(caso)), init_state=EntityCfg.InitialStateCfg(pos=(0, 0, 0), joint_pos=R['postura'], joint_vel={'.*': 0.0}), collisions=(col,), articulation=art), (z + .002, z + .010), z


def par_al_cuadrado(env, asset_cfg=SceneEntityCfg('robot')):
    return torch.sum(torch.square(env.scene[asset_cfg.name].data.qfrc_actuator), dim=1)


def cabeza_movida(env, asset_cfg):
    """Σ q² de cuello y cabeza. Sin este castigo B andaba moviendo la cabeza ±50° de lado a lado como contrapeso (iteración 800)."""
    a = env.scene[asset_cfg.name]; return torch.sum(torch.square((a.data.joint_pos - a.data.default_joint_pos)[:, asset_cfg.joint_ids]), dim=1)


def un_pie(env, sensor_name, tope=0.35):
    """1 cuando se ha pedido moverse y hay un pie en el suelo y el otro en el aire desde hace menos de `tope` s. Sin ella, B se quedó de pie
    (300 iteraciones con los pies quietos): el premio al tiempo en el aire de Pollen solo cuenta desde 125 ms y explorando no se llega."""
    t = env.scene[sensor_name].data.current_air_time; c = env.command_manager.get_command('twist')
    return (((t > 0).sum(1) == 1) & (t.max(1).values < tope) & (c.norm(dim=1) > 0.01)).float()


def topes(caso):
    """{junta: (tope, pared)} en radianes, con el signo del MJCF. Tope: el del fichero del robot. Pared: donde chocan las piezas («tope_medido_grados»), y como mucho 2° tras el tope: en el tobillo mandan antes la clavija y el cable, que la malla no ve."""
    s = {}
    for j in json.load(open(f"{AQUI}/robots/{CASOS[caso]['robot']}"))['juntas']:
        n, sg = G.JUNTA[j['nombre']][:2]; v = [tuple(math.radians(x) for x in j.get(k) or j['tope_grados']) for k in ('tope_grados', 'tope_medido_grados')]; v[1] = (max(v[1][0], v[0][0] - math.radians(2)), min(v[1][1], v[0][1] + math.radians(2))); s[n] = tuple(x if sg > 0 else (-x[1], -x[0]) for x in v)
    return s


class AccionConTope(JointPositionAction):
    """Lo que hará el programa del robot cada 20 ms: lee ángulo y velocidad, calcula dónde estará la junta en `adelanta` s y recorta la orden. Lejos del tope la deja pasarse hasta `pasa`
    (de ahí saca la fuerza el servo); en los últimos `suelta` antes del tope ese permiso baja a cero. `pasa_junta` cambia el permiso de una junta: en el giro de cadera, 10° (con 0° se caía más en ±3 mm, 8 de 48 frente a 5; sin freno, 4 y con golpes). La lectura llega un paso (20 ms) tarde.
    Sin adelantarse, una junta lanzada pasaba del tope 7-11° (cuenta de la ventana de apoyo, 24-12)."""
    def __init__(self, cfg, env):
        super().__init__(cfg, env); r = torch.tensor([cfg.rango[n] for n in self._target_names], device=self.device); self.lo, self.hi = r[:, 0], r[:, 1]
        self.pasa = torch.tensor([next((v for k, v in cfg.pasa_junta if k in n), cfg.pasa) for n in self._target_names], device=self.device); self.leido = None; self.nuevo = torch.ones(self.num_envs, dtype=torch.bool, device=self.device)

    def reset(self, env_ids=None):
        super().reset(env_ids); self.nuevo[slice(None) if env_ids is None else env_ids] = True

    def process_actions(self, actions):
        super().process_actions(actions); c, d = self.cfg, self._entity.data; ya = d.joint_pos[:, self._target_ids] + d.encoder_bias[:, self._target_ids] + c.adelanta * d.joint_vel[:, self._target_ids]
        q = ya if self.leido is None else torch.where(self.nuevo[:, None], ya, self.leido); self.leido = ya.clone(); self.nuevo[:] = False
        self._processed_actions = torch.maximum(torch.minimum(self._processed_actions, self.hi + self.pasa * ((self.hi - q) / c.suelta).clamp(0, 1)), self.lo - self.pasa * ((q - self.lo) / c.suelta).clamp(0, 1))


@dataclass(kw_only=True)
class AccionConTopeCfg(JointPositionActionCfg):
    rango: dict
    pasa: float = math.radians(30)
    suelta: float = math.radians(5)
    adelanta: float = 0.06
    pasa_junta: tuple = (('hip_yaw', math.radians(10)),)

    def build(self, env): return AccionConTope(self, env)


def atrasa(cfg, its):
    """Atrasa `its` iteraciones las subidas del castigo por órdenes bruscas de la 500 en adelante: con menos castigo queda más ruido para descubrir el paso."""
    for x in cfg.curriculum['action_rate_weight'].params['weight_stages']:
        if x['step'] >= 500 * 24: x['step'] += its * 24


def todo_tarde(cfg, its):
    """Atrasa `its` iteraciones todas las subidas de la 500 en adelante (órdenes bruscas, cabeza, par y robots parados): primero que el andar madure."""
    for n, k in (('action_rate_weight', 'weight_stages'), ('cabeza_peso', 'weight_stages'), ('par2_peso', 'weight_stages'), ('head_pose_bias_weight', 'weight_stages'), ('standing_envs', 'standing_stages')):
        for x in cfg.curriculum[n].params[k]:
            if x['step'] >= 500 * 24: x['step'] += its * 24


def ayuda_paso(cfg, its):
    """Hasta `its`, el doble de premio por apoyar un solo pie y un quinto del castigo por rondar el tope; 300 iteraciones después, los de siempre. Quita el valle entre quedarse quieto y andar."""
    if not its: return
    for n, w in (('un_pie', (2 * RECETA['un_pie'], 1.5 * RECETA['un_pie'], RECETA['un_pie'])), ('dof_pos_limits', (-1.0, -3.0, -5.0))):
        assert cfg.rewards[n].weight == w[-1], n; cfg.rewards[n].weight = w[0]
        cfg.curriculum[f'{n}_peso'] = CurriculumTermCfg(func=cfg.curriculum['action_rate_weight'].func, params={'reward_name': n, 'weight_stages': [{'step': s * 24, 'weight': x} for s, x in zip((0, its, its + 300), w)]})


def castiga_cabeza(cfg, fases):
    """Castigo aparte a giro² + ladeo² de la cabeza. fases: [(iteración, peso)], desde la 0."""
    if not fases: return
    assert fases[0][0] == 0 and sorted(fases) == list(fases) and all(p > 0 for _, p in fases), fases
    cfg.rewards['cabeza_lado'] = RewardTermCfg(func=cabeza_movida, weight=-fases[0][1], params={'asset_cfg': SceneEntityCfg('robot', joint_names=('head_yaw', 'head_roll'))})
    cfg.curriculum['cabeza_lado_peso'] = CurriculumTermCfg(func=cfg.curriculum['action_rate_weight'].func, params={'reward_name': 'cabeza_lado', 'weight_stages': [{'step': i * 24, 'weight': -p} for i, p in fases]})


def fases_de(texto):
    """'0:0.04,1850:0.02' → [(0, 0.04), (1850, 0.02)]. Iteraciones absolutas, en orden y desde la 0."""
    f = [(int(i), float(x)) for i, x in (z.split(':') for z in texto.split(','))]
    if f[0][0] != 0 or [i for i, _ in f] != sorted({i for i, _ in f}): raise ValueError(f'fases {texto!r}: tienen que empezar en la 0 e ir en orden')
    return f


def ancho_velocidad(cfg, fases):
    """El premio de velocidad es exp(−error²/std²): con std² 0,04 ir a dos tercios de lo pedido casi no cuesta. Lo estrecha por fases. fases: [(iteración, std²)]."""
    if not fases: return
    if min(x for _, x in fases) <= 0 or any(b >= a for (_, a), (_, b) in zip(fases, fases[1:])): raise ValueError(f'std² tiene que ser positivo e ir bajando: {fases}')
    cfg.rewards['track_linear_velocity'].params['std'] = math.sqrt(fases[0][1])
    cfg.curriculum['vel_std'] = CurriculumTermCfg(func=reward_curriculum, params={'reward_name': 'track_linear_velocity', 'stages': [{'step': i * 24, 'params': {'std': math.sqrt(x)}} for i, x in fases]})


class VelocidadMedia:
    """El mismo premio de velocidad, pero con la media de los últimos `ventana` s (un ciclo de paso) en vez de la de cada instante. Andando, el cuerpo va y viene: con la de cada instante, a 0,10 m/s cobra más el que casi no anda (plan-b4/medidas/ancho.py).
    Al cambiar la orden, la ventana de ese robot se vacía: si no, lo andado con la orden de antes cuenta contra el que obedece ya la nueva. El cambio se lee en el contador de órdenes, que sube con cada sorteo.
    Con orden 0 mira el instante: con la media, bailar en el sitio cobraría entero. Orden 0 es no pedir nada, ni avanzar ni girar (lo mismo que mira un_pie). Pedir solo giro no lo es: para girar hay que dar pasos y el cuerpo se balancea igual que andando (plan-b4/medidas/giro.py)."""
    def __init__(self, cfg, env):
        self.v = torch.zeros(max(1, round(cfg.params['ventana'] / env.step_dt)), env.num_envs, 3, device=env.device); self.n = torch.zeros(env.num_envs, device=env.device); self.k = 0; self.c = torch.zeros(env.num_envs, dtype=torch.long, device=env.device)

    def reset(self, env_ids=None):
        i = slice(None) if env_ids is None else env_ids; self.v[:, i] = 0; self.n[i] = 0

    def __call__(self, env, std, command_name, ventana, asset_cfg=SceneEntityCfg('robot')):
        o = env.command_manager.get_command(command_name); c = env.command_manager.get_term(command_name).command_counter; otra = c != self.c; self.c = c.clone(); self.v.masked_fill_(otra[None, :, None], 0); self.n.masked_fill_(otra, 0)
        v = env.scene[asset_cfg.name].data.root_link_lin_vel_b; self.v[self.k] = v; self.k = (self.k + 1) % len(self.v); self.n = (self.n + 1).clamp(max=len(self.v)); m = torch.where(o.norm(dim=1, keepdim=True) > 0.01, self.v.sum(0) / self.n[:, None], v)
        return torch.exp(-(((o[:, :2] - m[:, :2]) ** 2).sum(1) + m[:, 2] ** 2) / std ** 2)


def velocidad_media(cfg, ventana):
    if not ventana: return
    r = cfg.rewards['track_linear_velocity']; r.func = VelocidadMedia; r.params['ventana'] = ventana


def brusco_tope(cfg, tope):
    """El castigo por órdenes bruscas no pasa de −tope en toda la corrida."""
    if not tope: return
    r = cfg.rewards['action_rate_l2']; r.weight = max(r.weight, -tope)
    for x in cfg.curriculum['action_rate_weight'].params['weight_stages']: x['weight'] = max(x['weight'], -tope)


class SensorPisada(ContactSensor):
    """El de contacto de los pies, y además con qué velocidad vertical llega al suelo el punto de la suela que toca (el más bajo de su malla), en cada paso de física. No mira la fuerza: esa sale de lo blando que es el contacto del simulador.
    `toca`: (los últimos `cada` pasos de física, robots, pies), m/s hacia abajo en el paso en que toca y 0 en los demás. Cuenta tras ≥ 20 ms en el aire (como cargas-espinilla/golpe.py) y no el primer toque de cada pie tras un reinicio: el robot nace en el aire."""
    def initialize(self, mj_model, model, data, device):
        super().initialize(mj_model, model, data, device); n = [f'{self.cfg.primary.entity}/{x}' for x in dict.fromkeys(s.primary_name for s in self._slots)]; g = [mj_model.geom(x).id for x in n]; m = [mj_model.geom_dataid[i] for i in g]
        self.nombres = n; self.V = torch.stack([torch.as_tensor(mj_model.mesh_vert[mj_model.mesh_vertadr[i]:mj_model.mesh_vertadr[i] + mj_model.mesh_vertnum[i]].copy(), dtype=torch.float32, device=device) for i in m])      # (pies, puntos, 3); si las dos suelas no tienen los mismos puntos, para aquí
        self.gid = torch.tensor(g, device=device); b = [int(mj_model.geom_bodyid[i]) for i in g]; self.bid = torch.tensor(b, device=device); self.rid = int(mj_model.body_rootid[b[0]]); N = data.time.shape[0]; self.fijo = torch.as_tensor(mj_model.body_weldid[mj_model.geom_bodyid] == 0, device=device)
        self.toca = torch.zeros(self.cfg.cada, N, len(g), device=device); self.vz = torch.zeros(N, len(g), device=device); self.pisado = torch.zeros(N, len(g), dtype=torch.bool, device=device); self.k = 0

    def reset(self, env_ids=None):
        super().reset(env_ids); i = slice(None) if env_ids is None else env_ids; self.toca[:, i] = 0; self.pisado[i] = False

    def velocidad_punto_bajo(self):
        """Velocidad vertical (hacia arriba, +) del punto más bajo de cada suela, con la postura y la velocidad de antes del paso: las mismas con las que se ha buscado el contacto."""
        d = self._data; R = d.geom_xmat[:, self.gid].reshape(-1, len(self.gid), 3, 3); k = torch.einsum('nfj,fpj->nfp', R[:, :, 2], self.V).argmin(-1); q = self.V[torch.arange(len(self.gid), device=k.device), k]      # (robots, pies, 3), en ejes de la suela
        r = d.geom_xpos[:, self.gid] + torch.einsum('nfij,nfj->nfi', R, q) - d.subtree_com[:, self.rid, None]; v = d.cvel[:, self.bid]; return v[..., 5] + v[..., 0] * r[..., 1] - v[..., 1] * r[..., 0]

    def velocidad_contactos(self):
        """(robots, pies), m/s hacia abajo: lo más deprisa que baja, en este paso de física, cualquiera de los puntos por los que la suela toca el suelo (los contactos del simulador con el terreno). 0 si no toca. Solo la usa evalua.py."""
        d = self._data; c = d.contact; g = c.geom[:].long(); w = c.worldid[:].long().clamp(0, len(self.vz) - 1); vale = (torch.arange(len(w), device=w.device) < d.nacon[0]) & (c.dist[:] < c.includemargin[:]); r = c.pos[:] - d.subtree_com[w, self.rid]; s = torch.zeros_like(self.vz)
        for f, (x, b) in enumerate(zip(self.gid.tolist(), self.bid.tolist())):
            es = vale & (((g[:, 0] == x) & self.fijo[g[:, 1]]) | ((g[:, 1] == x) & self.fijo[g[:, 0]])); v = d.cvel[w, b]; vz = v[:, 5] + v[:, 0] * r[:, 1] - v[:, 1] * r[:, 0]
            s[:, f] = s[:, f].scatter_reduce(0, w, torch.where(es, -vz, 0.).clamp(min=0).float(), 'amax')
        return s

    def update(self, dt):
        super().update(dt); s = self._air_time_state; self.vz = self.velocidad_punto_bajo().float(); t = (s.current_contact_time > 0) & (s.current_contact_time <= dt + 1e-6) & (s.last_air_time >= .02 - 1e-6)
        self.toca[self.k] = torch.where(t & self.pisado, (-self.vz).clamp(min=0), 0.); self.pisado |= s.current_contact_time > 0; self.k = (self.k + 1) % self.cfg.cada


@dataclass
class SensorPisadaCfg(ContactSensorCfg):
    cada: int = 4      # pasos de física por paso de la política

    def build(self): return SensorPisada(self)


def mayor_llegada(toca, llega, pasos):
    """Velocidad de cada pisada: la mayor con la que llega un punto cualquiera de la suela desde el primer toque hasta `pasos` pasos de física después. Quien apoya suave el talón y da la palmada con el resto pisa fuerte.
    toca: (T, …), > 0 en el paso del primer toque. llega: (T, …), velocidad_contactos() de cada paso. Devuelve (T, …) con la velocidad en el paso del primer toque y 0 en los demás; un segundo toque del mismo pie dentro de esos `pasos` es la misma pisada."""
    m = np.maximum(toca, llega); s = np.zeros_like(m); libre = np.zeros(m.shape[1:], int)
    for i in np.flatnonzero((toca > 0).reshape(len(toca), -1).any(1)): x = (toca[i] > 0) & (i >= libre); s[i] = np.where(x, m[i:i + pasos + 1].max(0), 0); libre = np.where(x, i + pasos + 1, libre)
    return s


def apunta_pisada(env, sensor_name):
    """Para el registro, no para el premio: a qué velocidad toca el primer punto de la suela en las pisadas de este paso (Metrics/pisada_mm_s). Va en las medidas y no en un premio de peso 0: mjlab no llama a los premios de peso 0. Devuelve las pisadas de cada robot."""
    v = env.scene[sensor_name].toca; n = (v > 0).sum((0, 2)).float(); env.extras['log']['Metrics/pisada_mm_s'] = 1000 * v.sum() / n.sum().clamp(min=1); return n


def pisa_fuerte(env, sensor_name, poco=0.150, mucho=0.215, tope=0.45):
    """Σ, en las pisadas de este paso, de 0,1·(v/poco)² + ((v − poco)⁺/(mucho − poco))²: a 0,10 m/s cobra 0,04; a 0,15, 0,1; a 0,215, 1,2; a 0,32, 7,2. Pie quieto o ya apoyado, 0.
    `poco` y `mucho` salen de lo que dice la ventana B (25-12): la espinilla llegaría si el pie toca a 160-215 mm/s. Por encima de `tope` no crece: un tropezón no manda en todo el premio."""
    v = env.scene[sensor_name].toca.clamp(max=tope)
    return (0.1 * (v / poco) ** 2 + ((v - poco).clamp(min=0) / (mucho - poco)) ** 2).sum((0, 2))


def pisa_suave(cfg, fases):
    """Castigo por pisar fuerte. fases: [(iteración, peso)]."""
    if not fases: return
    if min(p for _, p in fases) < 0: raise ValueError(f'los pesos van en positivo: {fases}')
    cfg.rewards['pisa_fuerte'] = RewardTermCfg(func=pisa_fuerte, weight=-fases[0][1], params={'sensor_name': 'feet_ground_contact'})
    cfg.curriculum['pisa_fuerte_peso'] = CurriculumTermCfg(func=reward_curriculum, params={'reward_name': 'pisa_fuerte', 'stages': [{'step': i * 24, 'weight': -p} for i, p in fases]})


def fuera_de_tope(env, rango, aviso=math.radians(1), asset_cfg=SceneEntityCfg('robot')):
    """Σ de lo que cada junta entra en el último grado antes de su tope, o lo pasa. El castigo de serie mira la pared, que aquí está más lejos."""
    a = env.scene[asset_cfg.name]; r = torch.tensor([rango[n] for n in a.joint_names], device=env.device); q = a.data.joint_pos
    return ((r[:, 0] + aviso - q).clamp(min=0) + (q - r[:, 1] + aviso).clamp(min=0)).sum(1)


def con_paredes(ruta, T):
    s = mujoco.MjSpec.from_file(ruta)
    for n, (_, p) in T.items(): s.joint(n).range = p
    return s


def se_hunde(env, minimo, asset_cfg=SceneEntityCfg('robot')):
    a = env.scene[asset_cfg.name]; return a.data.root_link_pos_w[:, 2] - env.scene.env_origins[:, 2] < minimo


def roza_suelo(env, asset_cfg):
    """Cola, barbilla o panza tocan el suelo. El modelo no choca por ahí: sin esto el robot «andaría» con la cola metida en el suelo."""
    a = env.scene[asset_cfg.name]; return (a.data.site_pos_w[:, asset_cfg.site_ids, 2] - env.scene.env_origins[:, None, 2]).min(dim=1).values < 0.0


GROSOR_MALLA = 0.05      # m de suelo por debajo de los baches. mjlab pone tanto grosor como altura tienen los baches (2 mm para ±1 mm) y la suela, al pisar, la atraviesa: eso no representa un suelo. En ±3 mm, las caídas salen iguales con una y con otra (plan-b4/partida/, 25-12-2026)


@dataclass(kw_only=True)
class Relieve(HfRandomUniformTerrainCfg):
    """Una fila de parcelas por cada amplitud de escalones_mm (± mm). Alturas al azar cada 50 mm; 0 es suelo plano."""
    escalones_mm: tuple = (0.0, 1.0, 2.0, 3.0)

    def function(self, difficulty, spec, rng):
        h = self.escalones_mm[min(int(difficulty * len(self.escalones_mm)), len(self.escalones_mm) - 1)] / 1000
        if h == 0: return BoxFlatTerrainCfg(proportion=self.proportion, size=self.size).function(difficulty, spec, rng)
        return HfRandomUniformTerrainCfg.function(replace(self, noise_range=(0.0, 2 * h), base_thickness_ratio=GROSOR_MALLA / (2 * h)), difficulty, spec, rng)


def fase_relieve(env, env_ids, fases):
    """Cada robot que empieza cae en una parcela al azar entre las ya abiertas. fases: [{'step', 'hasta'}], hasta = última fila abierta. Con 'parte', esa parte de los que empiezan va a baches (a un escalón abierto al azar) y el resto a plano."""
    t = env.scene.terrain; f = max((f for f in fases if env.common_step_counter >= f['step']), key=lambda f: f['hasta']); hasta = f['hasta']
    ids = torch.arange(env.num_envs, device=env.device) if env_ids is None or isinstance(env_ids, slice) else env_ids
    n = torch.randint(0, hasta + 1, (len(ids),), device=env.device) if f.get('parte') is None else torch.where(torch.rand(len(ids), device=env.device) < f['parte'], torch.randint(1, hasta + 1, (len(ids),), device=env.device), 0)
    t.terrain_levels[ids] = n; t.env_origins[ids] = t.terrain_origins[n, t.terrain_types[ids]]
    return {'hasta': torch.tensor(float(hasta)), 'en_baches': (t.terrain_levels > 0).float().mean()}


def pon_relieve(cfg, escalones=(0.0, 1.0, 2.0, 3.0), desde=0, cada=100, paso_it=24, en=None, parte=None):
    """Suelo irregular por fases: a partir de la iteración `desde` se abre un escalón más cada `cada` iteraciones (empieza en plano y ±1 mm).
    Con `en`, cada escalón se abre en su iteración (sustituye a desde y cada); con `parte`, qué parte de los robots cae en baches con cada escalón abierto (sin ella, todos los suelos abiertos por igual)."""
    k = len(escalones) - 1; dado = en is not None; en = list(en) if dado else [desde + i * cada for i in range(k)]; parte = [None] * k if parte is None else list(parte)
    if len(en) != k or len(parte) != k or (dado and en != sorted(set(en))) or any(p is not None and not 0 < p <= 1 for p in parte): raise ValueError(f'relieve: {k} escalones, y se abren en {en} con partes {parte}')
    comun = dict(noise_range=(0.0, 0.002), noise_step=0.0005, vertical_scale=0.0005, horizontal_scale=0.05, border_width=0.25, escalones_mm=tuple(escalones))
    # num_cols: con curriculum el generador hace una columna por suelo, pero el borde («fuera del terreno») se calcula con lo declarado. Lo vigila prueba_relieve.py
    suelos = {f'r{i}': Relieve(proportion=1.0, **comun) for i in range(4)}
    cfg.scene.terrain.terrain_type = 'generator'; cfg.scene.terrain.max_init_terrain_level = 0
    cfg.scene.terrain.terrain_generator = TerrainGeneratorCfg(seed=1, size=(8.0, 8.0), border_width=2.0, border_height=0.05, num_rows=len(escalones), num_cols=len(suelos), curriculum=True, add_lights=False, sub_terrains=suelos)
    cfg.curriculum['relieve'] = CurriculumTermCfg(func=fase_relieve, params={'fases': [{'step': 0, 'hasta': 0}] + [{'step': en[i] * paso_it, 'hasta': i + 1, 'parte': parte[i]} for i in range(k)]})
    cfg.sim.njmax, cfg.sim.nconmax = 250, 40
    return cfg


def hace_cfg(caso, entornos=4096, **motor):
    cfg = make_microduck_velocity_env_cfg(); act = motores(caso, **motor)
    ent, z, z0 = robot(caso, act); cfg.scene.entities = {'robot': ent}; cfg.scene.num_envs = entornos
    cfg.events['reset_base'].params['pose_range']['z'] = z
    cfg.sim.njmax, cfg.sim.nconmax = 150, 20
    cfg.scene.sensors = tuple(SensorPisadaCfg(**vars(s), cada=cfg.decimation) if s.name == 'feet_ground_contact' else s for s in cfg.scene.sensors); cfg.metrics['pisadas'] = MetricsTermCfg(func=apunta_pisada, params={'sensor_name': 'feet_ground_contact'})
    cfg.terminations['fell_over'].params['limit_angle'] = math.radians(RECETA['inclina_max'])      # de serie, 70°
    cfg.terminations['se_hunde'] = TerminationTermCfg(func=se_hunde, params={'minimo': RECETA['altura_min'] * z0})
    cfg.terminations['roza_suelo'] = TerminationTermCfg(func=roza_suelo, params={'asset_cfg': SceneEntityCfg('robot', site_names=('roza_.*',))})
    R, r = RECETA, cfg.rewards; rango = {n: t for n, (t, _) in topes(caso).items()}; ac = cfg.actions['joint_pos']
    cfg.actions['joint_pos'] = AccionConTopeCfg(rango=rango, **{f.name: getattr(ac, f.name) for f in fields(ac) if f.init})
    r['dof_pos_limits'] = RewardTermCfg(func=fuera_de_tope, weight=-5.0, params={'rango': rango})
    t = cfg.commands['twist']; t.ranges.lin_vel_x, t.ranges.lin_vel_y, t.ranges.ang_vel_z = R['vx'], R['vy'], R['wz']
    r['track_linear_velocity'].params['std'] = math.sqrt(R['std_vel2']); r['track_linear_velocity'].weight = 3.0
    for k in ('std_standing', 'std_walking', 'std_running'): r['pose'].params[k] = {**r['pose'].params[k], r'.*hip_roll.*': R['std_balanceo']}
    r['par2'] = RewardTermCfg(func=par_al_cuadrado, weight=R['par2'])
    r['un_pie'] = RewardTermCfg(func=un_pie, weight=R['un_pie'], params={'sensor_name': 'feet_ground_contact'})
    r['cabeza_movida'] = RewardTermCfg(func=cabeza_movida, weight=0.0, params={'asset_cfg': SceneEntityCfg('robot', joint_names=('.*neck.*', '.*head.*'))})
    # Entrenamiento corto: la cabeza se queda en su sitio (órdenes de ±3-4°) y las rampas siguen el ritmo de MicroDuck (hasta la 2000).
    P = 24; c = cfg.curriculum
    c['action_rate_weight'].params['weight_stages'] = [{'step': s * P, 'weight': w} for s, w in ((0, -.03), (150, -.1), (500, -.2), (750, -.4), (1000, -.6), (1250, -.8), (1500, -1.0))]
    c['cabeza_peso'] = CurriculumTermCfg(func=c['action_rate_weight'].func, params={'reward_name': 'cabeza_movida', 'weight_stages': [{'step': s * P, 'weight': w * R['cabeza']} for s, w in ((0, 0.), (600, .3), (1000, 1.))]})
    c['par2_peso'] = CurriculumTermCfg(func=c['action_rate_weight'].func, params={'reward_name': 'par2', 'weight_stages': [{'step': s * P, 'weight': w * R['par2']} for s, w in ((0, .1), (500, .5), (1000, 1.))]})
    c['standing_envs'].params['standing_stages'] = [{'step': s * P, 'rel_standing_envs': w} for s, w in ((0, .02), (500, .05), (750, .1), (1000, .15), (1500, .2), (2000, .25))]
    c['head_pose_bias_weight'].params['weight_stages'] = [{'step': s * P, 'weight': w} for s, w in ((0, 0.), (600, 1.), (1000, 2.), (1500, 3.))]
    del c['head_pose_range']
    # Masa y centro de cada eslabón y la inercia del rotor (±10 %) se sortean una vez por robot y no en cada caída: con 4096 robots hay variedad de sobra
    # y resortear obliga a recalcular el modelo entero en cada paso (era un tercio del tiempo de entrenamiento).
    varia_masas(cfg, datos(caso)[0]['varia']); cfg.events['randomize_armature'].mode = 'startup'
    del c['com_range'], c['head_com_range']
    import suela_curva; suela_curva.enchufa(cfg, datos(caso)[0])      # solo si el robot la lleva
    return cfg


def hace_rl(nombre, iteraciones, semilla=42):
    rl = deepcopy(MicroduckRlCfg); rl.logger = 'tensorboard'; rl.upload_model = False; rl.max_iterations = iteraciones; rl.save_interval = 50
    rl.experiment_name = 'andar'; rl.run_name = nombre; rl.seed = semilla; return rl
