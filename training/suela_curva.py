"""suela_curva.py — la suela curva de goma del T-rex (perfil v2, 12 mm de alto) para entrenar y medir en suelo llano.
La suela de choque de siempre deja de tocar el suelo (se queda para los nombres y el roce) y tocan N barras redondas por pie, atravesadas, que siguen el perfil: 2 puntos por barra. Cada punto es un muelle con su parte de la dureza de la suela entera.
Se enciende con «suela_curva» en el fichero del robot: {"barras": 10, "baja_mm": 4.36, "n_mm": [11, 40], "ms": [10, 41]}. Sin ese campo, nada cambia.
SUELA_FIJA="20,10" (N/mm, ms): la misma suela en todos los robots, para medir. La dureza no depende del roce (la cuenta deshace lo que el cono piramidal mete)."""
import json, math, os, xml.etree.ElementTree as ET
from dataclasses import dataclass
import numpy as np
X0, X1, AREA, RADIO = -36.46, 52.45, 3409., 3.      # mm, mm² de la suela plana de antes: a ella va referida la dureza
PIES = {'left': ('pie_L', 'tobillo_L', 'suela_L', 'ankle_left'), 'right': ('pie_R', 'tobillo_R', 'suela_R', 'ankle_right')}


def alto(x):
    """Altura de la suela sobre el suelo a lo largo del pie, mm. x = 2,8 es el punto más bajo."""
    x = np.asarray(x, float); r = lambda t: ((t - 2.8) / 36) ** 2
    def borde(u, h, a, q0): B = h + q0; q = a * np.sqrt(1 - (q0 / B) ** 2); v = np.clip(q - u, 0, a); return B * (1 - np.sqrt(1 - (v / a) ** 2))
    return r(x) + borde(x - X0, 12 - r(X0), 17, 3) + borde(X1 - x, 9.36 - r(X1), 28, 2)


def barras(contorno, n):
    """[(x, y0, y1, z, área)] mm, con z = 0 en el punto más bajo."""
    C = np.array(contorno, float); e = np.linspace(X0, X1, n + 1); s = []; de = lambda x: C[:, 0].min() + (x - X0) / (X1 - X0) * np.ptp(C[:, 0])
    def lados(t): y = [p[1] + (t - p[0]) / (r[0] - p[0]) * (r[1] - p[1]) for p, r in zip(C, np.roll(C, -1, 0)) if min(p[0], r[0]) <= t <= max(p[0], r[0]) and p[0] != r[0]]; return min(y) + 2, max(y) - 2
    for a, b in zip(e[:-1], e[1:]):
        L = np.array([lados(de(x)) for x in np.linspace(a, b, 9)[1:-1]]); y0, y1 = L.mean(0)
        if y1 - y0 > 1: s.append(((a + b) / 2, float(y0), float(y1), float(alto((a + b) / 2)), (b - a) * (y1 - y0)))
    return s


def pon(ruta_xml, ruta_json, robot):
    """Después de generar el MJCF: añade las barras, baja las marcas de los pies hasta la suela nueva y sube el nacimiento del tronco."""
    S = robot['suela_curva']; t = ET.parse(ruta_xml); J = {j['nombre']: j['punto_mm'] for j in robot['juntas']}; R = json.load(open(ruta_json)); A = {}
    for l, (cu, jn, ch, _) in PIES.items():
        ge = f'{l}_foot_collision'; b = next(x for x in t.iter('body') if any(g.get('name') == ge for g in x.findall('geom'))); g = next(g for g in b.findall('geom') if g.get('name') == ge)
        c, a = int(g.get('contype')) & ~1, int(g.get('conaffinity')) & ~1; g.set('contype', str(c)); g.set('conaffinity', str(a)); R['suelas_choque'][ge] = [c, a]; o = J[jn]; con = next(c for c in robot['choques'] if c['nombre'] == ch)['contorno_mm']
        for k, (x, y0, y1, z, ar) in enumerate(barras(con, S['barras'])):
            n = f'suela_{l}_{k}'; A[n] = ar; zc = z - S['baja_mm'] + RADIO; p = [x - o[0], y0 - o[1], zc - o[2], x - o[0], y1 - o[1], zc - o[2]]
            ET.SubElement(b, 'geom', name=n, type='capsule', size=f'{RADIO/1000:.7f}', fromto=' '.join(f'{v/1000:.7f}' for v in p), contype='0', conaffinity='1', condim='3', priority='1', friction='1 0.005 0.0001', mass='0', group='3')
        s = [x for x in b.iter('site') if x.get('name') == f'{l}_foot']; assert len(s) == 1, (l, len(s)); q = [float(v) for v in s[0].get('pos').split()]; q[2] -= S['baja_mm'] / 1000; s[0].set('pos', ' '.join(f'{v:.7f}' for v in q))
    R['z_tronco'] += S['baja_mm'] / 1000; R['suela_curva'] = {**S, 'area_mm2': A}; t.write(ruta_xml); json.dump(R, open(ruta_json, 'w'), indent=1, ensure_ascii=False); return A


def enchufa(cfg, R):
    """En hace_cfg: reparte la dureza en cada robot y hace que el contacto del pie se mire en el pie entero."""
    S = R.get('suela_curva')
    if not S: return
    from mjlab.managers import EventTermCfg
    fija = os.environ.get('SUELA_FIJA'); cfg.events['suela_curva'] = EventTermCfg(func=_reparte(), mode='reset', params=dict(area=S['area_mm2'], n_mm=tuple(S['n_mm']), ms=tuple(S['ms']), fija=tuple(float(x) for x in fija.split(',')) if fija else None))
    cfg.sim.njmax, cfg.sim.nconmax = 300, 56; cfg.scene.sensors = tuple(_sensor(s) if s.name == 'feet_ground_contact' else s for s in cfg.scene.sensors)
    print(f"[suela curva] {len(S['area_mm2']) // 2} barras por pie; {'fija ' + fija if fija else 'sorteada'} N/mm {S['n_mm']}, ms {S['ms']}", flush=True)


def numeros(K, ms, w, mu, dt):
    """Dureza (N/m) y amortiguador (ms) de UN punto, w (1/kg) y roce de ese robot → solref (rigidez, amortiguador) y d. Como suela/sorteo/contacto.py."""
    t = ms / 1000; D = (.4 * dt * dt + t * dt) * K; w2 = w * mu ** 2 * (1 + mu ** 2) / 2; d = D * w2 / (1 + D * w2); return -K / D * d, -(t + .3 * dt) * K / D * d, d


def _reparte():
    import torch
    from mjlab.managers.event_manager import requires_model_fields
    @requires_model_fields('geom_solref', 'geom_solimp', 'geom_friction')
    class ReparteSuela:
        def __init__(self, cfg, env):
            m = env.sim.mj_model; nom = [m.geom(i).name.split('/')[-1] for i in range(m.ngeom)]; A = cfg.params['area']; assert int(m.opt.cone) == 0 and abs(m.opt.impratio - 1) < 1e-9
            self.g = [(nom.index(n), nom.index(n.split('_')[1] + '_foot_collision'), a, int(m.geom_bodyid[nom.index(n)])) for n, a in A.items()]; self.gen = torch.Generator().manual_seed((torch.initial_seed() + 28) % 2 ** 63); self.pedido = torch.zeros(env.num_envs, 2, device=env.device)
        def reset(self, env_ids=None): pass
        def __call__(self, env, env_ids, area, n_mm, ms, fija=None):
            ids = torch.arange(env.num_envs, device=env.device) if env_ids is None or isinstance(env_ids, slice) else env_ids; k = len(ids); u = torch.rand(k, 2, generator=self.gen).to(env.device); M = env.sim.model; dt = float(env.physics_dt)
            log = lambda r, v: torch.exp(math.log(r[0]) + v * math.log(r[1] / r[0])); n, t = (log(n_mm, u[:, 0]), log(ms, u[:, 1])) if fija is None else (torch.full((k,), fija[0], device=env.device), torch.full((k,), fija[1], device=env.device)); self.pedido[ids] = torch.stack([n, t], 1)
            for i, s, a, b in self.g:
                mu = M.geom_friction[ids, s, 0]; k_, b_, d = numeros(1000 * n * a / AREA / 2, t, M.body_invweight0[ids, b, 0], mu, dt); uno = torch.ones_like(d); M.geom_friction[ids, i, 0] = mu
                M.geom_solref[ids, i] = torch.stack([k_, b_], 1); M.geom_solimp[ids, i] = torch.stack([d.clamp(1e-4, .9999)] * 2 + [uno, uno / 2, 2 * uno], 1)
    return ReparteSuela


def _sensor(viejo):
    from dataclasses import replace
    import mujoco, torch
    from mjlab.sensor import ContactMatch
    import tarea
    class Sensor(tarea.SensorPisada):
        """El de siempre, con el contacto del pie entero y los puntos bajos en las barras."""
        def initialize(self, mj_model, model, data, device):
            tarea.ContactSensor.initialize(self, mj_model, model, data, device); n = [x.split('/')[-1] for x in dict.fromkeys(s.primary_name for s in self._slots)]; lados = [next(l for l, v in PIES.items() if v[3] == x) for x in n]; assert lados == ['left', 'right'], n
            self.nombres = n; b = [next(i for i in range(mj_model.nbody) if mj_model.body(i).name.split('/')[-1] == x) for x in n]; V = []
            for i in b: V.append(np.array([mj_model.geom_pos[g] + s * mj_model.geom_size[g, 1] * _eje(mj_model.geom_quat[g]) - [0, 0, RADIO / 1000] for g in range(mj_model.ngeom) if mj_model.geom_bodyid[g] == i and mj_model.geom(g).name.split('/')[-1].startswith('suela_') for s in (-1, 1)]))
            self.V = torch.as_tensor(np.stack(V), dtype=torch.float32, device=device); self.bid = torch.tensor(b, device=device); self.rid = int(mj_model.body_rootid[b[0]]); N = data.time.shape[0]; self.fijo = torch.as_tensor(mj_model.body_weldid[mj_model.geom_bodyid] == 0, device=device); self.de = torch.as_tensor(mj_model.geom_bodyid.copy(), device=device)
            self.toca = torch.zeros(self.cfg.cada, N, 2, device=device); self.vz = torch.zeros(N, 2, device=device); self.pisado = torch.zeros(N, 2, dtype=torch.bool, device=device); self.k = 0
        def velocidad_punto_bajo(self):
            d = self._data; R = d.xmat[:, self.bid].reshape(-1, 2, 3, 3); k = torch.einsum('nfj,fpj->nfp', R[:, :, 2], self.V).argmin(-1); q = self.V[torch.arange(2, device=k.device), k]; r = d.xpos[:, self.bid] + torch.einsum('nfij,nfj->nfi', R, q) - d.subtree_com[:, self.rid, None]; v = d.cvel[:, self.bid]
            return v[..., 5] + v[..., 0] * r[..., 1] - v[..., 1] * r[..., 0]
        def velocidad_contactos(self):
            d = self._data; c = d.contact; g = c.geom[:].long(); w = c.worldid[:].long().clamp(0, len(self.vz) - 1); vale = (torch.arange(len(w), device=w.device) < d.nacon[0]) & (c.dist[:] < c.includemargin[:]); r = c.pos[:] - d.subtree_com[w, self.rid]; s = torch.zeros_like(self.vz)
            for f, b in enumerate(self.bid.tolist()):
                es = vale & (((self.de[g[:, 0]] == b) & self.fijo[g[:, 1]]) | ((self.de[g[:, 1]] == b) & self.fijo[g[:, 0]])); v = d.cvel[w, b]; vz = v[:, 5] + v[:, 0] * r[:, 1] - v[:, 1] * r[:, 0]; s[:, f] = s[:, f].scatter_reduce(0, w, torch.where(es, -vz, 0.).clamp(min=0).float(), 'amax')
            return s
    @dataclass
    class Cfg(tarea.SensorPisadaCfg):
        def build(self): return Sensor(self)
    return Cfg(**{**vars(viejo), 'primary': replace(viejo.primary, mode='body', pattern=r'^(ankle_left|ankle_right)$')})


def _eje(q):
    import mujoco
    m = np.zeros(9); mujoco.mju_quat2Mat(m, np.asarray(q, float)); return m.reshape(3, 3)[:, 2]
