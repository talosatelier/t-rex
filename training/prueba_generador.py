#!/usr/bin/env python3
"""El generador da, con el robot previsto, el mismo modelo con el que se entrenó el 22-12-2026; y rechaza un robot mal descrito, y un «montado» que no puede decir de dónde sale.

  python prueba_generador.py
"""
import copy, json, os, sys, tempfile
import numpy as np, mujoco
import robot_a_mjcf as G
AQUI = os.path.dirname(os.path.abspath(__file__))


def compara(a, b, tol=1e-6):
    """Los dos modelos compilados, número a número (los nombres de mallas y materiales no cuentan). Tolerancia relativa al mayor valor de cada campo."""
    A, B = (mujoco.MjModel.from_xml_path(x) for x in (a, b)); dif = {}
    nom = lambda m, t, n: [mujoco.mj_id2name(m, t, i) for i in range(n)]; O = mujoco.mjtObj
    for t, n in ((O.mjOBJ_BODY, 'nbody'), (O.mjOBJ_JOINT, 'njnt'), (O.mjOBJ_GEOM, 'ngeom'), (O.mjOBJ_SITE, 'nsite'), (O.mjOBJ_SENSOR, 'nsensor')):
        x, y = nom(A, t, getattr(A, n)), nom(B, t, getattr(B, n))
        if sorted(map(str, x)) != sorted(map(str, y)) or (t in (O.mjOBJ_BODY, O.mjOBJ_JOINT) and x != y): return dict(iguales=False, nombres=[n, sorted(set(x) ^ set(y), key=str)])
    og, os_ = (([A_.index(k) for k in B_]) for A_, B_ in ((nom(A, O.mjOBJ_GEOM, A.ngeom), nom(B, O.mjOBJ_GEOM, B.ngeom)), (nom(A, O.mjOBJ_SITE, A.nsite), nom(B, O.mjOBJ_SITE, B.nsite))))
    def mira(k, x, y): dif[k] = float(np.abs(np.asarray(x, float) - np.asarray(y, float)).max() / max(np.abs(np.asarray(y, float)).max(), 1e-12))
    for k in ('body_mass', 'body_pos', 'body_ipos', 'body_inertia', 'body_parentid', 'jnt_axis', 'jnt_range', 'jnt_type', 'dof_armature', 'dof_damping', 'sensor_type', 'sensor_noise'): mira(k, getattr(A, k), getattr(B, k))
    R = lambda q: np.array([_mat(x) for x in q]); mira('ejes_de_inercia', np.einsum('nij,nj,nkj->nik', R(A.body_iquat), A.body_inertia, R(A.body_iquat)), np.einsum('nij,nj,nkj->nik', R(B.body_iquat), B.body_inertia, R(B.body_iquat)))
    for k in ('geom_type', 'geom_bodyid', 'geom_contype', 'geom_conaffinity', 'geom_group', 'geom_friction', 'geom_condim', 'geom_rbound'): mira(k, getattr(A, k)[og], getattr(B, k))
    for k in ('site_pos', 'site_bodyid'): mira(k, getattr(A, k)[os_], getattr(B, k))
    # sitio y forma de cada choque, en el mundo: los 8 vértices de la caja o los puntos de la malla
    da, db = mujoco.MjData(A), mujoco.MjData(B); mujoco.mj_forward(A, da); mujoco.mj_forward(B, db)
    def nube(m, d, g):
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH: h = m.geom_dataid[g]; p = m.mesh_vert[m.mesh_vertadr[h]:m.mesh_vertadr[h] + m.mesh_vertnum[h]]
        else: p = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * m.geom_size[g]
        p = p @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]; return p[np.lexsort(p.round(6).T)]
    mira('forma_de_los_choques', np.concatenate([nube(A, da, g) for g in og]), np.concatenate([nube(B, db, g) for g in range(B.ngeom)]))
    # y lo que importa: la misma dinámica inversa (N·m) en posturas al azar
    rng = np.random.default_rng(0); e = 0.
    for _ in range(50):
        q, v, a_ = rng.uniform(-.4, .4, A.nq), rng.uniform(-3, 3, A.nv), rng.uniform(-30, 30, A.nv); q[:7] = [0, 0, .3, 1, 0, 0, 0]
        for m, d in ((A, da), (B, db)): d.qpos[:], d.qvel[:], d.qacc[:] = q, v, a_; mujoco.mj_inverse(m, d)
        e = max(e, float(np.abs(da.qfrc_inverse - db.qfrc_inverse).max()))
    k = max(dif, key=dif.get); return dict(iguales=dif[k] < tol and e < 1e-5, peor_campo=f'{k} {dif[k]:.1e}', dinamica_inversa_N_m=float(f'{e:.1e}'))


def _mat(q): r = np.zeros(9); mujoco.mju_quat2Mat(r, q); return r.reshape(3, 3)


def rechaza(base, tmp, que, cambia, texto):
    d = copy.deepcopy(base); cambia(d); p = f'{tmp}/malo.json'; json.dump(d, open(p, 'w'))
    try: G.genera(p, tmp); ok, t = False, 'lo ha aceptado'
    except G.Mal as e: t = str(e); ok = texto in t
    print('BIEN' if ok else 'MAL ', 'rechaza', que, '→', t[:150]); return ok


def main():
    ruta = f'{AQUI}/robots/robot_previsto.json'; bien = True
    with tempfile.TemporaryDirectory() as t:
        inf = G.genera(ruta, t); c = compara(f'{t}/robot_previsto.xml', f'{AQUI}/referencia/trex_nominal.xml'); print('BIEN' if c['iguales'] else 'MAL ', 'mismo modelo que el del 22-12-2026:', c); bien &= c['iguales']
        b = json.load(open(ruta))
        # control: la comparación tiene que ver un cambio pequeño
        d = copy.deepcopy(b); d['piezas'][0]['masa_g'] += .1; json.dump(d, open(f'{t}/x.json', 'w')); G.genera(f'{t}/x.json', t); ok = not compara(f'{t}/x.xml', f'{AQUI}/referencia/trex_nominal.xml')['iguales']; print('BIEN' if ok else 'MAL ', 'la comparación nota 0,1 g de más en una pieza'); bien &= ok
        d = copy.deepcopy(b); next(j for j in d['juntas'] if j['nombre'] == 'rodilla_L')['punto_mm'][0] += .1; json.dump(d, open(f'{t}/x.json', 'w')); G.genera(f'{t}/x.json', t); ok = not compara(f'{t}/x.xml', f'{AQUI}/referencia/trex_nominal.xml')['iguales']; print('BIEN' if ok else 'MAL ', 'la comparación nota una rodilla movida 0,1 mm'); bien &= ok
        def suelo(d): d['choques'][0]['z_mm'] = 3.0
        def tibia(d): next(s for s in d['servos'] if s['nombre'] == 'rodilla_L')['cuerpo'] = 'pie_L'
        def cruza(d): next(c for c in d['choques'] if c['nombre'] == 'left_tibia_choque')['min_mm'][1] = -40.0
        for que, cambia, texto in (('un servo de menos', lambda d: d['servos'].pop(), 'estos 15'), ('una pieza sin masa', lambda d: d['piezas'][0].update(masa_g=0), 'masa'), ('un peso en la báscula que no cuadra', lambda d: d.update(masa_bascula_g=1300), 'suman'), ('el total viejo, que se comparaba consigo mismo', lambda d: d.update(masa_total_g=1125), 'ya no existe'), ('un fichero del formato 1', lambda d: d.update(formato='robot_montado/1'), 'es del formato 1'),
                                   ('un tope sin origen', lambda d: d['juntas'][3].pop('tope_origen'), 'de dónde sale'), ('un tope sin sus 2° de margen', lambda d: d['juntas'][3].update(tope_medido_grados=[d['juntas'][3]['tope_grados'][0] - 1.9, 90]), 'de margen'), ('una pieza sin origen', lambda d: d['piezas'][0].pop('origen'), 'origen'),
                                   ('una inercia imposible', lambda d: d['piezas'][0].update(inercia_g_mm2=[1, 1, 9, 0, 0, 0]), 'imposible'), ('una suela que no llega al suelo', suelo, 'el suelo'), ('un servo en un cuerpo ajeno a su junta', tibia, 'ninguno de los dos lados'),
                                   ('una junta que falta', lambda d: d['juntas'].pop(), 'estas 14'), ('patas que ya se tocan de pie', cruza, 'se tocan'), ('una pieza repetida', lambda d: d['piezas'].append(d['piezas'][0]), 'repetidas'), ('un motor sin modelo', lambda d: d['servos'][0].update(modelo='X'), 'sin motor')):
            bien &= rechaza(b, t, que, cambia, texto)
        # un robot «montado» no tiene avisos: lo que en uno previsto se dice, aquí para
        c = copy.deepcopy(b); c['estado'] = 'montado'; c['piezas'].append(dict(c['piezas'][0], id='algo', cuerpo='horquilla_cabeza', masa_g=2.0, centro_mm=[46, 0, 235], inercia_g_mm2=[100, 100, 100, 0, 0, 0]))
        for j in c['juntas']: j['tope_medido_grados'] = [j['tope_grados'][0] - 2, j['tope_grados'][1] + 2]
        def sella(d): d['procedencia'] = dict(mallas={'x': 'y'}, masas={'x': 'y'}, topes={'x': 'y'}, montaje=dict(pasos=9, limpios=9, sin_colocar=[]), huella_robot=G.huella(d)); return d
        def con(f): return lambda d: (f(d), sella(d))
        json.dump(sella(copy.deepcopy(c)), open(f'{t}/m.json', 'w')); inf = G.genera(f'{t}/m.json', t); ok = inf['estado'] == 'montado' and not inf['avisos']; print('BIEN' if ok else 'MAL ', 'control: acepta uno «montado» que lo trae todo', inf['avisos']); bien &= ok
        def gira(d): next(j for j in d['juntas'] if j['nombre'] == 'rodilla_R')['punto_mm'][0] += .2
        def plato(d): next(s for s in d['servos'] if s['nombre'] == 'giro_L')['plato_mm'][1] += .6
        def suela(d): next(x for x in d['choques'] if x['tipo'] == 'suela' and x['cuerpo'] == 'pie_R')['contorno_mm'][0][0] += 1.0
        for que, cambia, texto in (('sin procedencia', lambda d: d.pop('procedencia', None), 'procedencia'), ('cambiado a mano después de hacerlo', lambda d: (sella(d), d['piezas'][0].update(masa_g=50)), 'después de hacerlo'), ('con el montaje a medias', lambda d: (sella(d), d['procedencia']['montaje'].update(limpios=8)), 'no está limpio'),
                                   ('sin topes medidos', con(lambda d: d['juntas'][0].pop('tope_medido_grados')), 'tope_medido_grados'), ('con un plato a 0,6 mm de su eje', con(plato), 'del eje de la junta'),
                                   ('con las rodillas a distinta x', con(gira), 'no es simétrica'), ('con suelas que no son espejo', con(suela), 'espejo'), ('con un cuerpo sin piezas', con(lambda d: d['piezas'].pop()), 'sin piezas')):
            bien &= rechaza(c, t, f'un «montado» {que}', cambia, texto)
    print('TODO BIEN' if bien else 'HAY FALLOS'); return bien


if __name__ == '__main__': sys.exit(0 if main() else 1)
