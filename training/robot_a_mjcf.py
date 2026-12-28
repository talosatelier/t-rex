#!/usr/bin/env python3
"""robot_montado.json -> MJCF del robot para la tarea de andar. El formato está en FORMATO-ROBOT.md; aquí no hay ninguna medida del robot.

  python robot_a_mjcf.py robots/robot_montado.json modelos/     -> modelos/robot_montado.xml y .json (postura de pie, motores, choques)

Los nombres de cuerpos y juntas y el signo de cada eje son los del MJCF de MicroDuck (Pollen Robotics, Apache-2.0), porque la tarea y las políticas los usan.
"""
import hashlib, json, math, os, sys
import xml.etree.ElementTree as ET
import numpy as np
import mujoco

FORMATO = 'robot_montado/2'
VIEJO = 'es del formato 1: le faltan de dónde sale cada tope, la procedencia y los choques de tronco y caderas, y con él las patas atravesaban la bandeja. Se rehace con juntos/hace_robot.py (qué cambia, al principio de FORMATO-ROBOT.md)'
MARGEN = 2.0                                                                   # grados que se quitan a cada tope medido (decidido el 22-12-2026)
# Cuánto puede equivocarse el fichero según de dónde sale el dato: (± en tanto por uno de la masa, ± mm del centro de masas). Ninguna pieza se ha pesado: todo esto es SUPUESTO salvo donde se dice.
#   laminado   masa: el laminador usa 1,26 g/cm³ con caudal 0,98 y la ficha del PLA dice 1,24, y va hasta un 4 % por debajo del cálculo del CAD; ±5 % lo cubre.
#              centro: CALCULADO, repartir la masa entre pared y relleno en vez de maciza lo mueve 3 mm de media (hasta 11 en la cola; juntos/revision, rev_reparto).
#   ficha      masa: la tienda da la batería a 112 ± 5 g (±4,5 %) y el servo de 18 g va redondeado al gramo (±3 %). centro: el de la caja, sin saber cómo se reparte por dentro.
#   calculado  tornillos de la pata: volumen dibujado × 7,85 g/cm³ (0,29 g un M2×6); masa/ les ponía 0,2 g, y de ahí el ±40 %. Su sitio sí se sabe.
#   supuesto   tornillos del torso y la cabeza, cables y cámara: masa/ les da de −36 a +75 %, y su sitio está puesto a ojo.
TOLERANCIA = {'pesado': (.01, 3.), 'medido': (.01, 3.), 'laminado': (.05, 3.), 'ficha': (.05, 2.), 'calculado': (.40, 1.), 'supuesto': (.60, 15.), 'prevista': (.20, 5.)}
# cuerpo del fichero -> nombre en el MJCF
CUERPO = {'torso': 'trunk_base', 'giro_L': 'yaw2roll', 'balanceo_L': 'hip_l', 'muslo_L': 'upper_leg_left', 'tibia_L': 'leg', 'pie_L': 'ankle_left',
          'giro_R': 'bearing_roll', 'balanceo_R': 'hip_l_2', 'muslo_R': 'upper_leg_right', 'tibia_R': 'leg_2', 'pie_R': 'ankle_right',
          'cuello': 'neck', 'horquilla_cabeza': 'neck_pitch', 'puente_cabeza': 'yaw_roll_motion', 'cabeza': 'jaw_soft'}
# junta del fichero -> (nombre en el MJCF, signo de su eje respecto a +x, +y o +z, eje, cuerpo hijo). El orden es el de las 14 acciones de la política.
JUNTA = {'giro_L': ('left_hip_yaw', -1, 'z', 'giro_L'), 'balanceo_L': ('left_hip_roll', 1, 'x', 'balanceo_L'), 'cabeceo_L': ('left_hip_pitch', 1, 'y', 'muslo_L'),
         'rodilla_L': ('left_knee', -1, 'y', 'tibia_L'), 'tobillo_L': ('left_ankle', 1, 'y', 'pie_L'),
         'cuello_cabeceo': ('neck_pitch', -1, 'y', 'cuello'), 'cabeza_cabeceo': ('head_pitch', 1, 'y', 'horquilla_cabeza'), 'cabeza_giro': ('head_yaw', 1, 'z', 'puente_cabeza'),
         'cabeza_balanceo': ('head_roll', -1, 'x', 'cabeza'),
         'giro_R': ('right_hip_yaw', -1, 'z', 'giro_R'), 'balanceo_R': ('right_hip_roll', 1, 'x', 'balanceo_R'), 'cabeceo_R': ('right_hip_pitch', -1, 'y', 'muslo_R'),
         'rodilla_R': ('right_knee', 1, 'y', 'tibia_R'), 'tobillo_R': ('right_ankle', -1, 'y', 'pie_R')}
SERVOS = [*JUNTA, 'mandibula']
MOTORES = {'XL330-M288-T': 'xl330', 'XC330-M288-T': 'xc330'}
EJE = {'x': np.array([1., 0, 0]), 'y': np.array([0, 1., 0]), 'z': np.array([0, 0, 1.])}
f = lambda v: ' '.join(f'{x + 0.0:.9g}' for x in np.atleast_1d(v))
SENSORES = '''<sensor>
<framequat name="orientation" objtype="site" noise="0.001" objname="imu"/><gyro name="angular-velocity" site="imu" noise="0.005"/>
<gyro name="imu_ang_vel" site="imu"/><velocimeter name="imu_lin_vel" site="imu"/><accelerometer name="imu_accel" site="imu"/>
<subtreeangmom name="root_angmom" body="trunk_base"/></sensor>'''


class Mal(SystemExit): pass


def exige(c, t):
    if not c: raise Mal(f'robot mal descrito: {t}')


def tensor(I): return np.array([[I[0], I[3], I[4]], [I[3], I[1], I[5]], [I[4], I[5], I[2]]], float)


def suma(items):
    """Masa, centro (m) e inercia (kg·m²) de varias piezas respecto al centro de todas (Steiner)."""
    m = sum(i['m'] for i in items); c = sum(i['m'] * i['c'] for i in items) / m; I = np.zeros((3, 3))
    for i in items: d = i['c'] - c; I += i['I'] + i['m'] * (d @ d * np.eye(3) - np.outer(d, d))
    return m, c, I


def huella(r):
    """16 letras que cambian si cambia algo del robot que se simula (cuerpos, masas, topes, choques…) y no si cambian el nombre, las notas o el estado. Con ella se sabe si una política o una medida son de este robot."""
    q = {k: [{c: v for c, v in x.items() if not c.startswith(('tope_origen', 'tope_medido', 'plato_', 'caja_'))} for x in r[k]] if k in ('juntas', 'servos') else r.get(k) for k in
         ('formato', 'suelo_z_mm', 'tronco_origen_mm', 'imu_mm', 'flexion_de_pie_grados', 'pegados', 'juntas', 'servos', 'piezas', 'choques', 'chocan_entre_si', 'puntos_bajos')}
    if r.get('suela_curva'): q['suela_curva'] = r['suela_curva']      # sin ella, la huella de siempre
    return hashlib.sha256(json.dumps(q, sort_keys=True, ensure_ascii=False, separators=(',', ':')).encode()).hexdigest()[:16]


def clase(o):
    k = str(o).split(':')[0].strip(); exige(k in TOLERANCIA, f'origen «{o}»: tiene que ser uno de {list(TOLERANCIA)}'); return k


FALTA = 2.                                                                     # el centro, el doble de lo que sale de la tabla: no cuenta los contactos y el segundo convertidor (7 g sin sitio, ~0,8 mm), cables que se mueven ni la holgura al montar. SUPUESTO


def varia(D):
    """{cuerpo del MJCF: {'masa': ±, 'centro_mm': [±x, ±y, ±z]}}: cuánto puede apartarse cada eslabón, según el origen de sus piezas. Los errores de un mismo origen van juntos (misma impresora, misma ficha) y se suman;
    los de orígenes distintos son independientes y se componen en cuadrado. El centro se mueve por no saber dónde cae en cada pieza y por pesar unas piezas más que otras."""
    s = {}
    for c, l in D['C'].items():
        if not l: s[CUERPO[c]] = dict(masa=.05, centro_mm=[1.] * 3); continue
        M, cc, _ = suma(l); g = {}
        for i in l:
            t, e = TOLERANCIA[i['origen']]; x = g.setdefault(i['origen'], [0., np.zeros(3), 0.]); x[0] += t * i['m']; x[1] += t * i['m'] * (i['c'] - cc) * 1000; x[2] += (e * i['m']) ** 2      # el sitio del centro sí es de cada pieza
        s[CUERPO[c]] = dict(masa=round(math.sqrt(sum(x[0] ** 2 for x in g.values())) / M, 4), centro_mm=[round(FALTA * math.sqrt(sum(x[1][k] ** 2 + x[2] for x in g.values())) / M, 2) for k in range(3)])
    return s


def varia_de(ruta): return varia(lee(ruta))


def lee(ruta):
    """Lee y comprueba. Para con un mensaje si falta algo; lo dudoso va a `avisos`."""
    r = json.load(open(ruta)); av = []; exige(r.get('formato') != 'robot_montado/1', f'{os.path.basename(ruta)} {VIEJO}'); exige(r.get('formato') == FORMATO, f'«formato» debe ser «{FORMATO}»'); exige(r.get('estado') in ('previsto', 'montado'), '«estado» debe ser «previsto» o «montado»'); montado = r['estado'] == 'montado'
    exige('masa_total_g' not in r, '«masa_total_g» ya no existe: era la suma de las propias piezas y no comprobaba nada. Cuando el robot se pese, poner «masa_bascula_g»')
    if montado: procede(r)
    falla = lambda t: exige(False, t) if montado else av.append(t)                # en un robot montado no hay avisos que valgan
    J = {j['nombre']: j for j in r['juntas']}; exige(set(J) == set(JUNTA) and len(r['juntas']) == 14, f'las juntas deben ser estas 14: {list(JUNTA)}')
    pegados = {'mandibula': 'cabeza', **r.get('pegados', {})}
    def en(c):
        n = 0
        while c in pegados: c = pegados[c]; n += 1; exige(n < 9, f'«pegados» da vueltas en {c}')
        exige(c in CUERPO, f'cuerpo desconocido «{c}»'); return c
    S = {s['nombre']: s for s in r['servos']}; exige(len(r['servos']) == 15 and set(S) == set(SERVOS), f'los servos deben ser estos 15: {SERVOS}')
    C = {c: [] for c in CUERPO}; origen = {}
    for p in [*r['piezas'], *r['servos']]:
        n = p.get('id') or p['nombre']; m = float(p['masa_g']); exige(m > 0, f'{n}: masa {m}')
        I = tensor(p['inercia_g_mm2']); w = np.linalg.eigvalsh(I); exige(w[0] > 0 and w[0] + w[1] >= w[2] * (1 - 1e-6), f'{n}: inercia imposible {w.round(1).tolist()} (g·mm², respecto a su centro)')
        C[en(p['cuerpo'])].append(dict(id=n, m=m / 1000, c=np.array(p['centro_mm'], float) / 1000, I=I * 1e-9, origen=clase(p.get('origen', 'sin decir')))); o = p['origen']; origen[o] = origen.get(o, 0) + m
    ids = [i['id'] for l in C.values() for i in l]; exige(len(ids) == len(set(ids)), f'piezas repetidas: {sorted({i for i in ids if ids.count(i) > 1})}')
    padres = {}
    for n, j in J.items():
        on, s, e, hijo = JUNTA[n]; exige(j['eje'] == e, f'{n}: el eje debe ser «{e}» (paralelo a los ejes del robot en reposo)'); lo, hi = j['tope_grados']; exige(lo < 0 < hi, f'{n}: topes {lo}, {hi}: el reposo (0) tiene que quedar dentro')
        exige(len(j.get('tope_origen', [])) == 2 and all(j['tope_origen']), f'{n}: falta «tope_origen», de dónde sale cada uno de sus dos topes'); md = j.get('tope_medido_grados')
        if md: exige(md[0] + MARGEN <= lo + 1e-9 and hi <= md[1] - MARGEN + 1e-9, f'{n}: topes {lo}, {hi}; con lo medido ({md[0]}, {md[1]}) y {MARGEN:g}° de margen no pueden pasar de {md[0] + MARGEN:g}, {md[1] - MARGEN:g}')
        elif montado: exige(False, f'{n}: falta «tope_medido_grados», hasta dónde llega libre con las piezas montadas')
        padres[hijo] = en(j['padre']); P = np.array(j['punto_mm'], float); sv = S[n]
        exige(sv['modelo'] in MOTORES, f"servo {n}: modelo «{sv['modelo']}» sin motor en modelos/ (hay {list(MOTORES)})")
        exige(en(sv['cuerpo']) in (hijo, en(j['padre'])), f"servo {n}: su carcasa está en «{sv['cuerpo']}», que no es ninguno de los dos lados de la junta")
        if 'plato_mm' in sv:
            d = np.array(sv['plato_mm'], float) - P; fuera = float(np.linalg.norm(d - d @ EJE[e] * EJE[e]))
            if fuera > 0.5: falla(f'servo {n}: el centro de su plato queda a {fuera:.2f} mm del eje de la junta')
        else: falla(f'servo {n}: sin «plato_mm», no se comprueba que gire sobre el eje de su junta')
        if 'plato_hacia' in sv and abs(abs(np.array(sv['plato_hacia'], float) @ EJE[e]) - 1) > 1e-3: falla(f'servo {n}: su plato no mira a lo largo del eje de la junta')
    for c in CUERPO:
        v, x = [], c
        while x != 'torso': v.append(x); exige(x in padres and len(v) < 12, f'el cuerpo {c} no cuelga del torso'); x = padres[x]
        if not C[c]: falla(f'{c}: sin piezas; se le pone 0,1 g para que el cálculo no falle')
    m = sum(i['m'] for l in C.values() for i in l) * 1000
    if 'masa_bascula_g' in r: exige(abs(m - r['masa_bascula_g']) < 0.5, f"las piezas suman {m:.1f} g y la báscula dice {r['masa_bascula_g']}")
    for a, b in (('L', 'R'),):
        for n in ('giro', 'balanceo', 'cabeceo', 'rodilla', 'tobillo'):
            d = np.array(J[f'{n}_{a}']['punto_mm'], float) * [1, -1, 1] - np.array(J[f'{n}_{b}']['punto_mm'], float)
            if np.abs(d).max() > 0.1: falla(f'la junta {n} no es simétrica: {d.round(2).tolist()} mm entre izquierda y derecha')
    q = {c['cuerpo']: np.array(c['contorno_mm'], float) for c in r['choques'] if c['tipo'] == 'suela'}
    if len(q) == 2:
        a, b = q['pie_L'] * [1, -1], q['pie_R']; d = max(float(np.linalg.norm(u[:, None] - v[None], axis=2).min(1).max()) for u, v in ((a, b), (b, a)))
        if d > 0.01: falla(f'las suelas no son una el espejo de la otra: hay puntos a {d:.2f} mm')
    return dict(r=r, J=J, S=S, C=C, en=en, padres=padres, avisos=av, masa_g=m, origen=origen)


def procede(r):
    """Un robot «montado» trae de qué ficheros ha salido (las huellas las comprueba hace_robot.py, que es quien los tiene) y no se ha tocado a mano después."""
    p = r.get('procedencia') or {}; exige(p, 'un robot «montado» tiene que traer «procedencia»: de qué mallas, masas y topes sale, y el recibo del montaje entero')
    for k in ('mallas', 'masas', 'topes', 'montaje', 'huella_robot'): exige(p.get(k), f'procedencia: falta «{k}»')
    m = p['montaje']; exige(m.get('pasos') and m['pasos'] == m.get('limpios') and not m.get('sin_colocar'), f"procedencia: el recibo del montaje no está limpio: {m.get('limpios')} de {m.get('pasos')} pasos, sin colocar {m.get('sin_colocar')}")
    exige(p['huella_robot'] == huella(r), f"el fichero se ha cambiado después de hacerlo: su huella es {huella(r)} y dice {p['huella_robot']}. Cambiar las piezas y volver a correr hace_robot.py")


def bits(pares):
    """Quién choca con quién. Bit 0, el suelo; cada pareja de grupos gasta dos bits. {grupo: (contype, conaffinity)}"""
    t, k = {}, 1
    for a, b in pares:
        for x, y in ((a, b), (b, a)): t.setdefault(x, [0, 0])[0] |= 1 << k; t.setdefault(y, [0, 0])[1] |= 1 << k; k += 1
    exige(k < 31, 'demasiadas parejas en «chocan_entre_si»'); return t


def hace(D):
    r, J, C, en, padres = (D[k] for k in ('r', 'J', 'C', 'en', 'padres')); O = np.array(r['tronco_origen_mm'], float) / 1000; zs = r.get('suelo_z_mm', 0.0) / 1000
    raiz = ET.Element('mujoco', model=r['nombre']); ET.SubElement(raiz, 'compiler', angle='radian', autolimits='true', inertiafromgeom='false', boundmass='1e-7', boundinertia='1e-12')
    v = ET.SubElement(ET.SubElement(raiz, 'default'), 'default', {'class': 'visual'}); ET.SubElement(v, 'geom', contype='0', conaffinity='0', group='2', rgba='.35 .55 .45 1')
    mallas = ET.SubElement(raiz, 'asset'); mundo = ET.SubElement(raiz, 'worldbody'); G = bits(r['chocan_entre_si']); info = {}
    formas, puntos, vis = ({c: [x for x in r.get(k, []) if en(x['cuerpo']) == c] for c in CUERPO} for k in ('choques', 'puntos_bajos', 'dibujo'))
    suelas = {}
    for c in r['choques']:
        exige(c['grupo'] in G, f"choque {c['nombre']}: el grupo «{c['grupo']}» no sale en «chocan_entre_si»")
        if c['tipo'] == 'suela': exige(c['cuerpo'] in ('pie_L', 'pie_R') and c['cuerpo'] not in suelas, 'una suela por pie'); suelas[c['cuerpo']] = c
    exige(len(suelas) == 2, 'faltan las suelas'); hijos = {}
    for n in JUNTA: hijos.setdefault(padres[JUNTA[n][3]], []).append(n)

    def pon(el, c, o):
        if C[c]: m, cc, I = suma(C[c])
        else: m, cc, I = 1e-4, o, np.eye(3) * 1e-8
        ET.SubElement(el, 'inertial', pos=f(cc - o), mass=f(m), fullinertia=f([I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]]))
        for x in formas[c]:
            ct, ca = G[x['grupo']]; k = dict(group='3', rgba='.4 .6 .5 1')
            if x['tipo'] == 'suela':
                lado = 'left' if c == 'pie_L' else 'right'; q = np.array(x['contorno_mm'], float) / 1000; z0 = x.get('z_mm', 0.0) / 1000; alto = x['alto_mm'] / 1000
                exige(abs(z0 - zs) < 5e-5, f"suela {c}: está a z = {z0 * 1000} mm y el suelo a {zs * 1000}")
                ET.SubElement(mallas, 'mesh', name=f'suela_{c}', vertex=f(np.array([[a - o[0], b - o[1], z - o[2]] for z in (z0, z0 + alto) for a, b in q]).ravel()))
                ET.SubElement(el, 'geom', name=f'{lado}_foot_collision', type='mesh', mesh=f'suela_{c}', contype=str(1 | ct), conaffinity=str(1 | ca), group='3', rgba='.2 .2 .2 1'); info[f'{lado}_foot_collision'] = [1 | ct, 1 | ca]
                centro = (q[:, 0].min() + q[:, 0].max()) / 2; ET.SubElement(el, 'site', name=f'{lado}_foot', pos=f([centro - o[0], 0, zs - o[2]]), group='3')
            elif x['tipo'] == 'caja':
                lo, hi = (np.array(x[k_], float) / 1000 for k_ in ('min_mm', 'max_mm')); exige((hi > lo).all(), f"choque {x['nombre']}: min y max cruzados")
                ET.SubElement(el, 'geom', name=x['nombre'], type='box', pos=f((lo + hi) / 2 - o), size=f((hi - lo) / 2), contype=str(ct), conaffinity=str(ca), **k)
            elif x['tipo'] == 'convexo':
                ET.SubElement(mallas, 'mesh', name=f"choque_{x['nombre']}", vertex=f((np.array(x['puntos_mm'], float) / 1000 - o).ravel()))
                ET.SubElement(el, 'geom', name=x['nombre'], type='mesh', mesh=f"choque_{x['nombre']}", contype=str(ct), conaffinity=str(ca), **k)
            else: exige(False, f"choque {x['nombre']}: tipo «{x['tipo']}» (vale suela, caja o convexo)")
        for x in vis[c]:
            lo, hi = (np.array(x[k_], float) / 1000 for k_ in ('min_mm', 'max_mm')); ET.SubElement(el, 'geom', {'class': 'visual'}, name=x['nombre'], type='box', pos=f((lo + hi) / 2 - o), size=f((hi - lo) / 2))
        for x in puntos[c]: ET.SubElement(el, 'site', name=f"roza_{x['nombre']}", pos=f(np.array(x['punto_mm'], float) / 1000 - o), group='4')
        for n in hijos.get(c, []):
            on, s, e, h = JUNTA[n]; p = np.array(J[n]['punto_mm'], float) / 1000; t = np.radians(J[n]['tope_grados']); t = t if s > 0 else -t[::-1]
            b = ET.SubElement(el, 'body', name=CUERPO[h], pos=f(p - o)); ET.SubElement(b, 'joint', name=on, type='hinge', axis=f(EJE[e] * s), range=f(t), armature='0.0018'); pon(b, h, p)

    t = ET.SubElement(mundo, 'body', name='trunk_base', pos=f(O)); ET.SubElement(t, 'freejoint', name='trunk_base_freejoint'); ET.SubElement(t, 'site', name='imu', pos=f(np.array(r['imu_mm'], float) / 1000 - O), group='3')
    pon(t, 'torso', O); raiz.append(ET.fromstring(SENSORES)); ET.indent(raiz); return ET.tostring(raiz, encoding='unicode'), info


def de_pie(D, m, flex):
    """Dos pies planos, tronco derecho, rodilla a `flex` grados y el centro de masas sobre el centro de la suela. Devuelve ángulos (nombres del MJCF) y altura del tronco."""
    from scipy.optimize import brentq
    P = {n: np.array(D['J'][n]['punto_mm'], float) / 1000 for n in JUNTA}; O = np.array(D['r']['tronco_origen_mm'], float) / 1000; zs = D['r'].get('suelo_z_mm', 0.0) / 1000
    u, v = P['rodilla_L'] - P['cabeceo_L'], P['tobillo_L'] - P['rodilla_L']; L1, L2 = np.hypot(u[0], u[2]), np.hypot(v[0], v[2])
    a1, a2 = math.atan2(u[0], -u[2]), math.atan2(v[0], -v[2]); F = math.radians(flex); largo = math.sqrt(L1 * L1 + L2 * L2 + 2 * L1 * L2 * math.cos(F)); d = mujoco.MjData(m)
    q = np.array(next(c for c in D['r']['choques'] if c['tipo'] == 'suela' and c['cuerpo'] == 'pie_L')['contorno_mm'], float) / 1000; meta = (q[:, 0].min() + q[:, 0].max()) / 2 - P['tobillo_L'][0]

    def pon(dx):                                                               # dx: del eje de cabeceo al del tobillo, en x
        dz = -math.sqrt(largo * largo - dx * dx); p1 = math.atan2(dx, -dz) - math.atan2(L2 * math.sin(F), L1 + L2 * math.cos(F)); q1 = a1 - p1; q2 = a2 - (p1 + F) - q1
        d.qpos[:] = 0; d.qpos[3] = 1; d.qpos[2] = (P['tobillo_L'][2] - zs) - dz - (P['cabeceo_L'][2] - O[2]); d.qpos[0] = -dx - (P['cabeceo_L'][0] - O[0])
        for s in 'LR':
            for n, x in (('cabeceo', q1), ('rodilla', q2), ('tobillo', -(q1 + q2))): on, sg, *_ = JUNTA[f'{n}_{s}']; d.qpos[m.joint(on).qposadr[0]] = sg * x
        mujoco.mj_forward(m, d); return d.subtree_com[1][0] - meta
    pon(brentq(pon, -.95 * largo, .95 * largo, xtol=1e-9)); return {v[0]: float(d.qpos[m.joint(v[0]).qposadr[0]]) for v in JUNTA.values()}, float(d.qpos[2]), d, math.degrees(a2 - a1)


def genera(ruta, destino):
    D = lee(ruta); r = D['r']; xml, choque = hace(D); os.makedirs(destino, exist_ok=True); n = os.path.splitext(os.path.basename(ruta))[0]; x = f'{destino}/{n}.xml'; open(x, 'w').write(xml); m = mujoco.MjModel.from_xml_path(x)
    exige([m.joint(i).name for i in range(1, m.njnt)] == [v[0] for v in JUNTA.values()], 'el orden de las juntas no es el de la política'); av = D['avisos']
    a, z, d, reposo = de_pie(D, m, r.get('flexion_de_pie_grados', 40.0)); exige(d.ncon == 0, f'de pie ya se tocan {d.ncon} puntos: ' + ', '.join(f'{m.geom(c.geom1).name}–{m.geom(c.geom2).name}' for c in d.contact[:4]))
    for i in range(1, m.njnt):
        q = d.qpos[m.jnt_qposadr[i]]; lo, hi = m.jnt_range[i]
        if not lo + .05 < q < hi - .05: av.append(f'{m.joint(i).name}: de pie queda a menos de 3° de su tope')
    bajo = min((float(d.site_xpos[i][2]) * 1000 - r.get('suelo_z_mm', 0.0), m.site(i).name) for i in range(m.nsite) if m.site(i).name.startswith('roza_')); exige(bajo[0] > 0, f'de pie, {bajo[1]} queda {bajo[0]:.1f} mm bajo el suelo')
    inf = dict(nombre=r['nombre'], estado=r['estado'], huella_robot=huella(r), xml=os.path.basename(x), masa_g=round(float(m.body_mass.sum() * 1000), 1), masa_por_origen_g={k: round(v, 1) for k, v in sorted(D['origen'].items())}, postura={k: round(v, 5) for k, v in a.items()}, z_tronco=round(z, 5),
               flexion_en_reposo_grados=round(reposo, 1), centro_masas_de_pie_mm=[round(float(c) * 1000, 2) for c in d.subtree_com[1]], suelas_choque=choque, motores={JUNTA[k][0]: MOTORES[D['S'][k]['modelo']] for k in JUNTA},
               punto_mas_bajo_de_pie_mm=[round(bajo[0], 1), bajo[1]], varia=varia(D), avisos=av)
    json.dump(inf, open(f'{destino}/{n}.json', 'w'), indent=1, ensure_ascii=False)
    if r.get('suela_curva'): import suela_curva; suela_curva.pon(x, f'{destino}/{n}.json', r); inf = json.load(open(f'{destino}/{n}.json'))
    return inf


if __name__ == '__main__':
    if len(sys.argv) != 3: raise SystemExit(__doc__)
    print(json.dumps(genera(*sys.argv[1:]), indent=1, ensure_ascii=False))
