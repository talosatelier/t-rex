#!/usr/bin/env python3
"""Nada de otro robot se da por bueno: ni una medida, ni una política a medias, ni la de partida; y el criterio de plan.json se aplica entero. No usa tarjeta ni simula nada (unos segundos).
Nace de un fallo real (22-12-2026): con seis medidas de otro robot en la salida, `corre.py entrena` no medía nada y decía «CUMPLE».

  python prueba_origen.py
"""
import copy, json, os, shutil, subprocess, sys, tempfile
import robot_a_mjcf as G
AQUI = os.path.dirname(os.path.abspath(__file__)); bien = True


def ok(c, t):
    global bien; bien &= bool(c); print('BIEN' if c else 'MAL ', t, flush=True)


def corre(S, plan, *mas):
    """corre.py con una salida y un plan de prueba, y sin tiempo (--horas 0): comprueba, no lanza nada y aplica el criterio."""
    r = subprocess.run([sys.executable, 'corre.py', 'entrena', '--horas', '0', '--vale-previsto', *mas], cwd=AQUI, env=dict(os.environ, SALIDA=S, PLAN=plan, APARATO='cpu'), capture_output=True, text=True); return r.returncode, r.stdout + r.stderr


def medida(h, sha, caen=0.0, cumple=95.0, ordenes=('0.00', '0.10', '0.15', '0.18')):
    return dict(huella_robot=h, politica_sha=sha, todo_caidas_pct=caen, todo_arranques=160, xl330='x', por_orden={o: dict(cumple_pct=cumple, altura_pct_p5=95, inclinacion_deg_p50_p95=[1, 3], vx_m_s=0, caidas_pct=caen, juntas=dict(knee=dict(empuja_tope_pct=0, pegada_tope_pct=0, golpes_pared_min=0, pasa_tope_deg_p99_max=[-9, -9], toca_limite_pct=0)), paso=dict(alza_pie_mm_p10_p50=[8, 10]), por_robot=[dict(cae=False, vx=float(o), vy=0, giro=0, altura_pct_p5=95, inclinacion_p95=3)]) for o in ordenes})


PLAN = json.load(open(f'{AQUI}/plan.json')); H = G.huella(json.load(open(f'{AQUI}/robots/robot_previsto.json')))
with tempfile.TemporaryDirectory() as t:
    P = copy.deepcopy(PLAN); P['casos'] = {'c': dict(PLAN['casos']['previsto_5V'])}; P['prueba'].update(caso='c', caso_si_no_hay_montado='c'); C = P['corridas'] = [dict(nombre='una', caso='c', desde='D.pt', mas=0, desde_otro_robot=True)]; plan = f'{t}/plan.json'
    def escribe(): json.dump(P, open(plan, 'w'))
    def salida(**m):
        S = f'{t}/s'; shutil.rmtree(S, ignore_errors=True); os.makedirs(f'{S}/evaluaciones'); [json.dump(x, open(f'{S}/evaluaciones/una_{k}.json', 'w')) for k, x in m.items()]; return S
    escribe(); buenas = {m: medida(H, 'x') for m in PLAN['medidas']}
    k, s = corre(salida(**buenas), plan); ok(k == 0 and 'una CUMPLE' in s, 'control: con medidas de este robot, buenas, dice CUMPLE' + ('' if k == 0 else f': {s[-600:]}'))
    k, s = corre(salida(**{**buenas, 'calor': medida('0123456789abcdef', 'x')}), plan); ok(k != 0 and 'medida de otro robot' in s and 'CUMPLE' not in s, 'una medida de otro robot para todo')
    m = medida(H, 'x'); del m['huella_robot']; k, s = corre(salida(**{**buenas, 'llano': m}), plan); ok(k != 0 and 'medida de otro robot' in s, 'una medida que no dice de qué robot es, también')
    for que, x in (('caen_pct', dict(caen=5.6)), ('velocidad', dict(cumple=79.9)), ('orden sin medir', dict(ordenes=('0.10',)))):
        for e in PLAN['exige']:
            if (que == 'caen_pct') != ('caen_pct_max' in e) and que == 'caen_pct' or que != 'caen_pct' and 'ordenes' not in e: continue
            k, s = corre(salida(**{**buenas, e['medida']: medida(H, 'x', **x)}), plan); ok(k == 0 and 'una CUMPLE' not in s and ('sin medir entero' if que == 'orden sin medir' else 'NO CUMPLE') in s, f"el criterio mira {e['medida']}: {que}")
    b = dict(buenas); del b['pesimista']; k, s = corre(salida(**b), plan); ok('una CUMPLE' not in s and 'falta medir pesimista' in s, 'sin la medida pesimista no se cumple')
    C[0]['desde_otro_robot'] = False; escribe(); k, s = corre(salida(), plan); ok(k != 0 and 'se entrenó con otro robot' in s, 'partir de la política de otro robot sin decirlo, para'); C[0]['desde_otro_robot'] = True; C[0]['mas'] = 5; escribe()
    def a_medias(o): S = salida(); d = f'{S}/politicas/una'; os.makedirs(d); shutil.copy(f'{AQUI}/politicas/D.pt', f'{d}/model_9.pt'); o is None or json.dump(o, open(f'{d}/robot.json', 'w')); return S
    import origen as O; d = O.sha(f'{AQUI}/politicas/D.pt')
    k, s = corre(a_medias(dict(huella_robot=H, desde='D.pt', desde_sha=d)), plan); ok(k == 0, 'control: una política a medias de este robot no estorba' + ('' if k == 0 else f': {s[-600:]}'))
    for que, o, x in (('de otro robot', dict(huella_robot='0123456789abcdef', desde_sha=d), 'es de otro robot'), ('que no dice de qué robot es', None, 'es de otro robot'), ('que partía de otra política', dict(huella_robot=H, desde='F5.pt', desde_sha='x'), 'partía de otra política')):
        S = a_medias(o); k, s = corre(S, plan); ok(k != 0 and x in s, f'una política a medias {que}: corre.py para')
        if que != 'de otro robot': continue                                    # entrena.py llama a la misma función; arrancar torch otra vez no prueba nada nuevo
        r = subprocess.run([sys.executable, 'entrena.py', 'c', '--nombre', 'una', '--desde', f'{AQUI}/politicas/D.pt', '--mas', '5', '--sigue'], cwd=AQUI, env=dict(os.environ, SALIDA=S, PLAN=plan, APARATO='cpu'), capture_output=True, text=True); ok(r.returncode != 0 and x in r.stdout + r.stderr, f'una política a medias {que}: entrena.py --sigue para')
    x = json.load(open(f'{AQUI}/robots/robot_previsto.json')); h0 = G.huella(x); y = copy.deepcopy(x); y.update(nombre='otro', nota='otra', estado='montado'); ok(G.huella(y) == h0, 'la huella no cambia con el nombre, la nota ni el estado')
    def cambia(f): y = copy.deepcopy(x); f(y); return G.huella(y) != h0
    ok(all(map(cambia, (lambda y: y['piezas'][0].update(masa_g=y['piezas'][0]['masa_g'] + .01), lambda y: y['juntas'][3]['tope_grados'].__setitem__(0, -50), lambda y: y['choques'][0]['contorno_mm'][0].__setitem__(0, 0), lambda y: y['chocan_entre_si'].append(['pata_L', 'torso']), lambda y: y['imu_mm'].__setitem__(2, 0)))), 'la huella cambia con una masa, un tope, una forma, una pareja de choque o el sitio del sensor')
print('TODO BIEN' if bien else 'HAY FALLOS'); sys.exit(0 if bien else 1)
