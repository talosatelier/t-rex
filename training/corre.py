#!/usr/bin/env python3
"""Dirige las corridas de plan.json: una por tarjeta, y cada una se mide al acabar.

  python corre.py prueba   [--tarjetas 2]                  s/iteración y memoria con 2048 y 4096 robots, en llano y con relieve. No entrena nada que sirva.
  python corre.py entrena  [--tarjetas 2] [--horas 10.5] [--entornos 4096] [--anterior /kaggle/input/...]

Se puede cortar y relanzar: lo acabado no se repite y lo empezado sigue desde su último guardado. `entrena` exige un robot con "estado": "montado",
y para antes de empezar si en la salida hay políticas o medidas de otro robot (origen.py).
Con APARATO=cpu no usa tarjeta (solo para probar el paquete). Salida: $SALIDA/{politicas,evaluaciones,registros,modelos,estado.json,resumen.json}.
"""
import argparse, glob, json, os, re, shutil, statistics, subprocess, sys, threading, time
import origen as O, robot_a_mjcf as G
AQUI = os.path.dirname(os.path.abspath(__file__)); os.environ.setdefault('SALIDA', f'{AQUI}/salida'); SALIDA = os.environ['SALIDA']; CPU = os.environ.get('APARATO') == 'cpu'
a = argparse.ArgumentParser(); a.add_argument('modo', choices=('prueba', 'entrena')); a.add_argument('--tarjetas', type=int, default=1); a.add_argument('--horas', type=float, default=10.5); a.add_argument('--entornos', type=int, default=4096)
a.add_argument('--anterior', help='carpeta con la salida de una sesión anterior'); a.add_argument('--solo', help='nombres de corridas, separados por comas'); a.add_argument('--sesion', type=int, help='solo las corridas de esa sesión («sesion» en plan.json)'); a.add_argument('--mas', type=int, help='iteraciones, en vez de las del plan (para probar)')
a.add_argument('--medidas', help='solo estas medidas'); a.add_argument('--por', type=int, help='arranques por orden, en vez de los del plan (para probar)'); a.add_argument('--segundos', type=float); a.add_argument('--hasta-mira', action='store_true', help='cada corrida para tras su primera medida («mira»); la próxima sesión sigue'); a.add_argument('--sigue-igual', default='', help='corridas que siguen aunque la primera medida diga que no, decidido a mano'); a.add_argument('--vale-previsto', action='store_true', help='deja usar un robot «previsto»; solo para probar el paquete'); a = a.parse_args()
PLAN = json.load(open(os.environ.get('PLAN', f'{AQUI}/plan.json'))); T0 = time.time(); FIN = T0 + a.horas * 3600; candado = threading.Lock(); estado = {}; HUELLA = {}      # HUELLA: {caso: la del robot de hoy}
for c in ('politicas', 'evaluaciones', 'registros', 'modelos'): os.makedirs(f'{SALIDA}/{c}', exist_ok=True)


def di(*t): print(f'[{(time.time() - T0) / 3600:5.2f} h]', *t, flush=True)


def apunta(n, **k):
    with candado:
        estado.setdefault(n, {}).update(k); t = f'{SALIDA}/estado.json.parcial'; json.dump(estado, open(t, 'w'), indent=1, ensure_ascii=False); os.replace(t, f'{SALIDA}/estado.json')


def prepara(casos):
    """Genera el MJCF de cada robot que se va a usar y dice qué robot es."""
    for f in sorted({PLAN['casos'][c]['robot'] for c in casos}, key=str):
        p = f'{AQUI}/robots/{f}'
        if not os.path.exists(p): raise SystemExit(f'falta robots/{f}: no se entrena hasta tener el robot montado (formato en FORMATO-ROBOT.md)')
        i = G.genera(p, f'{SALIDA}/modelos'); HUELLA.update({c: i['huella_robot'] for c in casos if PLAN['casos'][c]['robot'] == f}); di(f"robot {f}: {i['nombre']} ({i['estado']}), huella {i['huella_robot']}, {i['masa_g']} g", i['masa_por_origen_g'], 'motores', sorted(set(i['motores'].values())))
        for v in i['avisos']: di('  AVISO', v)
        if a.modo == 'entrena' and i['estado'] != 'montado' and not a.vale_previsto: raise SystemExit(f'robots/{f} es un robot previsto, no montado: no se entrena con él')


def elige(C, sesion=None, solo=None):
    """Las corridas de esta sesión. Dos con el mismo nombre escribirían en la misma carpeta: si quedan (falta decir la sesión), para."""
    C = [c for c in C if (sesion is None or c.get('sesion') == sesion) and (not solo or c['nombre'] in solo.split(','))]; n = [c['nombre'] for c in C]
    if not C or len(set(n)) != len(n): raise SystemExit(f'NO SIGO: con --sesion {sesion} y --solo {solo} quedan las corridas {n}')
    return C


def ultima(n):
    p = glob.glob(f'{SALIDA}/politicas/{n}/model_*.pt'); return max(p, key=lambda p: int(re.findall(r'\d+', os.path.basename(p))[0])) if p else None


def comprueba(C):
    """Antes de gastar tarjeta, y en el hilo principal para que pare todo: nada de lo que hay en la salida es de otro robot, y las políticas de partida que lo son lo dicen."""
    for c in C:
        h = HUELLA[c['caso']]; d = c['desde'] and f"{AQUI}/politicas/{c['desde']}"; d and O.exige_politica(d, h, c.get('desde_otro_robot', False)); O.exige_carpeta(f"{SALIDA}/politicas/{c['nombre']}", h, d)
        for m in PLAN['medidas']: O.exige_medida(f"{SALIDA}/evaluaciones/{c['nombre']}_{m}.json", h)


def lanza(tarjeta, registro, *orden, vigila=None, hasta=None):
    """Corre un guion en su tarjeta. Devuelve (código de salida o None si se acabó el tiempo, segundos)."""
    e = dict(os.environ, SALIDA=SALIDA, PYTHONUNBUFFERED='1', WANDB_MODE='disabled', OMP_NUM_THREADS='2', WARP_CACHE_PATH=f"{os.environ.get('WARP_CACHE_PATH', '/tmp/cache_warp')}_{tarjeta}")
    e['CUDA_VISIBLE_DEVICES'] = '' if CPU else str(tarjeta); t = time.time()
    with open(registro, 'a') as f:
        p = subprocess.Popen([sys.executable, *map(str, orden)], cwd=AQUI, env=e, stdout=f, stderr=subprocess.STDOUT)
        while p.poll() is None:
            if time.time() > (hasta or FIN): p.terminate(); p.wait(60); return None, time.time() - t
            if vigila: vigila(tarjeta)
            time.sleep(1)
    return p.returncode, time.time() - t


def cola(r): return ''.join(open(r, errors='replace').readlines()[-12:])


def mide(tarjeta, n, caso, politica, otro=False):
    for m, args in PLAN['medidas'].items():
        if a.medidas and m not in a.medidas.split(','): continue
        s = f'{n}_{m}'
        e = f'{SALIDA}/evaluaciones/{s}.json'; O.exige_medida(e, HUELLA[caso])
        if os.path.exists(e) and json.load(open(e)).get('politica_sha') == O.sha(politica): continue      # ya medida, y con esta misma política
        extra = [*(['--otro-robot'] if otro else []), *(['--por', a.por] if a.por else []), *(['--segundos', a.segundos] if a.segundos else [])]; r = f'{SALIDA}/registros/mide_{s}.log'; c, t = lanza(tarjeta, r, 'evalua.py', caso, politica, '--nombre', s, *args.split(), *extra)
        if c is None: return di(n, 'sin tiempo para medir', m)
        apunta(n, **{f'mide_{m}': 'hecha' if c == 0 else f'falla ({c})'}); di(n, m, f'{t:.0f} s', '' if c == 0 else 'FALLA\n' + cola(r))
        if c == 0: print(''.join(x for x in open(r) if x.startswith('[eval]')), end='', flush=True)


def hito(tarjeta, n, c, pol, clave):
    """Medida intermedia de una corrida («pronto» o «corta» de plan.json). True o False; None si no se pudo medir."""
    s = f'{n}_{clave}'; e = f'{SALIDA}/evaluaciones/{s}.json'; O.exige_medida(e, HUELLA[c['caso']])
    if not os.path.exists(e):
        k, t = lanza(tarjeta, f'{SALIDA}/registros/mide_{s}.log', 'evalua.py', c['caso'], pol, '--nombre', s, *PLAN[clave]['medida'].split())
        if k != 0: di(n, f'medida «{clave}»:', 'sin tiempo' if k is None else 'FALLA\n' + cola(f'{SALIDA}/registros/mide_{s}.log')); return None
    r, porque = juzga({clave: json.load(open(e))}, PLAN[clave]['exige']); di(n, f'medida «{clave}»:', 'bien' if r else 'NO: ' + '; '.join(porque), '· vaivén de cabeza a 0,15 [mediana, peor]:', vaiven(json.load(open(e)))); apunta(n, **{clave: r, f'{clave}_porque': porque}); return r


def corre(tarjeta, c):
    n = c['nombre']; pol = c['desde'] and f"{AQUI}/politicas/{c['desde']}"; mas = a.mas if a.mas and c['mas'] else c['mas']; r = f'{SALIDA}/registros/{n}.log'
    if mas:
        di(f'tarjeta {tarjeta}: {n} empieza'); apunta(n, entrena='en marcha', tarjeta=tarjeta)
        op = lambda its: ['entrena.py', c['caso'], '--nombre', n, *(['--desde', pol] if pol else []), '--mas', its, '--entornos', a.entornos, '--semilla', c.get('semilla', 42), *(['--rampa-tarde', c['rampa_tarde']] if c.get('rampa_tarde') else []), *(['--todo-tarde', c['todo_tarde']] if c.get('todo_tarde') else []), *(['--ayuda-paso', c['ayuda_paso']] if c.get('ayuda_paso') else []), *(['--cabeza-lado', ','.join(f'{i}:{p}' for i, p in c['cabeza_lado'])] if c.get('cabeza_lado') else []), *[x for k in ('vel_std2', 'vel_media', 'relieve_en', 'relieve_parte', 'brusco_tope', 'pisa_suave', 'ruido_min') if c.get(k) for x in ('--' + k.replace('_', '-'), c[k])], '--sigue', *(['--relieve', c['relieve'], '--relieve-desde', c.get('relieve_desde', 0), '--cada', c.get('cada', 100)] if c.get('relieve') else [])]; t0 = 0.0; fin = FIN - PLAN.get('reserva_h', 0) * 3600      # entrenar acaba antes que la sesión, para poder medir lo último guardado
        if not ultima(n) and (fin - time.time()) / 3600 < c.get('minimo_h', 0): apunta(n, entrena='no empieza: no queda tiempo para que sirva'); return di(n, estado[n]['entrena'])
        for its, clave in ((c.get('mira'), 'pronto'), (c.get('corta'), 'corta')):
            if not its or its >= mas: continue
            k, t = lanza(tarjeta, r, *op(its), hasta=fin) if not os.path.exists(f'{SALIDA}/evaluaciones/{n}_{clave}.json') else (0, 0.0); t0 += t
            if k: apunta(n, entrena=f'falla ({k})', horas=round(t0 / 3600, 2)); return di(n, estado[n]['entrena'], '\n' + cola(r))
            if k is None: break
            bien = hito(tarjeta, n, c, ultima(n), clave)      # «pronto» solo se apunta (24-12: 800 son pocas para decidir); «corta» para lo que no avanza nada
            if clave == 'pronto' and a.hasta_mira: apunta(n, entrena='primera medida hecha: sigue en la próxima sesión', horas=round(t0 / 3600, 2)); return
            if clave == 'corta' and bien is False:
                if n not in a.sigue_igual.split(','): apunta(n, entrena=f'parada en la {its}: no avanza', horas=round(t0 / 3600, 2)); return di(n, estado[n]['entrena'])
                apunta(n, sigue_igual='decidido a mano, con la medida en contra'); di(n, 'SIGUE aunque la medida dice que no: decidido a mano')
        k, t = lanza(tarjeta, r, *op(mas), hasta=fin); t += t0
        if k is None and ultima(n): apunta(n, entrena=f"cortada por tiempo: se mide {os.path.basename(ultima(n))}", horas=round(t / 3600, 2)); di(n, estado[n]['entrena']); return mide(tarjeta, n, c['caso'], ultima(n))
        apunta(n, entrena='hecha' if k == 0 else 'sin tiempo: sigue en la próxima sesión' if k is None else f'falla ({k})', horas=round(t / 3600, 2)); di(n, estado[n]['entrena'], f'{t / 60:.0f} min', '' if not k else '\n' + cola(r))
        if k != 0: return
        pol = ultima(n)
    mide(tarjeta, n, c['caso'], pol, otro=not mas and c.get('desde_otro_robot', False))


def reparte(trabajos, hace):
    """Una hebra por tarjeta; cada una coge el siguiente trabajo cuando acaba el suyo."""
    pend = list(trabajos)
    def obrero(g):
        while True:
            with candado:
                if not pend or time.time() > FIN: return
                x = pend.pop(0)
            try: hace(g, x)
            except (Exception, SystemExit) as e: di(f'tarjeta {g}: error {type(e).__name__}: {e}'); apunta(str(x.get('nombre', x)), error=str(e))
    h = [threading.Thread(target=obrero, args=(g,)) for g in range(a.tarjetas)]; [x.start() for x in h]; [x.join() for x in h]; return pend


def anda(x, o, r):
    """¿Este arranque, él solo, hace lo pedido? Sin caerse, de pie, derecho, recto y a su velocidad (o quieto si se le pide 0)."""
    if r.get('cae') or r.get('vx') is None: return False
    bien = abs(r['vx']) <= x['quieto_m_s_max'] if o == 0 else o * x['robot_velocidad_pct_min'] / 100 <= r['vx'] <= o + x['robot_de_mas_m_s_max']
    return bien and abs(r['vy']) <= x['robot_deriva_max'] and abs(r['giro']) <= x['robot_giro_max' if o else 'robot_giro_max_quieto'] and r['altura_pct_p5'] >= x['altura_pct_min'] and r['inclinacion_p95'] <= x['inclinacion_max']


def vaiven(e, o='0.15'):
    """{junta: [mediana, peor]}, en grados: lo que va y viene la cabeza a esa velocidad. Se dice y ordena; no suspende."""
    return ((e or {}).get('por_orden', {}).get(o) or {}).get('vaiven_cabeza_deg')


def ordena(s):
    """De mejor a peor: primero lo que cumple; luego, menos giro y ladeo de cabeza."""
    lado = lambda v: v['head_yaw'][0] + v['head_roll'][0] if v and 'head_yaw' in v and 'head_roll' in v else 1e9
    return sorted(s, key=lambda n: (s[n]['cumple_el_criterio'] is not True, lado(s[n].get('vaiven_cabeza_deg'))))


def juzga(medidas, exige=None):
    """Aplica «exige» de plan.json a {medida: resultado de evalua.py}. Devuelve (True, False o None si falta algo por medir, [por qué no])."""
    mal, falta = [], []
    for x in PLAN['exige'] if exige is None else exige:
        m = x['medida']; e = medidas.get(m)
        if e is None: falta.append(m); continue
        for o, b in [(o, b) for o, b in e['por_orden'].items() if 'caen_ordenes' not in x or float(o) in x['caen_ordenes']] if 'caen_pct_max' in x else ():      # orden por orden: todas las caídas a una sola velocidad no se diluyen en el total
            if b.get('caidas_pct') is None: falta.append(f'{m} a {o}: caídas')
            elif b['caidas_pct'] > x['caen_pct_max']: mal.append(f"{m}: a {o} m/s caen {b['caidas_pct']} %, y el tope es {x['caen_pct_max']}")
        for o in x.get('ordenes', []):
            b = e['por_orden'].get(f'{o:.2f}')
            if b is None: falta.append(f'{m} a {o}')
            elif 'velocidad_pct_min' in x and o > 0 and (b.get('cumple_pct') or 0) < x['velocidad_pct_min']: mal.append(f"{m}: a {o} m/s hace el {b.get('cumple_pct')} % de lo pedido, y el mínimo es {x['velocidad_pct_min']}")
        for o, b in [(o, b) for o, b in e['por_orden'].items() if 'caen_ordenes' not in x or float(o) in x['caen_ordenes']] if 'empuja_tope_pct_max' in x else ():
            for clave, que, tope in (('empuja_tope_pct', 'aprieta {} contra su tope', x['empuja_tope_pct_max']), ('pegada_tope_pct', 'lleva {} pegada a su tope', x['pegada_tope_pct_max']), ('golpes_pared_min', 'golpea con {} donde se tocan las piezas (veces por minuto)', x['golpes_pared_min_max']), ('pasa_tope_deg_p99_max', 'pasa del tope con {} (grados, percentil 99)', x['pasa_tope_deg_p99_max']), ('toca_limite_pct', 'lleva {} a su límite de fuerza', x['limite_pct_max']['parado' if float(o) == 0 else 'andando'])):
                v = {k: j[clave][0] if isinstance(j.get(clave), list) else j.get(clave) for k, j in (b.get('juntas') or {}).items() if clave != 'toca_limite_pct' or float(o) == 0 or not k.startswith(('neck', 'head'))}      # andando, la cabeza solo se enseña: el andar bueno ya la lleva al límite el 50-60 %
                if not v or None in v.values(): falta.append(f'{m} a {o}: {clave}')
                for k, p in v.items():
                    if p is not None and p > tope: mal.append(f"{m}: a {o} m/s {que.format(k)}: {p}{' % del tiempo' if clave.endswith('_pct') else ''}, y el máximo es {tope}")
        for o in x.get('de_pie', []):
            b = e['por_orden'].get(f'{o:.2f}')
            if b is None: falta.append(f'{m} a {o}'); continue
            alto, inc = b.get('altura_pct_p5'), (b.get('inclinacion_deg_p50_p95') or [None, None])[1]
            if alto is None or alto < x['altura_pct_min']: mal.append(f"{m}: a {o} m/s lleva el tronco al {alto} % de su altura de pie, y el mínimo es {x['altura_pct_min']}")
            if inc is None or inc > x['inclinacion_max']: mal.append(f"{m}: a {o} m/s se inclina {inc}°, y el tope es {x['inclinacion_max']}")
            if o == 0 and 'quieto_m_s_max' in x and (b.get('vx_m_s') is None or abs(b['vx_m_s']) > x['quieto_m_s_max']): mal.append(f"{m}: sin pedirle nada se mueve a {b.get('vx_m_s')} m/s, y el tope es {x['quieto_m_s_max']}")
            if 'de_mas_m_s_max' in x and o > 0 and (b.get('vx_m_s') or 0) > o + x['de_mas_m_s_max']: mal.append(f"{m}: a {o} m/s va a {b['vx_m_s']}, y como mucho puede pasarse {x['de_mas_m_s_max']}")
            if 'alza_mm_min' in x and o > 0 and ((b.get('paso') or {}).get('alza_pie_mm_p10_p50') or [None, None])[1] is None: mal.append(f'{m}: a {o} m/s no da pasos')
            elif 'alza_mm_min' in x and o > 0 and b['paso']['alza_pie_mm_p10_p50'][1] < x['alza_mm_min']: mal.append(f"{m}: a {o} m/s arrastra los pies: los levanta {b['paso']['alza_pie_mm_p10_p50'][1]} mm, y el mínimo es {x['alza_mm_min']}")
            if 'robots_pct_min' in x:
                R = b.get('por_robot') or []; pct = round(100 * sum(anda(x, o, r) for r in R) / len(R), 1) if R else 0.0
                if pct < x['robots_pct_min']: mal.append(f"{m}: a {o} m/s solo lo hace bien el {pct} % de los arranques, uno por uno, y el mínimo es {x['robots_pct_min']}")
    return (False if mal else None if falta else True), mal + [f'falta medir {f}' for f in falta]


def veredicto(C):
    """Aplica el criterio de plan.json a lo medido con el robot de hoy."""
    s = {}
    for c in C:
        n = c['nombre']; e = {m: json.load(open(p)) for m in PLAN['medidas'] if os.path.exists(p := f'{SALIDA}/evaluaciones/{n}_{m}.json')}; e = {m: x for m, x in e.items() if x.get('huella_robot') == HUELLA[c['caso']]}
        if not e: continue
        v = {m: dict(arranques=x['todo_arranques'], caen_pct=x['todo_caidas_pct'], motor=x['xl330'], velocidad_pct={k: b.get('cumple_pct') for k, b in x['por_orden'].items() if float(k) >= .1}, juntas={k: {n: {c: y.get(c) for c in ('pegada_tope_pct', 'golpes_pared_min', 'recorta_pct', 'toca_limite_pct', 'angulo_min_p1_p99_max') if isinstance(y.get(c), dict) or (y.get(c) or 0) >= 1} for n, y in (b.get('juntas') or {}).items() if any((y.get(c) or 0) >= 1 for c in ('pegada_tope_pct', 'recorta_pct', 'toca_limite_pct'))} for k, b in x['por_orden'].items()}, alza_mm={k: ((b.get('paso') or {}).get('alza_pie_mm_p10_p50') or [None, None])[1] for k, b in x['por_orden'].items()}, resbalon_m_s_p50_p95={k: (b.get('paso') or {}).get('resbalon_en_apoyo_m_s_p50_p95') for k, b in x['por_orden'].items()}) for m, x in e.items()}; r, porque = juzga(e); s[n] = dict(vaiven_cabeza_deg=vaiven(e.get('llano')), cumple_el_criterio=r, porque_no=porque, medidas=v)
    di('de mejor a peor:', [(n, s[n]['cumple_el_criterio'], s[n]['vaiven_cabeza_deg']) for n in ordena(s)]); json.dump(dict(mejor_primero=ordena(s), criterio=PLAN['criterio'], exige=PLAN['exige'], huella_robot=HUELLA, corridas=s, estado=estado), open(f'{SALIDA}/resumen.json', 'w'), indent=1, ensure_ascii=False)
    for n, r in s.items(): di(n, {True: 'CUMPLE', False: 'NO CUMPLE', None: 'sin medir entero'}[r['cumple_el_criterio']], '; '.join(r['porque_no']), {m: (f"{x['caen_pct']} % caen", x['velocidad_pct']) for m, x in r['medidas'].items()})


def prueba():
    P = PLAN['prueba']; caso = P['caso'] if os.path.exists(f"{AQUI}/robots/{PLAN['casos'][P['caso']]['robot']}") else P['caso_si_no_hay_montado']; prepara([caso]); its = a.mas or P['iteraciones']; filas = []; pico = {}
    def vigila(g):
        if CPU: return
        x = subprocess.run(['nvidia-smi', '-i', str(g), '--query-gpu=memory.used', '--format=csv,noheader,nounits'], capture_output=True, text=True).stdout.strip(); pico[g] = max(pico.get(g, 0), int(x or 0))
    def una(g, x):
        n = f"prueba_{x['entornos']}_{'relieve' if x['relieve'] else 'llano'}"; r = f'{SALIDA}/registros/{n}.log'; pico[g] = 0; shutil.rmtree(f'{SALIDA}/politicas/{n}', ignore_errors=True); open(r, 'w').close()
        k, t = lanza(g, r, 'entrena.py', caso, '--nombre', n, *(['--desde', f"{AQUI}/politicas/{P['desde']}"] if P.get('desde') else []), '--mas', its, '--entornos', x['entornos'], *(['--relieve', '0,1,2,3', '--cada', max(1, its // 4)] if x['relieve'] else []), vigila=vigila)
        s = [float(v) for v in re.findall(r'Iteration time: *([\d.]+)', re.sub(r'\x1b\[[0-9;]*m', '', open(r, errors='replace').read()))]; u = s[len(s) // 2:]
        f = dict(robots=x['entornos'], relieve=x['relieve'], tarjeta=g, sale=k, iteraciones=len(s), s_por_iteracion=round(statistics.median(u), 2) if u else None, arranque_s=round(t - sum(s)), memoria_max_MiB=pico[g]); filas.append(f); di(n, f, '' if k == 0 else '\n' + cola(r)); shutil.rmtree(f'{SALIDA}/politicas/{n}', ignore_errors=True)
    # con relieve primero: es la que manda; y con las dos tarjetas a la vez, como se va a entrenar
    reparte([dict(entornos=e, relieve=v) for e in ([a.entornos] if CPU else sorted(P['entornos'], reverse=True)) for v in (True, False)], una)
    tot = sum(c['mas'] for c in PLAN['corridas']); 
    for f in filas:
        if f['s_por_iteracion']: f['horas_para_600_iteraciones'] = round(600 * f['s_por_iteracion'] / 3600, 2)
    json.dump(dict(caso=caso, filas=filas, iteraciones_del_plan=tot), open(f'{SALIDA}/prueba.json', 'w'), indent=1); print(json.dumps(filas, indent=1)); sys.exit(any(f['sale'] != 0 for f in filas))


if __name__ == '__main__':
    if a.modo == 'prueba': prueba()
    C = elige(PLAN['corridas'], a.sesion, a.solo); di('sesión', a.sesion, [{k: c.get(k) for k in ('nombre', 'semilla', 'vel_media', 'mas')} for c in C])
    for c in C: c['caso'] = PLAN['prueba']['caso_si_no_hay_montado'] if a.vale_previsto and not os.path.exists(f"{AQUI}/robots/{PLAN['casos'][c['caso']]['robot']}") else c['caso']
    prepara({c['caso'] for c in C})
    if a.anterior:
        for s in ('politicas', 'evaluaciones', 'registros'):
            if os.path.isdir(f'{a.anterior}/{s}'): shutil.copytree(f'{a.anterior}/{s}', f'{SALIDA}/{s}', dirs_exist_ok=True); di('traigo de la sesión anterior', s, len(os.listdir(f'{SALIDA}/{s}')))
    comprueba(C); pend = reparte(C, corre); veredicto(C); di('ACABADO' if not pend else f"SIN TIEMPO: quedan {[c['nombre'] for c in pend]}")
