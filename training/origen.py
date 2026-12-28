"""De qué robot es cada política y cada medida. Sin esto, una salida de otro robot se daba por buena: `corre.py entrena` no medía nada y decía «CUMPLE» (REVISION.md, A2)."""
import hashlib, json, os
AQUI = os.path.dirname(os.path.abspath(__file__))


class OtroRobot(SystemExit): pass


def sha(p): return hashlib.sha256(open(p, 'rb').read()).hexdigest()[:16]


def de_politica(p):
    """{'huella_robot', …} de una política: robot.json de su carpeta (lo escribe entrena.py) o politicas/ORIGEN.json (las que trae el paquete, comprobando que es ese fichero)."""
    d, n = os.path.split(os.path.abspath(p))
    if os.path.exists(f'{d}/robot.json'): return json.load(open(f'{d}/robot.json'))
    o = json.load(open(f'{d}/ORIGEN.json')).get(n) if os.path.exists(f'{d}/ORIGEN.json') else None
    if o and o['sha'] != sha(p): raise OtroRobot(f'{p} no es la política que dice ORIGEN.json (huella {sha(p)}, dice {o["sha"]})')
    return o


def exige_politica(p, huella, otro=False):
    """Para si la política no se entrenó con este robot y no se ha dicho a propósito."""
    o = de_politica(p)
    if otro or (o and o.get('huella_robot') == huella): return o
    raise OtroRobot(f"{p} se entrenó con otro robot ({(o or {}).get('robot') or 'no dice cuál'}, huella {(o or {}).get('huella_robot')}; este es {huella}). Si es a propósito: «desde_otro_robot» en plan.json, o --otro-robot")


def exige_carpeta(d, huella, desde=None):
    """Para si en una carpeta de políticas a medias hay algo de otro robot, o que partía de otra política."""
    if not os.path.isdir(d) or not any(x.startswith('model_') for x in os.listdir(d)): return
    o = json.load(open(f'{d}/robot.json')) if os.path.exists(f'{d}/robot.json') else {}
    if o.get('huella_robot') != huella: raise OtroRobot(f"{d} es de otro robot (huella {o.get('huella_robot')}; este es {huella}): no se sigue. Usar una carpeta de SALIDA nueva")
    if not desde and o.get('desde_sha'): raise OtroRobot(f"{d} partía de {o.get('desde')} y esta corrida es desde cero: no se sigue. Usar una carpeta de SALIDA nueva")
    if desde and o.get('desde_sha') != sha(desde): raise OtroRobot(f"{d} partía de otra política ({o.get('desde')}): no se sigue. Usar una carpeta de SALIDA nueva")


def exige_medida(p, huella):
    if not os.path.exists(p): return
    h = json.load(open(p)).get('huella_robot')
    if h != huella: raise OtroRobot(f'{p} es una medida de otro robot (huella {h}; este es {huella}). Usar una carpeta de SALIDA nueva')
