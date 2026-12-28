#!/usr/bin/env python3
"""Entrena una corrida. Guarda en $SALIDA/politicas/<nombre>/model_*.pt cada 50 iteraciones; si se corta, --sigue continúa desde el último guardado.

  python entrena.py montado_5V --nombre relieve_D --desde politicas/D.pt --mas 600 --relieve 0,1,2,3 --cada 100 [--sigue]

--desde: pesos, normalizador, optimizador y contador de las rampas de esa política (sigue donde estaba); el ruido de exploración sube como poco a --ruido-min (0,3).
--mas: iteraciones que se añaden a las que ya traía --desde. Con --sigue la meta no cambia: se hacen solo las que falten, y para si lo guardado es de otro robot o partía de otra política.
En la carpeta queda robot.json: de qué robot es la política.
"""
import argparse, glob, json, os, re, sys
from dataclasses import asdict
from pathlib import Path
a = argparse.ArgumentParser(); a.add_argument('caso'); a.add_argument('--nombre'); a.add_argument('--mas', type=int, default=600); a.add_argument('--entornos', type=int, default=4096); a.add_argument('--desde'); a.add_argument('--semilla', type=int, default=42)
a.add_argument('--relieve', help='mm de cada escalón, p. ej. 0,1,2,3: suelo irregular por fases'); a.add_argument('--cada', type=int, default=100, help='iteraciones entre escalones'); a.add_argument('--relieve-desde', type=int, default=0, help='iteración en la que se abre el primer escalón; antes, llano'); a.add_argument('--rampa-tarde', type=int, default=0, help='iteraciones que se atrasan las subidas del castigo por órdenes bruscas desde la 500'); a.add_argument('--todo-tarde', type=int, default=0, help='iteraciones que se atrasan todas las subidas desde la 500'); a.add_argument('--ayuda-paso', type=int, default=0, help='iteración hasta la que se premia el doble levantar un pie y apenas se castiga rondar el tope'); a.add_argument('--cabeza-lado', default='', help='castigo al giro y ladeo de la cabeza: iteración:peso,…'); a.add_argument('--vel-std2', default='', help='ancho (std²) del premio de velocidad por fases: iteración:std²,… (absolutas)'); a.add_argument('--relieve-en', default='', help='iteración absoluta en la que se abre cada escalón, en vez de --relieve-desde y --cada'); a.add_argument('--relieve-parte', default='', help='parte de los robots en baches con cada escalón abierto: 0.25,0.35,0.5')
a.add_argument('--vel-media', type=float, default=0.0, help='el premio de velocidad mira la media de estos segundos, no el instante')
a.add_argument('--brusco-tope', type=float, default=0.0, help='el castigo por órdenes bruscas no pasa de este peso'); a.add_argument('--pisa-suave', default='', help='castigo a la velocidad con la que el pie toca el suelo: iteración:peso,… (absolutas)'); a.add_argument('--ruido-min', type=float, default=0.3, help='ruido de exploración que se pone, como poco, al partir de --desde'); a.add_argument('--guarda', type=int, default=50); a.add_argument('--sigue', action='store_true')
a = a.parse_args(); sys.argv = sys.argv[:1]
import torch
from mjlab.envs import ManagerBasedRlEnv
from mjlab.rl import RslRlVecEnvWrapper
from mjlab.utils.os import dump_yaml
from mjlab.utils.torch import configure_torch_backends
from mjlab_microduck.tasks import MicroduckOnPolicyRunner
from tarea import CASOS, RECETA, SALIDA, ancho_velocidad, atrasa, ayuda_paso, brusco_tope, castiga_cabeza, datos, fases_de, hace_cfg, hace_rl, pisa_suave, pon_relieve, todo_tarde, velocidad_media
import origen as O
D = os.environ.get('APARATO', 'cuda:0'); n = a.nombre or a.caso; destino = f'{SALIDA}/politicas/{n}'; os.makedirs(destino, exist_ok=True)
lee = lambda p: torch.load(p, map_location='cpu', weights_only=False)


def ultimo():
    """El último guardado que se puede leer (el corte pudo dejar uno a medias)."""
    for p in sorted(glob.glob(f'{destino}/model_*.pt'), key=lambda p: -int(re.findall(r'\d+', os.path.basename(p))[0])):
        try: return p, lee(p)['iter']
        except Exception as e: print(f'[andar] {p} no se puede leer ({type(e).__name__}): miro el anterior', flush=True)
    return None, None


H = datos(a.caso)[0]['huella_robot']; O.exige_carpeta(destino, H, a.desde)      # con o sin --sigue: guardar encima de otro robot también mezcla
inicio = lee(a.desde)['iter'] if a.desde else -1; meta = inicio + a.mas; p, it = ultimo() if a.sigue else (None, None)
if it is not None and it >= meta: print(f'[andar] {n} ya estaba acabado en la iteración {it}\n[andar] FIN', flush=True); sys.exit(0)
configure_torch_backends(); print(f'[andar] corrida {n}, caso {a.caso}: {CASOS[a.caso]} RECETA {RECETA}\n[andar] parte de {p or a.desde or "cero"}, meta: iteración {meta}, relieve {a.relieve}', flush=True)
cfg = hace_cfg(a.caso, a.entornos); atrasa(cfg, a.rampa_tarde); todo_tarde(cfg, a.todo_tarde); ayuda_paso(cfg, a.ayuda_paso); castiga_cabeza(cfg, [(int(x), float(y)) for x, y in (z.split(':') for z in a.cabeza_lado.split(',') if z)]); ancho_velocidad(cfg, a.vel_std2 and fases_de(a.vel_std2)); velocidad_media(cfg, a.vel_media); brusco_tope(cfg, a.brusco_tope); pisa_suave(cfg, a.pisa_suave and fases_de(a.pisa_suave)); cfg.seed = a.semilla; rl = hace_rl(n, a.mas, a.semilla); rl.save_interval = a.guarda
if a.relieve: pon_relieve(cfg, [float(x) for x in a.relieve.split(',')], inicio + 1 + a.relieve_desde, a.cada, en=[int(x) for x in a.relieve_en.split(',')] if a.relieve_en else None, parte=[float(x) for x in a.relieve_parte.split(',')] if a.relieve_parte else None)
o = O.de_politica(a.desde) if a.desde else None; json.dump(dict(huella_robot=H, robot=CASOS[a.caso]['robot'], caso=a.caso, motor=CASOS[a.caso].get('xl330', 'm6'), desde=os.path.basename(a.desde) if a.desde else None, desde_sha=O.sha(a.desde) if a.desde else None, desde_robot=o and (o.get('huella_robot') or o.get('robot'))), open(f'{destino}/robot.json', 'w'), indent=1, ensure_ascii=False)
env = RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg=cfg, device=D)); d = asdict(rl); dump_yaml(Path(destino) / 'agent.yaml', d); dump_yaml(Path(destino) / 'env.yaml', asdict(cfg)); r = MicroduckOnPolicyRunner(env, d, destino, D)
if p or a.desde:
    r.load(p or a.desde, map_location=D); r.current_learning_iteration += 1    # la guardada ya está hecha
    if not p:
        with torch.no_grad():
            for k, x in r.alg.get_policy().named_parameters():
                if 'std' in k: antes = float(x.mean()); x.clamp_(min=a.ruido_min); print(f'[andar] ruido de exploración: traía {antes:.3f} de media, empieza en {float(x.mean()):.3f}', flush=True)
faltan = meta - r.current_learning_iteration + 1; print(f'[andar] iteración {r.current_learning_iteration}, faltan {faltan}, contador de pasos {env.unwrapped.common_step_counter}', flush=True)
r.learn(num_learning_iterations=faltan, init_at_random_ep_len=True)
if D.startswith('cuda'): print(f'[andar] memoria máxima de torch {torch.cuda.max_memory_allocated() / 2**20:.0f} MiB', flush=True)
env.close(); print('[andar] FIN', flush=True)
