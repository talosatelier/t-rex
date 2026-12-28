"""Motor BAM con el límite de corriente de ENTRADA del firmware, que es lo que el servo mide y corta (motores/INFORME.md).

BAM solo trae límite de corriente de bobina (max_current). El puente reductor multiplica la corriente: I_entrada = d · I_bobina, con d el ciclo de trabajo.
Con I_bobina = (d·V − kt·ω)/R, la condición |I_entrada| ≤ L da la ventana de d (la misma fórmula de motores/guiones/par_util.py):
    d ≤ (kt·ω + √((kt·ω)² + 4·R·V·L)) / 2V        d ≥ (kt·ω − √((kt·ω)² + 4·R·V·L)) / 2V
Después se aplica el tope físico |d| ≤ 1 (la batería no da más).
MEZCLA (22-12-2026): el modelo m6 de BAM da un 26–40 % más par que la ficha del XL330 entre 19 y 94 rpm, y `modelos/xl330_curva.json` está ajustado a la ficha. No se sabe cuál acierta
(ningún servo medido), así que se entrena con los dos: cada robot lleva uno de ellos en todas sus juntas y durante todo el entrenamiento. Lo vigila prueba_azar.py.

Guarda en cada paso de física lo necesario para medir: ciclo pedido, ciclo dado, si tocó el límite de corriente o el de tensión, par de motor y tensión.
"""
from __future__ import annotations
import types
from dataclasses import dataclass
import torch
from bam.model import load_model
from mjlab_microduck.actuator import FrictionDRBamActuator, FrictionDRBamActuatorCfg


def ciclo_con_limite(pedido, dq, kt, R, vin, L):
    b = kt * dq; s = torch.sqrt(b * b + 4 * R * vin * L)
    return torch.clamp(pedido, (b - s) / (2 * vin), (b + s) / (2 * vin))


VARIAN = ('kt', 'R', 'friction_base', 'load_friction_motor')              # lo único que cambia entre m6 y xl330_curva; en lo demás, los modelos mezclados tienen que ser iguales


class MotorConLimite(FrictionDRBamActuator):
    def __init__(self, cfg, entity, target_ids, target_names):
        super().__init__(cfg, entity, target_ids, target_names)
        act, duenio = self._bam_model.actuator, self
        act.max_current = None                                    # el de bobina de BAM, fuera
        self.i_entrada = cfg.i_entrada_A                          # A; None = sin límite (como entrenó MicroDuck). Se puede cambiar en caliente. {junta: A}: una por columna, en el orden de target_names
        if isinstance(self.i_entrada, dict):
            if set(self.i_entrada) != set(target_names): raise ValueError(f'límite de corriente: las juntas no son las del motor: {sorted(set(self.i_entrada) ^ set(target_names))}')
            self.i_entrada = torch.tensor([[self.i_entrada[n] for n in target_names]], dtype=torch.float32)
        self.traza = {}; self.cual = self.tope = self.friccion_base = None      # cual: (robots,) qué modelo de cfg.mezcla lleva cada uno

        def control(act_, q_target, q, dq, dt):
            pedido = (q_target - q) * act_.kp * act_.error_gain
            kt, R = act_.model.kt.value, act_.model.R.value
            d = pedido if duenio.i_entrada is None else ciclo_con_limite(pedido, dq, kt, R, act_.vin, duenio.i_entrada)
            dado = torch.clamp(d, -act_.max_pwm, act_.max_pwm)
            I = (dado * act_.vin - kt * dq) / R
            duenio.traza = dict(pedido=pedido, dado=dado, toca_corriente=(d - pedido).abs() > 1e-6, toca_tension=(dado - d).abs() > 1e-6,
                                i_bobina=I, i_entrada=dado * I, par_motor=kt * I, vin=act_.vin)
            return act_.vin * dado
        act.compute_control = types.MethodType(control, act)

    def initialize(self, mj_model, model, data, device):
        super().initialize(mj_model, model, data, device); mz = self.cfg.mezcla
        if torch.is_tensor(self.i_entrada): self.i_entrada = self.i_entrada.to(device)
        if not mz: return
        b = self._bam_model; N = data.nworld; P = [load_model(j).get_parameters() if j else {k: type(v)(v.value, v.min, v.max) for k, v in b.get_parameters().items()} for j, _ in mz]; base = b.get_parameters()
        for x in P:
            otros = [k for k in base if k not in (*VARIAN, 'q_offset') and x[k].value != base[k].value]
            if otros: raise ValueError(f'mezcla de motores: no se sabe mezclar {otros}')
            if x['kt'].value / x['R'].value > base['kt'].value / base['R'].value + 1e-9: raise ValueError('mezcla de motores: el de base tiene que ser el de más par (MuJoCo recorta con él)')
        n = [round(p * N) for _, p in mz]; n[-1] = N - sum(n[:-1])          # reparto exacto; el orden sale de un sorteo propio para no mover los demás
        c = torch.cat([torch.full((k,), i) for i, k in enumerate(n)]); self.cual = c[torch.randperm(N, generator=torch.Generator().manual_seed(torch.initial_seed() % 2 ** 63))].to(device)
        v = {k: torch.tensor([x[k].value for x in P], dtype=torch.float32, device=device)[self.cual][:, None] for k in VARIAN}
        b.kt.value, b.R.value, b.load_friction_motor.value = v['kt'], v['R'], v['load_friction_motor']; self.friccion_base = v['friction_base']; b.friction_base.value = 0.0
        self.tope = (max(self.cfg.vin_range) if self.cfg.vin_range else float(b.actuator.vin)) * v['kt'] / v['R']      # el recorte que MuJoCo haría con cada modelo suelto
        print(f'[andar] motores mezclados en {len(self._target_names)} juntas: {[(j or "el de base", int((self.cual == i).sum())) for i, (j, _) in enumerate(mz)]} robots', flush=True)

    def _compute_friction_budget(self, motor_torque, external_torque, stribeck_coeff):
        f = super()._compute_friction_budget(motor_torque, external_torque, stribeck_coeff)
        return f if self.friccion_base is None else f + self.friccion_base * self.friction_scale      # BAM la quiere escalar; aquí es una por robot

    def compute(self, cmd):
        t = super().compute(cmd); return t if self.tope is None else torch.maximum(torch.minimum(t, self.tope), -self.tope)


@dataclass(kw_only=True)
class MotorConLimiteCfg(FrictionDRBamActuatorCfg):
    i_entrada_A: float | dict | None = None                               # A para todas, o {junta: A}; None, sin límite
    mezcla: tuple | None = None                                           # ((json o None para el de base, parte de los robots), …)

    def build(self, entity, target_ids, target_names):
        return MotorConLimite(self, entity, target_ids, target_names)
