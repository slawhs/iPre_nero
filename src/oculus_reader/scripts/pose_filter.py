"""Filtros anti-temblor para la pose del control del Quest (sin dependencias de ROS).

Dos opciones (parámetro filter_type de mujoco_ik_pose_node):
  one_euro -> PoseOneEuro: adaptativo, poco retardo al moverse, pero deja pasar ruido en movimiento.
  lowpass  -> PoseLowPass: pasa-bajos fijo de 2º orden, suaviza siempre, a cambio de retardo.

One Euro filter (Casiez et al. 2012): pasa-bajos cuyo corte sube con la velocidad.
  - mano quieta o lenta  -> corte bajo  -> se elimina el temblor
  - movimiento rápido    -> corte alto  -> casi sin retardo

La posición se filtra por componente; la orientación con un slerp cuyo factor
depende de la velocidad angular.
"""

import math

import numpy as np
from scipy.spatial.transform import Rotation


def _alpha(cutoff_hz: float, dt: float) -> float:
    tau = 1.0 / (2.0 * math.pi * max(cutoff_hz, 1e-6))
    return 1.0 / (1.0 + tau / max(dt, 1e-6))


class PoseOneEuro:
    def __init__(self, pos_min_cutoff=1.5, pos_beta=6.0,
                 rot_min_cutoff=1.5, rot_beta=1.5, d_cutoff=1.0):
        self.pos_min_cutoff = pos_min_cutoff
        self.pos_beta = pos_beta          # [Hz por m/s]
        self.rot_min_cutoff = rot_min_cutoff
        self.rot_beta = rot_beta          # [Hz por rad/s]
        self.d_cutoff = d_cutoff
        self.reset()

    def reset(self):
        self.t = None
        self.p = None
        self.dp = np.zeros(3)
        self.R = None
        self.dw = 0.0

    def __call__(self, t: float, p, R):
        """t [s], p (3,), R (3,3). Devuelve (p_filtrado, R_filtrada)."""
        p = np.asarray(p, float)
        R = Rotation.from_matrix(np.asarray(R, float))
        if self.t is None or t <= self.t:
            if self.t is None:
                self.t, self.p, self.R = t, p.copy(), R
            return self.p.copy(), self.R.as_matrix()
        dt = t - self.t

        # ---- posición ----
        dp_raw = (p - self.p) / dt
        a_d = _alpha(self.d_cutoff, dt)
        self.dp = a_d * dp_raw + (1.0 - a_d) * self.dp
        cutoff = self.pos_min_cutoff + self.pos_beta * float(np.linalg.norm(self.dp))
        a = _alpha(cutoff, dt)
        self.p = a * p + (1.0 - a) * self.p

        # ---- orientación ----
        rv = (R * self.R.inv()).as_rotvec()       # giro desde la R filtrada hasta la nueva
        dw_raw = float(np.linalg.norm(rv)) / dt
        self.dw = a_d * dw_raw + (1.0 - a_d) * self.dw
        cutoff_r = self.rot_min_cutoff + self.rot_beta * self.dw
        a_r = _alpha(cutoff_r, dt)
        self.R = Rotation.from_rotvec(a_r * rv) * self.R

        self.t = t
        return self.p.copy(), self.R.as_matrix()


class PoseLowPass:
    """Pasa-bajos fijo de 2º orden, críticamente amortiguado, para la pose del Quest.

    Dos etapas de 1er orden iguales en cascada: no oscila ni se pasa del objetivo y
    suaviza SIEMPRE (también al moverse, a diferencia del One Euro). cutoff_hz es el
    corte a -3 dB del conjunto. Retardo ~ 2*tau (≈0.2 s con 1.5 Hz).

    Discretización exacta (a = 1 - exp(-dt/tau)): el resultado no depende de que los
    mensajes lleguen a intervalos irregulares.
    """

    # corte -3 dB de dos polos iguales = 0.6436 * corte de cada etapa
    _CASCADE = math.sqrt(math.sqrt(2.0) - 1.0)

    def __init__(self, cutoff_hz=1.5):
        self.cutoff_hz = cutoff_hz
        self.tau = 1.0 / (2.0 * math.pi * max(cutoff_hz, 1e-6) / self._CASCADE)
        self.reset()

    def reset(self):
        self.t = None
        self.p1 = self.p2 = None
        self.R1 = self.R2 = None

    def __call__(self, t: float, p, R):
        """t [s], p (3,), R (3,3). Devuelve (p_filtrado, R_filtrada)."""
        p = np.asarray(p, float)
        R = Rotation.from_matrix(np.asarray(R, float))
        if self.t is None:
            self.t = t
            self.p1, self.p2 = p.copy(), p.copy()
            self.R1, self.R2 = R, R
            return p.copy(), R.as_matrix()
        if t <= self.t:
            return self.p2.copy(), self.R2.as_matrix()
        a = 1.0 - math.exp(-(t - self.t) / self.tau)
        self.t = t

        self.p1 = self.p1 + a * (p - self.p1)
        self.p2 = self.p2 + a * (self.p1 - self.p2)

        self.R1 = Rotation.from_rotvec(a * (R * self.R1.inv()).as_rotvec()) * self.R1
        self.R2 = Rotation.from_rotvec(a * (self.R1 * self.R2.inv()).as_rotvec()) * self.R2
        return self.p2.copy(), self.R2.as_matrix()


class PoseDeadband:
    """Zona muerta con arrastre para la pose ya filtrada: elimina el temblor residual.

    El objetivo queda QUIETO mientras la pose filtrada esté a menos de pos_m / rot_rad
    de él. Si se sale, el objetivo se arrastra lo justo para quedar en el borde de la
    zona: sigue el movimiento sin saltos ni retardo, con un desfase de a lo más pos_m
    (rot_rad) respecto de la mano. Con 0 se desactiva cada parte.
    """

    def __init__(self, pos_m=0.003, rot_rad=0.026):
        self.pos_m = max(float(pos_m), 0.0)
        self.rot_rad = max(float(rot_rad), 0.0)
        self.reset()

    def reset(self):
        self.p = None
        self.R = None

    def __call__(self, p, R):
        p = np.asarray(p, float)
        R = Rotation.from_matrix(np.asarray(R, float))
        if self.p is None:
            self.p, self.R = p.copy(), R
            return self.p.copy(), self.R.as_matrix()

        e = p - self.p
        d = float(np.linalg.norm(e))
        if d > self.pos_m:
            self.p = self.p + e * (1.0 - self.pos_m / d)

        rv = (R * self.R.inv()).as_rotvec()
        a = float(np.linalg.norm(rv))
        if a > self.rot_rad:
            self.R = Rotation.from_rotvec(rv * (1.0 - self.rot_rad / a)) * self.R
        return self.p.copy(), self.R.as_matrix()
