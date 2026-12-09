"""Filtro anti-temblor para la pose del control del Quest (sin dependencias de ROS).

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
