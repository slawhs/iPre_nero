"""Limitadores de movimiento para la teleoperación (sin dependencias de ROS).

Perfil de segundo orden con límite de velocidad Y de aceleración:
  - la velocidad nunca supera v_max,
  - la velocidad nunca cambia más de a_max * dt por ciclo (sin tirones),
  - curva de frenado (~sqrt(2 a_max |e|), versión discreta): llega sin pasarse,
    también ante los límites articulares.

CartesianLimiter: suaviza el objetivo del TCP (posición + orientación) antes de la IK.
    Quita el "escalonado" de un objetivo que llega a menor frecuencia que el lazo y
    limita la velocidad/aceleración que ve el operador (m/s, rad/s).
JointLimiter: misma idea por articulación, después de la IK. Es la segunda barrera:
    cubre saltos de la IK (cambio de rama, cerca de singularidad) y respeta un margen
    a los límites articulares.

Ambos tienen brake(): frena hasta velocidad cero con a_max, sin objetivo.
"""

import numpy as np
from scipy.spatial.transform import Rotation


def brake_speed(dist, a_max, dt):
    """Mayor rapidez desde la que se para en dist, bajando a_max*dt por ciclo.

    Versión discreta de sqrt(2 a d): con pasos de dt la continua frena tarde y obliga
    a desacelerar más de a_max en los últimos ciclos. Acepta arrays.
    """
    adt = a_max * dt
    return adt * (np.sqrt(0.25 + 2.0 * np.maximum(dist, 0.0) / (adt * dt)) - 0.5)


def _profile_speed(dist, v_max, a_max, dt):
    """Rapidez deseada hacia un objetivo a distancia dist (>= 0)."""
    return min(v_max, brake_speed(dist, a_max, dt), dist / dt)


class CartesianLimiter:
    def __init__(self, v_lin=0.25, a_lin=1.0, v_ang=1.0, a_ang=3.0):
        self.v_lin, self.a_lin = float(v_lin), float(a_lin)
        self.v_ang, self.a_ang = float(v_ang), float(a_ang)
        self.p = None      # setpoint de posición (3,)
        self.R = None      # setpoint de orientación (Rotation)
        self.v = np.zeros(3)
        self.w = np.zeros(3)

    @property
    def active(self):
        return self.p is not None

    def reset(self, p, R):
        self.p = np.asarray(p, float).copy()
        self.R = Rotation.from_matrix(np.asarray(R, float))
        self.v[:] = 0.0
        self.w[:] = 0.0

    def clear(self):
        self.p = self.R = None
        self.v[:] = 0.0
        self.w[:] = 0.0

    @staticmethod
    def _track(x_err, vel, v_max, a_max, dt):
        d = float(np.linalg.norm(x_err))
        v_des = np.zeros(3) if d < 1e-12 else x_err / d * _profile_speed(d, v_max, a_max, dt)
        dv = v_des - vel
        n = float(np.linalg.norm(dv))
        if n > a_max * dt:
            dv *= a_max * dt / n
        return vel + dv

    def step(self, p_target, R_target, dt):
        """Avanza el setpoint un ciclo hacia (p_target, R_target). Devuelve (p, R)."""
        e_p = np.asarray(p_target, float) - self.p
        self.v = self._track(e_p, self.v, self.v_lin, self.a_lin, dt)
        self.p = self.p + self.v * dt

        R_t = Rotation.from_matrix(np.asarray(R_target, float))
        e_r = (R_t * self.R.inv()).as_rotvec()     # giro en marco base
        self.w = self._track(e_r, self.w, self.v_ang, self.a_ang, dt)
        self.R = Rotation.from_rotvec(self.w * dt) * self.R
        return self.p.copy(), self.R.as_matrix()

    def brake(self, dt):
        """Sigue la inercia frenando con a_max. Devuelve (p, R, detenido)."""
        for vel, a in ((self.v, self.a_lin), (self.w, self.a_ang)):
            n = float(np.linalg.norm(vel))
            vel *= max(0.0, n - a * dt) / n if n > 1e-12 else 0.0
        self.p = self.p + self.v * dt
        self.R = Rotation.from_rotvec(self.w * dt) * self.R
        stopped = np.linalg.norm(self.v) < 1e-4 and np.linalg.norm(self.w) < 1e-3
        return self.p.copy(), self.R.as_matrix(), stopped


class JointLimiter:
    def __init__(self, lo, hi, v_max=1.0, a_max=3.0, limit_margin=0.03):
        self.lo = np.asarray(lo, float) + limit_margin
        self.hi = np.asarray(hi, float) - limit_margin
        self.v_max, self.a_max = float(v_max), float(a_max)
        self.q = None
        self.v = None

    @property
    def active(self):
        return self.q is not None

    def reset(self, q):
        self.q = np.clip(np.asarray(q, float), self.lo, self.hi)
        self.v = np.zeros_like(self.q)

    def clear(self):
        self.q = self.v = None

    def _apply(self, dv, dt):
        # recorte POR articulación (no una escala común): con una escala común, una
        # articulación que pide un cambio grande le quita frenada a otra que va hacia su
        # límite. La forma de la trayectoria ya la da el perfil cartesiano.
        a = self.a_max * dt
        self.v = self.v + np.clip(dv, -a, a)
        q_new = self.q + self.v * dt
        # nunca más allá del margen; si se toca, esa articulación queda en reposo
        hit = (q_new < self.lo) | (q_new > self.hi)
        self.v[hit] = 0.0
        self.q = np.clip(q_new, self.lo, self.hi)
        return self.q.copy()

    def step(self, q_target, dt):
        e = np.clip(np.asarray(q_target, float), self.lo, self.hi) - self.q
        d = np.abs(e)
        speed = np.minimum(np.minimum(self.v_max, brake_speed(d, self.a_max, dt)), d / dt)
        v_des = np.sign(e) * speed
        # frenado ante el límite articular: hacia el límite, |v| <= brake_speed(dist), así el
        # recorte duro de _apply no deja la velocidad en cero de golpe
        to_hi = brake_speed(self.hi - self.q, self.a_max, dt)
        to_lo = brake_speed(self.q - self.lo, self.a_max, dt)
        v_des = np.clip(v_des, -to_lo, to_hi)
        return self._apply(v_des - self.v, dt)

    def brake(self, dt):
        dv = -np.sign(self.v) * np.minimum(np.abs(self.v), self.a_max * dt)
        q = self._apply(dv, dt)
        return q, bool(np.max(np.abs(self.v)) < 1e-3)
