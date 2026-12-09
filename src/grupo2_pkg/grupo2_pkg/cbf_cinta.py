"""CBF para cubos en movimiento sobre la cinta: el brazo los esquiva por arriba.

Matemática pura (numpy/scipy, sin ROS) para poder probarla aislada. La usa
ik_nero_cbf.py; la idea es la misma que MujocoArmIK._cbf_filter de
oculus_reader (rama feat/quest_teleop), pero con dos cambios:

1. Las zonas se mueven. La barrera depende de p - c(t), así que su derivada
   tiene un término de la velocidad del cubo:

       dh/dt = grad_h . (J qdot - v_c)  >=  -gamma * h

2. La zona no es una esfera sino una "colina" gaussiana centrada en el cubo:

       h(p) = (p_z - c_z) - H * exp(-rho^2 / (2 sigma^2)),   rho = |p_xy - c_xy|

   El conjunto seguro es todo lo que queda POR ENCIMA de la colina. Subir
   siempre aumenta h (dh/dz = 1), así que la corrección mínima que encuentra
   el QP es levantar el brazo por encima del cubo, no rodearlo por el lado.
   Con una esfera el gradiente es radial y el brazo sería empujado en la
   dirección de avance del cubo (por delante de él) en vez de subir.

Paso de ik_nero -> velocidad: el seguidor de move_j del simulador
(mujoco_viewer._follow_joint_goal) acerca el comando al objetivo con una
exponencial de constante tau = 0.1 s, así que el brazo se mueve a
qdot ~= step / tau. Con eso la restricción en tiempo continuo queda:

       grad_h . J step  >=  tau * (-gamma * h + grad_h . v_c)
"""

import math

import numpy as np
from scipy.optimize import minimize


def barrera_colina(p, c, altura, sigma):
    """h y su gradiente respecto a p para un cubo de centro c.

    p, c: posición del punto de control y del cubo (3,), marco base_link.
    altura: altura de la colina sobre el centro del cubo [m].
    sigma: ancho de la colina [m].
    """
    d = np.asarray(p, float) - np.asarray(c, float)
    rho2 = d[0] * d[0] + d[1] * d[1]
    colina = altura * math.exp(-rho2 / (2.0 * sigma * sigma))
    h = d[2] - colina
    # d(colina)/d(p_xy) = -colina * d_xy / sigma^2  ->  dh/dp_xy = +colina * d_xy / sigma^2
    grad = np.array([colina * d[0] / sigma ** 2, colina * d[1] / sigma ** 2, 1.0])
    return h, grad, math.sqrt(rho2)


def restricciones(puntos, obstaculos, altura, sigma, gamma, tau, anticipacion,
                  radio_activacion, h_activacion):
    """Filas A, b con A @ step >= b.

    puntos: lista de (posicion (3,), Jp (3, n)) de los puntos de control del brazo.
    obstaculos: lista de (centro (3,), velocidad (3,)).
    anticipacion: la colina se adelanta v * anticipacion [s] para empezar a
        subir antes (cubre el retardo del seguidor y del feedback).
    Solo se restringe un punto si está a menos de radio_activacion en planta
    y su h es menor que h_activacion: lejos del cubo la barrera no hace nada.
    Devuelve (A, b, h_min); A y b son None si no hay restricciones activas.
    """
    filas, rhs = [], []
    h_min = math.inf
    for c, v in obstaculos:
        c = np.asarray(c, float)
        v = np.asarray(v, float)
        c_pred = c + v * anticipacion
        for p, jp in puntos:
            h, grad, rho = barrera_colina(p, c_pred, altura, sigma)
            if rho > radio_activacion:
                continue
            h_min = min(h_min, h)
            if h > h_activacion:
                continue
            filas.append(grad @ jp)
            rhs.append(tau * (-gamma * h + grad @ v))
    if not filas:
        return None, None, h_min
    return np.array(filas), np.array(rhs), h_min


def filtrar(step_nominal, a, b):
    """QP: el paso más cercano al nominal que cumple A @ step >= b.

    Devuelve (step, modificado, factible). Si el QP no encuentra solución
    factible (restricciones contradictorias), usa la solución de mínima norma
    de A @ step = b, que empuja hacia afuera de todas las colinas a la vez:
    quedarse quieto con un cubo acercándose no es seguro.
    """
    step_nominal = np.asarray(step_nominal, float)
    if a is None or np.all(a @ step_nominal >= b - 1e-12):
        return step_nominal, False, True
    cons = {'type': 'ineq', 'fun': lambda x: a @ x - b, 'jac': lambda x: a}
    res = minimize(lambda x: 0.5 * np.sum((x - step_nominal) ** 2), step_nominal,
                   jac=lambda x: x - step_nominal, constraints=[cons], method='SLSQP',
                   options={'maxiter': 50, 'ftol': 1e-10})
    if res.success and np.all(a @ res.x >= b - 1e-6):
        return res.x, True, True
    return np.linalg.pinv(a) @ b, True, False
