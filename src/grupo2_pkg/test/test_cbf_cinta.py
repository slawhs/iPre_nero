"""Pruebas de la matemática de la CBF de la cinta (sin ROS ni MuJoCo)."""
import numpy as np

from grupo2_pkg import cbf_cinta

H, SIGMA = 0.075, 0.06
CUBO = np.array([-0.20, -0.40, 0.089])


def test_colina_sube_siempre_aumenta_h():
    h, grad, _ = cbf_cinta.barrera_colina(CUBO + [0.01, 0.02, 0.05], CUBO, H, SIGMA)
    assert grad[2] == 1.0
    h2, _, _ = cbf_cinta.barrera_colina(CUBO + [0.01, 0.02, 0.06], CUBO, H, SIGMA)
    assert h2 > h


def test_gradiente_coincide_con_diferencias_finitas():
    p = CUBO + np.array([0.03, -0.02, 0.04])
    _, grad, _ = cbf_cinta.barrera_colina(p, CUBO, H, SIGMA)
    eps = 1e-6
    num = [(cbf_cinta.barrera_colina(p + e, CUBO, H, SIGMA)[0]
            - cbf_cinta.barrera_colina(p - e, CUBO, H, SIGMA)[0]) / (2 * eps)
           for e in np.eye(3) * eps]
    assert np.allclose(grad, num, atol=1e-6)


def test_cubo_que_se_acerca_obliga_a_subir():
    # Punto de control quieto, 3 cm sobre el centro del cubo y 4 cm por delante.
    # Jp = identidad: el "paso articular" es directamente el desplazamiento cartesiano.
    p = CUBO + np.array([0.0, 0.04, 0.03])
    v = np.array([0.0, 0.08, 0.0])
    a, b, h_min = cbf_cinta.restricciones([(p, np.eye(3))], [(CUBO, v)], H, SIGMA,
                                          gamma=5.0, tau=0.1, anticipacion=0.25,
                                          radio_activacion=0.25, h_activacion=0.10)
    assert h_min < 0.10 and a is not None
    step, modificado, factible = cbf_cinta.filtrar(np.zeros(3), a, b)
    assert modificado and factible
    assert step[2] > 0.0                       # la corrección sube
    assert np.all(a @ step >= b - 1e-6)


def test_lejos_no_restringe():
    p = CUBO + np.array([0.0, 0.40, 0.0])
    a, b, _ = cbf_cinta.restricciones([(p, np.eye(3))], [(CUBO, np.zeros(3))], H, SIGMA,
                                      5.0, 0.1, 0.25, 0.25, 0.10)
    assert a is None
    step = np.array([0.1, -0.2, 0.3])
    out, modificado, _ = cbf_cinta.filtrar(step, a, b)
    assert not modificado and np.array_equal(out, step)
