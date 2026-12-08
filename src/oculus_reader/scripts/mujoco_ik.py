"""IK del Nero sobre el modelo MuJoCo (sin Pinocchio ni CasADi).

Mínimos cuadrados amortiguados (DLS) con:
  - error de posición + orientación del TCP en el marco base,
  - límites articulares,
  - paso máximo por iteración y tirón suave hacia una postura de reposo (espacio nulo),
  - semilla = solución anterior, para que la solución sea continua al teleoperar.

La cinemática del MJCF coincide con la del URDF nero_description.urdf
(misma posición y orientación de joint7), así que es equivalente a la IK
original de QuestArmTeleop con el mismo tool_translation_xyz.
"""

import mujoco
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

ARM_JOINTS = [f"joint{i}" for i in range(1, 8)]


class MujocoArmIK:
    def __init__(self, model_path, ee_body="link7", base_body="base_link",
                 tool_translation_xyz=(0.1755, 0.0, -0.0235),
                 tool_pre_rot_rpy=(0.0, 0.0, 0.0),
                 w_pos=1.0, w_ori=0.5, damping=0.05, max_iter=30, tol=1e-4,
                 max_step=0.2, w_rest=0.02, q_rest=None,
                 zones=None, cbf_margin=0.03, cbf_gamma=0.5, cbf_activation=0.15,
                 cbf_bodies=("link4", "link5", "link6", "link7",
                             "gripper_link1", "gripper_link2")):
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)
        m = self.model

        self.qadr = np.array([m.jnt_qposadr[m.joint(j).id] for j in ARM_JOINTS])
        self.dadr = np.array([m.jnt_dofadr[m.joint(j).id] for j in ARM_JOINTS])
        self.lo = np.array([m.jnt_range[m.joint(j).id][0] for j in ARM_JOINTS])
        self.hi = np.array([m.jnt_range[m.joint(j).id][1] for j in ARM_JOINTS])
        self.ee = m.body(ee_body).id

        mujoco.mj_kinematics(m, self.data)
        b = m.body(base_body).id
        self.base_p = self.data.xpos[b].copy()
        self.base_R = self.data.xmat[b].reshape(3, 3).copy()

        # link7 -> TCP: Rot(rpy) y luego Trans(xyz), igual que arm_ik_pose_node
        self.R_tool = Rotation.from_euler("xyz", tool_pre_rot_rpy).as_matrix()
        self.p_tool = self.R_tool @ np.asarray(tool_translation_xyz, dtype=float)

        self.W = np.diag([w_pos] * 3 + [w_ori] * 3)
        self.damping = damping
        self.max_iter = max_iter
        self.tol = tol
        self.max_step = max_step
        self.w_rest = w_rest
        self.q_rest = np.zeros(7) if q_rest is None else np.asarray(q_rest, float)
        self.jacp = np.zeros((3, m.nv))
        self.jacr = np.zeros((3, m.nv))

        # ---- Control Barrier Function (zonas prohibidas) ----
        self.zones = []
        self.cbf_margin = cbf_margin          # holgura (≈ radio del brazo) [m]
        self.cbf_gamma = cbf_gamma            # 0..1: fracción de h que se puede consumir por paso
        self.cbf_activation = cbf_activation  # solo restringe si h < esto [m]
        # puntos de control: (id de body, offset local). Cada uno debe quedar fuera de las zonas.
        self.cbf_points = []
        for name in cbf_bodies:
            try:
                self.cbf_points.append((m.body(name).id, np.zeros(3)))
            except KeyError:
                pass
        # TCP (link7 + offset de herramienta) y punto medio link7-TCP
        self.cbf_points.append((self.ee, self.p_tool.copy()))
        self.cbf_points.append((self.ee, 0.5 * self.p_tool))
        self.set_zones(zones or [])

    # ---------------------------------------------------------------- CBF
    def set_zones(self, zones):
        """zones en marco base: {'type':'sphere','center':[x,y,z],'radius':r}
        o {'type':'box','center':[x,y,z],'half':[hx,hy,hz]} (caja alineada a los ejes)."""
        self.zones = []
        for z in zones:
            c = self.base_p + self.base_R @ np.asarray(z["center"], float)
            if z["type"] == "sphere":
                self.zones.append(("sphere", c, float(z["radius"])))
            elif z["type"] == "box":
                self.zones.append(("box", c, np.asarray(z["half"], float)))
            else:
                raise ValueError(f"zona desconocida: {z['type']}")

    @staticmethod
    def _zone_distance(zone, p, base_R):
        """(distancia con signo, normal unitaria hacia afuera) de p a la zona, en mundo."""
        kind, c, g = zone
        if kind == "sphere":
            v = p - c
            n = np.linalg.norm(v)
            if n < 1e-9:
                return -g, np.array([0.0, 0.0, 1.0])
            return n - g, v / n
        # caja alineada con el marco base
        v = base_R.T @ (p - c)
        q = np.abs(v) - g
        out = np.maximum(q, 0.0)
        no = np.linalg.norm(out)
        if no > 1e-9:
            return no, base_R @ (np.sign(v) * out / no)
        i = int(np.argmax(q))               # dentro: sale por la cara más cercana
        nrm = np.zeros(3); nrm[i] = 1.0 if v[i] >= 0 else -1.0
        return float(q[i]), base_R @ nrm

    def _cbf_constraints(self):
        """Filas A, b con A dq >= b, linealizadas en la configuración actual (self.data)."""
        rows, rhs = [], []
        for body, off in self.cbf_points:
            p = self.data.xpos[body] + self.data.xmat[body].reshape(3, 3) @ off
            Jp = None
            for zone in self.zones:
                d, n = self._zone_distance(zone, p, self.base_R)
                h = d - self.cbf_margin
                if h > self.cbf_activation:
                    continue
                if Jp is None:
                    mujoco.mj_jac(self.model, self.data, self.jacp, self.jacr, p, body)
                    Jp = self.jacp[:, self.dadr].copy()
                rows.append(n @ Jp)          # dh/dq
                rhs.append(-self.cbf_gamma * h)  # dh >= -gamma*h
        if not rows:
            return None, None
        return np.array(rows), np.array(rhs)

    def _cbf_filter(self, dq_nom):
        """QP: dq mas cercano a dq_nom (min ||dq - dq_nom||^2) tal que A dq >= b."""
        A, b = self._cbf_constraints()
        if A is None or np.all(A @ dq_nom >= b):
            return dq_nom, False
        cons = {"type": "ineq", "fun": lambda x: A @ x - b, "jac": lambda x: A}
        res = minimize(lambda x: 0.5 * np.sum((x - dq_nom) ** 2), dq_nom,
                       jac=lambda x: x - dq_nom, constraints=[cons], method="SLSQP",
                       options={"maxiter": 30, "ftol": 1e-9})
        if not res.success and np.any(A @ res.x < b - 1e-6):
            # sin solución factible (p. ej. pegado a un límite articular): no avanzar
            return np.zeros_like(dq_nom), True
        return res.x, True

    def min_clearance(self, q):
        """Menor h = distancia - margen sobre todos los puntos y zonas (h<0: dentro)."""
        self.data.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.model, self.data)
        hs = [self._zone_distance(z, self.data.xpos[b] + self.data.xmat[b].reshape(3, 3) @ o,
                                  self.base_R)[0] - self.cbf_margin
              for b, o in self.cbf_points for z in self.zones]
        return min(hs) if hs else np.inf

    # ---------------------------------------------------------------- FK
    def fk(self, q):
        """Pose (p, R) del TCP en el marco base para los joints q."""
        self.data.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.model, self.data)
        p_w, R_w = self._tcp_world()
        return self.base_R.T @ (p_w - self.base_p), self.base_R.T @ R_w

    def _tcp_world(self):
        R7 = self.data.xmat[self.ee].reshape(3, 3)
        return self.data.xpos[self.ee] + R7 @ self.p_tool, R7 @ self.R_tool

    # ---------------------------------------------------------------- IK
    def _error(self, q, p_t, R_t):
        """Error [posición; orientación (rotvec)] en el marco mundo; deja self.data en q."""
        self.data.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.model, self.data)
        mujoco.mj_comPos(self.model, self.data)
        p, R = self._tcp_world()
        self._p_last = p.copy()
        return np.concatenate((p_t - p, Rotation.from_matrix(R_t @ R.T).as_rotvec()))

    def solve(self, p_target, R_target, q_seed):
        """Devuelve (q, err_pos [m], err_ori [rad]) para un TCP objetivo en el marco base."""
        m, d = self.model, self.data
        p_t = self.base_p + self.base_R @ np.asarray(p_target, float)
        R_t = self.base_R @ np.asarray(R_target, float)
        q = np.clip(np.asarray(q_seed, float).copy(), self.lo, self.hi)

        e = self._error(q, p_t, R_t)
        cost = float(e @ self.W @ self.W @ e)
        for _ in range(self.max_iter):
            if np.linalg.norm(e[:3]) < self.tol and np.linalg.norm(e[3:]) < 10 * self.tol:
                break

            # Jacobiano del punto TCP (velocidad lineal de ese punto + angular), marco mundo.
            # _error() acaba de dejar self.data en q.
            mujoco.mj_jac(m, d, self.jacp, self.jacr, self._p_last, self.ee)
            J = np.vstack((self.jacp[:, self.dadr], self.jacr[:, self.dadr]))
            # joints en un límite y empujados hacia afuera: fuera del Jacobiano, si no
            # los demás compensan un paso que el clip luego anula y la solución deriva
            Jw = self.W @ J
            ew = self.W @ e
            grad = Jw.T @ ew
            sat = ((q <= self.lo + 1e-6) & (grad < 0)) | ((q >= self.hi - 1e-6) & (grad > 0))
            Jw[:, sat] = 0.0

            A = Jw @ Jw.T + (self.damping ** 2) * np.eye(6)
            J_pinv = Jw.T @ np.linalg.solve(A, np.eye(6))
            dq = J_pinv @ ew
            # postura de reposo en el espacio nulo: evita derivas del codo
            null = (np.eye(7) - J_pinv @ Jw) @ (self.w_rest * (self.q_rest - q))
            null[sat] = 0.0
            dq += null

            n = np.linalg.norm(dq)
            if n > self.max_step:
                dq *= self.max_step / n

            # CBF: corrige el paso para que ningún punto del brazo entre a las zonas
            if self.zones:
                dq, _ = self._cbf_filter(dq)

            # solo se aceptan pasos que bajan el error: con objetivos fuera de alcance
            # la IK se queda en el punto alcanzable más cercano en vez de derivar
            alpha, improved = 1.0, False
            for _ in range(5):
                q_try = np.clip(q + alpha * dq, self.lo, self.hi)
                e_try = self._error(q_try, p_t, R_t)
                c_try = float(e_try @ self.W @ self.W @ e_try)
                if c_try < cost:
                    q, e, cost, improved = q_try, e_try, c_try, True
                    break
                alpha *= 0.5
            if not improved:
                self._error(q, p_t, R_t)
                break

        p, R = self.fk(q)
        err_p = float(np.linalg.norm(np.asarray(p_target) - p))
        err_o = float(np.linalg.norm(Rotation.from_matrix(np.asarray(R_target) @ R.T).as_rotvec()))
        return q, err_p, err_o
