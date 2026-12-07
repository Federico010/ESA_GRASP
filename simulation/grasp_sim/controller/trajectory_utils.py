# trajectory_utils.py
import numpy as np


def trapezoidal_trajectory_with_duration(q0_vec, qf_vec, a_max_vec, T, dt=0.025):
    q0_vec = np.array(q0_vec)
    qf_vec = np.array(qf_vec)
    a_max_vec = np.array(a_max_vec)
    delta_q_vec = qf_vec - q0_vec
    sign_vec = np.sign(delta_q_vec)
    delta_q_abs_vec = np.abs(delta_q_vec)

    num_joints = len(q0_vec)
    N = int(T / dt) + 1
    t_grid = np.linspace(0, T, N)
    q_mat = np.zeros((num_joints, N))
    v_mat = np.zeros((num_joints, N))
    a_mat = np.zeros((num_joints, N))

    for i in range(len(q0_vec)):
        q0, qf = q0_vec[i], qf_vec[i]
        a_max = abs(a_max_vec[i])
        delta_q = delta_q_vec[i]
        direction=np.sign(delta_q)
        delta_q_abs = abs(delta_q)
        sign = sign_vec[i]

        # Calcolo t_acc per profilo simmetrico
        t_acc = (T - np.sqrt(T**2 - 4 * delta_q_abs / a_max)) / 2

        # Verifica se la soluzione è reale
        if T**2 < 4 * delta_q_abs / a_max:
            raise ValueError(f"La traiettoria per il giunto {i+1} non è realizzabile nel tempo T={T}s con a_max={a_max:.3f} rad/s²")

        v_max = a_max * t_acc
        t_flat = T - 2 * t_acc

        for j, t in enumerate(t_grid):
            if t < t_acc:
                a = a_max
                v = a*t
                q = 0.5 * a * t**2
            elif t < t_acc + t_flat:
                a = 0
                v = v_max
                q = 0.5 * a_max * t_acc**2 + v_max * (t - t_acc)
            elif t <= T:
                td = t - t_acc - t_flat
                a = -a_max
                v = v_max + a * td
                q = 0.5 * a_max * t_acc**2 + v_max * t_flat + v_max * td + 0.5 * a * td**2
            else:
                a = 0.0
                v = 0.0
                q = delta_q_abs
                
            # Applica direzione e offset
            q_mat[i, j] = direction * q + q0
            v_mat[i, j] = direction * v
            a_mat[i, j] = direction * a

    return t_grid, q_mat, v_mat, a_mat

class TrapezoidalTrajectory:
    def __init__(self, q0_vec, qf_vec, a_max_vec, T, dt=0.025):
        print("✅ TrapezoidalTrajectory importato e istanziato correttamente!")
        self.T = T
        self.dt = dt
        self.t_grid, self.q_mat, self.v_mat, self.a_mat = trapezoidal_trajectory_with_duration(
            q0_vec, qf_vec, a_max_vec, T, dt
        )

    def evaluate(self, t_now):
        idx = int(t_now / self.dt)
        idx = min(idx, len(self.t_grid) - 1)
        q = self.q_mat[:, idx]
        v = self.v_mat[:, idx]
        a = self.a_mat[:, idx]
        return q, v, a