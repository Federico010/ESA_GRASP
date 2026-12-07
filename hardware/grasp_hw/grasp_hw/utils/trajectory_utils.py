import numpy as np
import logging


def trapezoidal_trajectory_with_duration(q0_vec, qf_vec, a_max_vec, T):
    q0_vec = np.array(q0_vec)
    qf_vec = np.array(qf_vec)
    a_max_vec = np.array(a_max_vec)
    delta_q_vec = qf_vec - q0_vec
    sign_vec = np.sign(delta_q_vec)
    delta_q_abs_vec = np.abs(delta_q_vec)

    num_joints = len(q0_vec)
    N = 1000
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

        # Compute t_acc for symmetric profile
        t_acc = (T - np.sqrt(T**2 - 4 * delta_q_abs / a_max)) / 2

        # Check if the solution is realizable
        if T**2 < 4 * delta_q_abs / a_max:
            raise ValueError(f"The trajectory for joint {i+1} is not realizable within time T={T}s with a_max={a_max:.3f} rad/s²")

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

            # Apply direction and offset
            q_mat[i, j] = direction * q + q0
            v_mat[i, j] = direction * v
            a_mat[i, j] = direction * a

    return t_grid, q_mat, v_mat, a_mat

class TrapezoidalTrajectory:
    def __init__(self, q0_vec, qf_vec, a_max_vec, T):
        print("✅ TrapezoidalTrajectory imported and instantiated successfully!")
        self.N = 1000
        self.t_grid, self.q_mat, self.v_mat, self.a_mat = trapezoidal_trajectory_with_duration(
            q0_vec, qf_vec, a_max_vec, T
        )

    def evaluate(self, t_now):
        idx = int(t_now * self.N)
        idx = min(idx, len(self.t_grid) - 1)
        q = self.q_mat[:, idx]
        v = self.v_mat[:, idx]
        a = self.a_mat[:, idx]
        return q, v, a
    

def trapviap(q0_vec, qf_vec, vp, td, max_acc):
    """
    TRAPVIAP TRAPEZOIDAL velocity profile generator with VIA POINTS
    This function computes the trajectory to go from an initial pose q0
    to a pose qf, using a linear interpolation and a parabolic blending at
    the start and the end of the trajectory. This generates a smooth
    trajectory. It accepts pseudo-via-points.

    Parameters:
    q0      : initial pose vector (joint domain or cartesian)
    qf      : final pose vector (joint domain or cartesian)
    td      : vector of delta time between relevant points
    max_acc : vector of accelerations for parabolic blending
    vp      : via points (state vectors of via points)

    Returns:
    variable : trajectory (positions), 
    velocity : velocity, 
    acceleration : acceleration, 
    TIME : time vector
    """
    m = len(q0_vec)  # number of joints
    print('number of joints', m)
    _, P = vp.shape # number of via points
    print('number of via points', P)
    rate = 1000  # Hz (determines max refresh rate of the desired trajectory)
    step = 1/rate 
    max_acc = np.abs(max_acc)  # making sure the acceleration is absolute

    tb = np.zeros((m, P + 2))  # Blending times
    t_lin = np.zeros((m, P + 1))  # Linear segment durations
    vel = np.zeros((m, P + 1))  # Velocity
    a = np.zeros((m, P + 2))  # Acceleration
    
    # Iterate for all joints
    for i in range(m):  
        # First segment
        if (td[0]**2 - 2 * np.abs(vp[i, 0] - q0_vec[i]) / max_acc[i]) < 0:
            logging.error('Time interval not sufficient to reach via point or target on joint ', i)
            raise ValueError("Increase interval")

        tb[i, 0] = td[0] - np.sqrt(td[0]**2 - 2 * np.abs(vp[i, 0] - q0_vec[i]) / max_acc[i])
        vel[i, 0] = (vp[i, 0] - q0_vec[i]) / (td[0] - 0.5 * tb[i, 0])
        a[i, 0] = np.sign(vp[i, 0] - q0_vec[i]) * max_acc[i]

        # Last segment
        if (td[P]**2 - 2*np.abs(qf_vec[i] - vp[i, P - 1]) / max_acc[i]) < 0:
            logging.error('Time interval not sufficient to reach via point or target on joint', i)
            raise ValueError("Increase interval")

        tb[i, P + 1] = td[P] - np.sqrt(td[P]**2 - 2*np.abs(qf_vec[i] - vp[i, P - 1]) / max_acc[i])
        vel[i, P] = (qf_vec[i] - vp[i, P - 1]) / (td[-1] - 0.5 * tb[i, P + 1])
        a[i, P + 1] = -np.sign(qf_vec[i] - vp[i, P - 1]) * max_acc[i] 

        if P > 1:
            # Internal segments
            for l in range(1, P):
                vel[i, l] = (vp[i, l] - vp[i, l - 1]) / td[l]
                a[i, l] = np.sign(vel[i, l] - vel[i, l - 1]) * max_acc[i]
                tb[i, l] = (vel[i, l] - vel[i, l - 1]) / a[i, l]
                t_lin[i, l] = td[l] - 0.5 * tb[i, l + 1] - 0.5 * tb[i, l]
        
        # Last blending time and linear duration adjustment
        a[i, P] = np.sign(vel[i, P] - vel[i, P - 1]) * max_acc[i]

        tb[i, P] = (vel[i, P] - vel[i, P - 1]) / a[i, P]  # td[P] - np.sqrt(td[P]**2 - 2*np.abs(qf[i] - vp[i, P-1])/max_acc[i]) 
        t_lin[i, 0] = td[0] - tb[i, 0] - 0.5 * tb[i, 1]
        t_lin[i, P] = td[-1] - tb[i, P + 1] - 0.5 * tb[i, P]
        
        q = np.zeros((int(td[0]/step)+1))
        qd = np.zeros((int(td[0]/step)+1))
        qdd = np.zeros((int(td[0]/step)+1))
        time = []
        time.append(0)
        q[0] = q0_vec[i]

        # First segment trajectory calculation
        t = 0
        j = 0
        while t <= td[0] - 0.9*step:
            j += 1
            time.append(t + step)
            t += step
            if t <= tb[i, 0]:
                qdd[j] = a[i, 0]
                qd[j] = qd[j-1] + a[i, 0] * step
                q[j] = q[j-1] + qd[j-1] * step + 0.5 * a[i, 0] * step**2
            elif t <= td[0] - tb[i, 1] / 2:
                qdd[j] = 0
                qd[j] = qd[j-1]
                q[j] = qd[j-1] * step + q[j-1]
            else:
                qdd[j] = a[i, 1]
                qd[j] = qd[j-1] + a[i, 1] * step
                q[j] = q[j-1] + qd[j-1] * step + 0.5 * a[i, 1] * step**2
        
        Q = q
        QD = qd
        QDD = qdd
        TIME = time

        # Internal segments
        for l in range(1, P):
            q = np.zeros((int(td[l]/step)+1))
            qd = np.zeros((int(td[l]/step)+1))
            qdd = np.zeros((int(td[l]/step)+1))
            time = []
            q[0] = Q[-1]
            qd[0] = QD[-1]
            qdd[0] = QDD[-1]
            time.append(0)
            j = 0
            t = 0
            
            while t <= td[l] - 0.9*step:
                j += 1
                time.append(t + step)
                t += step
                if t <= tb[i, l] / 2:
                    qdd[j] = a[i, l]
                    qd[j] = qd[j-1] + a[i, l] * t
                    q[j] = q[j-1] + qd[j-1] * step + 0.5 * a[i, l] * step**2
                elif t <= td[l] - tb[i, l + 1] / 2:
                    qdd[j] = 0
                    qd[j] = qd[j-1]
                    q[j] = qd[j-1] * step + q[j-1]
                else:
                    qdd[j] = a[i, l + 1]
                    qd[j] = qd[j-1] + a[i, l + 1] * step
                    q[j] = q[j-1] + qd[j-1] * step + 0.5 * a[i, l + 1] * step**2
                    
            Q = np.hstack((Q, q))
            QD = np.hstack((QD, qd))
            QDD = np.hstack((QDD, qdd))
            TIME = np.hstack((TIME, np.array(time) + TIME[-1]))

        # Last segment
        q = np.zeros((int(td[P]/step)+1))
        qd = np.zeros((int(td[P]/step)+1))
        qdd = np.zeros((int(td[P]/step)+1))
        time = []
        q[0] = Q[-1]
        qd[0] = QD[-1]
        qdd[0] = QDD[-1]
        time.append(0)
        j = 0
        t = 0
       
        while t < td[P] - 0.9*step:
            j += 1
            time.append(t + step)
            t += step
            if t <= tb[i, P] / 2:
                qdd[j] = a[i, P]
                qd[j] = qd[j-1] + a[i, P] * step
                q[j] = q[j-1] + qd[j-1] * step + 0.5 * a[i, P] * step**2
            elif t <= td[P] - tb[i, P + 1]:
                qdd[j] = 0
                qd[j] = qd[j-1]
                q[j] = qd[j-1] * step + q[j-1]
            else:
                qdd[j] = a[i, P + 1]
                qd[j] = qd[j-1] + a[i, P + 1] * step
                q[j] = q[j-1] + qd[j-1] * step + 0.5 * a[i, P + 1] * step**2  
                    
        Q = np.hstack((Q, q))
        QD = np.hstack((QD, qd))
        QDD = np.hstack((QDD, qdd))
        TIME = np.hstack((TIME, np.array(time) + TIME[-1]))  

        # Concatenate the vectors of the different segments
        if i == 0:
            variable = Q
            velocity = QD
            acceleration = QDD
        else:
            variable = np.vstack((variable, Q))
            velocity = np.vstack((velocity, QD))
            acceleration = np.vstack((acceleration, QDD))
            
        # print(Q[-1])
        # print(QD[-1])
        # print(TIME[-1])
    
    return TIME, variable, velocity, acceleration

class TrapezoidalTrajectoryWithViaPoints:
    def __init__(self, q0_vec, qf_vec, vp, td, a_max):
        print("✅ TrapezoidalTrajectoryWithViaPoints imported and instantiated successfully!")
        self.N = 1000
        self.t_grid, self.q_mat, self.v_mat, self.a_mat = trapviap(
            q0_vec, qf_vec, vp, td, a_max
        )
        
    def evaluate(self, t_now):
        idx = int(t_now * self.N)  # NB: the denominator must be equal to the step (i.e. 1/rate)
        idx = min(idx, len(self.t_grid) - 1)
        q = self.q_mat[:, idx]
        v = self.v_mat[:, idx]
        a = self.a_mat[:, idx]
        return q, v, a
    

def generate_GJM_trajectory(q_in, xee_final, td, a_max_cart, x_vp=None):
    """Generates a trajectory for the REACSA manipulator using the dynamic and kinematic model.
    Args:
        q_in (np.ndarray): Initial joint angles.
        xee_final (np.ndarray): Final position of the end effector.
        td (float): Duration of the trajectory.
        x_vp (np.ndarray): Via points for the trajectory. N.B. should be a COLUMN vector.
        a_max_cart (np.ndarray): Maximum accelerations for each cartesian axis.
    Returns:
        np.ndarray: Generated trajectory for the REACSA manipulator.
    """
    rate = 1000
    R0 = 0.3
    L1 = 0.4
    L2 = 0.4
    L3 = 0.362
    m0 = 202.921
    m1 = 3.5
    m2 = 2.87
    m3 = 2.0
    Iz0 = 11.217
    Iz1 = 5.88e-2
    Iz2 = 4.98e-2
    Iz3 = 5.88e-3
    theta0_in = 0.0  # Initial attitude of REACSA in the inertial frame, can always be zero to initialize the inertial frame aligned with REACSA at t0

    xee_in = np.array([R0 + L1*np.cos(q_in[0]) + L2*np.cos(q_in[0] + q_in[1]) + L3*np.cos(q_in[0] + q_in[1] + q_in[2]), 
                L1*np.sin(q_in[0]) + L2*np.sin(q_in[0] + q_in[1]) + L3*np.sin(q_in[0] + q_in[1] + q_in[2]), 
                theta0_in + q_in[0] + q_in[1] + q_in[2]])  # Initial position of the end effector in the inertial cartesian plane

    # Generating cartesian trajectory
    if x_vp is not None:
        ee_cartesian_trajectory = TrapezoidalTrajectoryWithViaPoints(xee_in, xee_final, x_vp, td, a_max_cart)
    else:
        ee_cartesian_trajectory = TrapezoidalTrajectory(xee_in, xee_final, a_max_cart, td)

    t_grid = ee_cartesian_trajectory.t_grid
    ee_cart_vel = ee_cartesian_trajectory.v_mat

    _, N = np.shape(ee_cart_vel)

    # Initializing variables to integrate
    q = np.zeros((3, N))
    qd = np.zeros((3,N))
    theta0 = np.zeros((N))
    thetaEE = np.zeros((N))

    q[:,0] = q_in
    theta0[0] = theta0_in
    thetaEE[0] = xee_in[2]

    for i in range (N):
        q0 = float(theta0[i])
        q1 = float(q[0, i])
        q2 = float(q[1, i])
        q3 = float(q[2, i])

        JG = np.array([
                    [- np.sin(q0)*((L2*np.cos(q1 + q2)*(2*m0 + 2*m1 + m2))/(2*(m0 + m1 + m2 + m3)) - (((R0*m0)/(m0 + m1 + m2 + m3) + (L2*np.cos(q1 + q2)*(2*m0 + 2*m1 + m2))/(2*(m0 + m1 + m2 + m3)) + (L3*np.cos(q1 + q2 + q3)*(2*m0 + 2*m1 + 2*m2 + m3))/(2*(m0 + m1 + m2 + m3)) + (L1*np.cos(q1)*(2*m0 + m1))/(2*(m0 + m1 + m2 + m3)))*(4*Iz1*m0 + 4*Iz1*m1 + 4*Iz2*m0 + 4*Iz1*m2 + 4*Iz2*m1 + 4*Iz3*m0 + 4*Iz1*m3 + 4*Iz2*m2 + 4*Iz3*m1 + 4*Iz2*m3 + 4*Iz3*m2 + 4*Iz3*m3 + L1**2*m0*m1 + 4*L1**2*m0*m2 + 4*L1**2*m0*m3 + L1**2*m1*m2 + L2**2*m0*m2 + L1**2*m1*m3 + 4*L2**2*m0*m3 + L2**2*m1*m2 + 4*L2**2*m1*m3 + L3**2*m0*m3 + L2**2*m2*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 4*L1*L3*m0*m3*np.cos(q2 + q3) + 2*L1*L3*m1*m3*np.cos(q2 + q3) + 2*L2*R0*m0*m2*np.cos(q1 + q2) + 4*L2*R0*m0*m3*np.cos(q1 + q2) + 4*L1*L2*m0*m2*np.cos(q2) + 8*L1*L2*m0*m3*np.cos(q2) + 2*L1*L2*m1*m2*np.cos(q2) + 4*L1*L2*m1*m3*np.cos(q2) + 4*L2*L3*m0*m3*np.cos(q3) + 4*L2*L3*m1*m3*np.cos(q3) + 2*L2*L3*m2*m3*np.cos(q3) + 2*L1*R0*m0*m1*np.cos(q1) + 4*L1*R0*m0*m2*np.cos(q1) + 4*L1*R0*m0*m3*np.cos(q1) + 2*L3*R0*m0*m3*np.cos(q1 + q2 + q3)))/(4*Iz0*m0 + 4*Iz0*m1 + 4*Iz1*m0 + 4*Iz0*m2 + 4*Iz1*m1 + 4*Iz2*m0 + 4*Iz0*m3 + 4*Iz1*m2 + 4*Iz2*m1 + 4*Iz3*m0 + 4*Iz1*m3 + 4*Iz2*m2 + 4*Iz3*m1 + 4*Iz2*m3 + 4*Iz3*m2 + 4*Iz3*m3 + L1**2*m0*m1 + 4*L1**2*m0*m2 + 4*L1**2*m0*m3 + L1**2*m1*m2 + L2**2*m0*m2 + L1**2*m1*m3 + 4*L2**2*m0*m3 + L2**2*m1*m2 + 4*L2**2*m1*m3 + L3**2*m0*m3 + L2**2*m2*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 4*R0**2*m0*m1 + 4*R0**2*m0*m2 + 4*R0**2*m0*m3 + 4*L1*L3*m0*m3*np.cos(q2 + q3) + 2*L1*L3*m1*m3*np.cos(q2 + q3) + 4*L2*R0*m0*m2*np.cos(q1 + q2) + 8*L2*R0*m0*m3*np.cos(q1 + q2) + 4*L1*L2*m0*m2*np.cos(q2) + 8*L1*L2*m0*m3*np.cos(q2) + 2*L1*L2*m1*m2*np.cos(q2) + 4*L1*L2*m1*m3*np.cos(q2) + 4*L2*L3*m0*m3*np.cos(q3) + 4*L2*L3*m1*m3*np.cos(q3) + 2*L2*L3*m2*m3*np.cos(q3) + 4*L1*R0*m0*m1*np.cos(q1) + 8*L1*R0*m0*m2*np.cos(q1) + 8*L1*R0*m0*m3*np.cos(q1) + 4*L3*R0*m0*m3*np.cos(q1 + q2 + q3)) + (L3*np.cos(q1 + q2 + q3)*(2*m0 + 2*m1 + 2*m2 + m3))/(2*(m0 + m1 + m2 + m3)) + (L1*np.cos(q1)*(2*m0 + m1))/(2*(m0 + m1 + m2 + m3))) - (np.cos(q0)*(2*L3*m0*np.sin(q1 + q2 + q3) + 2*L3*m1*np.sin(q1 + q2 + q3) + 2*L3*m2*np.sin(q1 + q2 + q3) + L3*m3*np.sin(q1 + q2 + q3) + 2*L2*m0*np.sin(q1 + q2) + 2*L2*m1*np.sin(q1 + q2) + L2*m2*np.sin(q1 + q2) + 2*L1*m0*np.sin(q1) + L1*m1*np.sin(q1))*(4*Iz0*m0 + 4*Iz0*m1 + 4*Iz0*m2 + 4*Iz0*m3 + 4*R0**2*m0*m1 + 4*R0**2*m0*m2 + 4*R0**2*m0*m3 + 2*L2*R0*m0*m2*np.cos(q1 + q2) + 4*L2*R0*m0*m3*np.cos(q1 + q2) + 2*L1*R0*m0*m1*np.cos(q1) + 4*L1*R0*m0*m2*np.cos(q1) + 4*L1*R0*m0*m3*np.cos(q1) + 2*L3*R0*m0*m3*np.cos(q1 + q2 + q3)))/(2*(m0 + m1 + m2 + m3)*(4*Iz0*m0 + 4*Iz0*m1 + 4*Iz1*m0 + 4*Iz0*m2 + 4*Iz1*m1 + 4*Iz2*m0 + 4*Iz0*m3 + 4*Iz1*m2 + 4*Iz2*m1 + 4*Iz3*m0 + 4*Iz1*m3 + 4*Iz2*m2 + 4*Iz3*m1 + 4*Iz2*m3 + 4*Iz3*m2 + 4*Iz3*m3 + L1**2*m0*m1 + 4*L1**2*m0*m2 + 4*L1**2*m0*m3 + L1**2*m1*m2 + L2**2*m0*m2 + L1**2*m1*m3 + 4*L2**2*m0*m3 + L2**2*m1*m2 + 4*L2**2*m1*m3 + L3**2*m0*m3 + L2**2*m2*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 4*R0**2*m0*m1 + 4*R0**2*m0*m2 + 4*R0**2*m0*m3 + 4*L1*L3*m0*m3*np.cos(q2 + q3) + 2*L1*L3*m1*m3*np.cos(q2 + q3) + 4*L2*R0*m0*m2*np.cos(q1 + q2) + 8*L2*R0*m0*m3*np.cos(q1 + q2) + 4*L1*L2*m0*m2*np.cos(q2) + 8*L1*L2*m0*m3*np.cos(q2) + 2*L1*L2*m1*m2*np.cos(q2) + 4*L1*L2*m1*m3*np.cos(q2) + 4*L2*L3*m0*m3*np.cos(q3) + 4*L2*L3*m1*m3*np.cos(q3) + 2*L2*L3*m2*m3*np.cos(q3) + 4*L1*R0*m0*m1*np.cos(q1) + 8*L1*R0*m0*m2*np.cos(q1) + 8*L1*R0*m0*m3*np.cos(q1) + 4*L3*R0*m0*m3*np.cos(q1 + q2 + q3))), - np.sin(q0)*((L2*np.cos(q1 + q2)*(2*m0 + 2*m1 + m2))/(2*(m0 + m1 + m2 + m3)) - (((R0*m0)/(m0 + m1 + m2 + m3) + (L2*np.cos(q1 + q2)*(2*m0 + 2*m1 + m2))/(2*(m0 + m1 + m2 + m3)) + (L3*np.cos(q1 + q2 + q3)*(2*m0 + 2*m1 + 2*m2 + m3))/(2*(m0 + m1 + m2 + m3)) + (L1*np.cos(q1)*(2*m0 + m1))/(2*(m0 + m1 + m2 + m3)))*(4*Iz2*m0 + 4*Iz2*m1 + 4*Iz3*m0 + 4*Iz2*m2 + 4*Iz3*m1 + 4*Iz2*m3 + 4*Iz3*m2 + 4*Iz3*m3 + L2**2*m0*m2 + 4*L2**2*m0*m3 + L2**2*m1*m2 + 4*L2**2*m1*m3 + L3**2*m0*m3 + L2**2*m2*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 2*L1*L3*m0*m3*np.cos(q2 + q3) + L1*L3*m1*m3*np.cos(q2 + q3) + 2*L2*R0*m0*m2*np.cos(q1 + q2) + 4*L2*R0*m0*m3*np.cos(q1 + q2) + 2*L1*L2*m0*m2*np.cos(q2) + 4*L1*L2*m0*m3*np.cos(q2) + L1*L2*m1*m2*np.cos(q2) + 2*L1*L2*m1*m3*np.cos(q2) + 4*L2*L3*m0*m3*np.cos(q3) + 4*L2*L3*m1*m3*np.cos(q3) + 2*L2*L3*m2*m3*np.cos(q3) + 2*L3*R0*m0*m3*np.cos(q1 + q2 + q3)))/(4*Iz0*m0 + 4*Iz0*m1 + 4*Iz1*m0 + 4*Iz0*m2 + 4*Iz1*m1 + 4*Iz2*m0 + 4*Iz0*m3 + 4*Iz1*m2 + 4*Iz2*m1 + 4*Iz3*m0 + 4*Iz1*m3 + 4*Iz2*m2 + 4*Iz3*m1 + 4*Iz2*m3 + 4*Iz3*m2 + 4*Iz3*m3 + L1**2*m0*m1 + 4*L1**2*m0*m2 + 4*L1**2*m0*m3 + L1**2*m1*m2 + L2**2*m0*m2 + L1**2*m1*m3 + 4*L2**2*m0*m3 + L2**2*m1*m2 + 4*L2**2*m1*m3 + L3**2*m0*m3 + L2**2*m2*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 4*R0**2*m0*m1 + 4*R0**2*m0*m2 + 4*R0**2*m0*m3 + 4*L1*L3*m0*m3*np.cos(q2 + q3) + 2*L1*L3*m1*m3*np.cos(q2 + q3) + 4*L2*R0*m0*m2*np.cos(q1 + q2) + 8*L2*R0*m0*m3*np.cos(q1 + q2) + 4*L1*L2*m0*m2*np.cos(q2) + 8*L1*L2*m0*m3*np.cos(q2) + 2*L1*L2*m1*m2*np.cos(q2) + 4*L1*L2*m1*m3*np.cos(q2) + 4*L2*L3*m0*m3*np.cos(q3) + 4*L2*L3*m1*m3*np.cos(q3) + 2*L2*L3*m2*m3*np.cos(q3) + 4*L1*R0*m0*m1*np.cos(q1) + 8*L1*R0*m0*m2*np.cos(q1) + 8*L1*R0*m0*m3*np.cos(q1) + 4*L3*R0*m0*m3*np.cos(q1 + q2 + q3)) + (L3*np.cos(q1 + q2 + q3)*(2*m0 + 2*m1 + 2*m2 + m3))/(2*(m0 + m1 + m2 + m3))) - np.cos(q0)*((L2*np.sin(q1 + q2)*(2*m0 + 2*m1 + m2))/(2*(m0 + m1 + m2 + m3)) - (((L2*np.sin(q1 + q2)*(2*m0 + 2*m1 + m2))/(2*(m0 + m1 + m2 + m3)) + (L3*np.sin(q1 + q2 + q3)*(2*m0 + 2*m1 + 2*m2 + m3))/(2*(m0 + m1 + m2 + m3)) + (L1*np.sin(q1)*(2*m0 + m1))/(2*(m0 + m1 + m2 + m3)))*(4*Iz2*m0 + 4*Iz2*m1 + 4*Iz3*m0 + 4*Iz2*m2 + 4*Iz3*m1 + 4*Iz2*m3 + 4*Iz3*m2 + 4*Iz3*m3 + L2**2*m0*m2 + 4*L2**2*m0*m3 + L2**2*m1*m2 + 4*L2**2*m1*m3 + L3**2*m0*m3 + L2**2*m2*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 2*L1*L3*m0*m3*np.cos(q2 + q3) + L1*L3*m1*m3*np.cos(q2 + q3) + 2*L2*R0*m0*m2*np.cos(q1 + q2) + 4*L2*R0*m0*m3*np.cos(q1 + q2) + 2*L1*L2*m0*m2*np.cos(q2) + 4*L1*L2*m0*m3*np.cos(q2) + L1*L2*m1*m2*np.cos(q2) + 2*L1*L2*m1*m3*np.cos(q2) + 4*L2*L3*m0*m3*np.cos(q3) + 4*L2*L3*m1*m3*np.cos(q3) + 2*L2*L3*m2*m3*np.cos(q3) + 2*L3*R0*m0*m3*np.cos(q1 + q2 + q3)))/(4*Iz0*m0 + 4*Iz0*m1 + 4*Iz1*m0 + 4*Iz0*m2 + 4*Iz1*m1 + 4*Iz2*m0 + 4*Iz0*m3 + 4*Iz1*m2 + 4*Iz2*m1 + 4*Iz3*m0 + 4*Iz1*m3 + 4*Iz2*m2 + 4*Iz3*m1 + 4*Iz2*m3 + 4*Iz3*m2 + 4*Iz3*m3 + L1**2*m0*m1 + 4*L1**2*m0*m2 + 4*L1**2*m0*m3 + L1**2*m1*m2 + L2**2*m0*m2 + L1**2*m1*m3 + 4*L2**2*m0*m3 + L2**2*m1*m2 + 4*L2**2*m1*m3 + L3**2*m0*m3 + L2**2*m2*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 4*R0**2*m0*m1 + 4*R0**2*m0*m2 + 4*R0**2*m0*m3 + 4*L1*L3*m0*m3*np.cos(q2 + q3) + 2*L1*L3*m1*m3*np.cos(q2 + q3) + 4*L2*R0*m0*m2*np.cos(q1 + q2) + 8*L2*R0*m0*m3*np.cos(q1 + q2) + 4*L1*L2*m0*m2*np.cos(q2) + 8*L1*L2*m0*m3*np.cos(q2) + 2*L1*L2*m1*m2*np.cos(q2) + 4*L1*L2*m1*m3*np.cos(q2) + 4*L2*L3*m0*m3*np.cos(q3) + 4*L2*L3*m1*m3*np.cos(q3) + 2*L2*L3*m2*m3*np.cos(q3) + 4*L1*R0*m0*m1*np.cos(q1) + 8*L1*R0*m0*m2*np.cos(q1) + 8*L1*R0*m0*m3*np.cos(q1) + 4*L3*R0*m0*m3*np.cos(q1 + q2 + q3)) + (L3*np.sin(q1 + q2 + q3)*(2*m0 + 2*m1 + 2*m2 + m3))/(2*(m0 + m1 + m2 + m3))), np.cos(q0)*((((L2*np.sin(q1 + q2)*(2*m0 + 2*m1 + m2))/(2*(m0 + m1 + m2 + m3)) + (L3*np.sin(q1 + q2 + q3)*(2*m0 + 2*m1 + 2*m2 + m3))/(2*(m0 + m1 + m2 + m3)) + (L1*np.sin(q1)*(2*m0 + m1))/(2*(m0 + m1 + m2 + m3)))*(4*Iz3*m0 + 4*Iz3*m1 + 4*Iz3*m2 + 4*Iz3*m3 + L3**2*m0*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 2*L1*L3*m0*m3*np.cos(q2 + q3) + L1*L3*m1*m3*np.cos(q2 + q3) + 2*L2*L3*m0*m3*np.cos(q3) + 2*L2*L3*m1*m3*np.cos(q3) + L2*L3*m2*m3*np.cos(q3) + 2*L3*R0*m0*m3*np.cos(q1 + q2 + q3)))/(4*Iz0*m0 + 4*Iz0*m1 + 4*Iz1*m0 + 4*Iz0*m2 + 4*Iz1*m1 + 4*Iz2*m0 + 4*Iz0*m3 + 4*Iz1*m2 + 4*Iz2*m1 + 4*Iz3*m0 + 4*Iz1*m3 + 4*Iz2*m2 + 4*Iz3*m1 + 4*Iz2*m3 + 4*Iz3*m2 + 4*Iz3*m3 + L1**2*m0*m1 + 4*L1**2*m0*m2 + 4*L1**2*m0*m3 + L1**2*m1*m2 + L2**2*m0*m2 + L1**2*m1*m3 + 4*L2**2*m0*m3 + L2**2*m1*m2 + 4*L2**2*m1*m3 + L3**2*m0*m3 + L2**2*m2*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 4*R0**2*m0*m1 + 4*R0**2*m0*m2 + 4*R0**2*m0*m3 + 4*L1*L3*m0*m3*np.cos(q2 + q3) + 2*L1*L3*m1*m3*np.cos(q2 + q3) + 4*L2*R0*m0*m2*np.cos(q1 + q2) + 8*L2*R0*m0*m3*np.cos(q1 + q2) + 4*L1*L2*m0*m2*np.cos(q2) + 8*L1*L2*m0*m3*np.cos(q2) + 2*L1*L2*m1*m2*np.cos(q2) + 4*L1*L2*m1*m3*np.cos(q2) + 4*L2*L3*m0*m3*np.cos(q3) + 4*L2*L3*m1*m3*np.cos(q3) + 2*L2*L3*m2*m3*np.cos(q3) + 4*L1*R0*m0*m1*np.cos(q1) + 8*L1*R0*m0*m2*np.cos(q1) + 8*L1*R0*m0*m3*np.cos(q1) + 4*L3*R0*m0*m3*np.cos(q1 + q2 + q3)) - (L3*np.sin(q1 + q2 + q3)*(2*m0 + 2*m1 + 2*m2 + m3))/(2*(m0 + m1 + m2 + m3))) + np.sin(q0)*((((R0*m0)/(m0 + m1 + m2 + m3) + (L2*np.cos(q1 + q2)*(2*m0 + 2*m1 + m2))/(2*(m0 + m1 + m2 + m3)) + (L3*np.cos(q1 + q2 + q3)*(2*m0 + 2*m1 + 2*m2 + m3))/(2*(m0 + m1 + m2 + m3)) + (L1*np.cos(q1)*(2*m0 + m1))/(2*(m0 + m1 + m2 + m3)))*(4*Iz3*m0 + 4*Iz3*m1 + 4*Iz3*m2 + 4*Iz3*m3 + L3**2*m0*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 2*L1*L3*m0*m3*np.cos(q2 + q3) + L1*L3*m1*m3*np.cos(q2 + q3) + 2*L2*L3*m0*m3*np.cos(q3) + 2*L2*L3*m1*m3*np.cos(q3) + L2*L3*m2*m3*np.cos(q3) + 2*L3*R0*m0*m3*np.cos(q1 + q2 + q3)))/(4*Iz0*m0 + 4*Iz0*m1 + 4*Iz1*m0 + 4*Iz0*m2 + 4*Iz1*m1 + 4*Iz2*m0 + 4*Iz0*m3 + 4*Iz1*m2 + 4*Iz2*m1 + 4*Iz3*m0 + 4*Iz1*m3 + 4*Iz2*m2 + 4*Iz3*m1 + 4*Iz2*m3 + 4*Iz3*m2 + 4*Iz3*m3 + L1**2*m0*m1 + 4*L1**2*m0*m2 + 4*L1**2*m0*m3 + L1**2*m1*m2 + L2**2*m0*m2 + L1**2*m1*m3 + 4*L2**2*m0*m3 + L2**2*m1*m2 + 4*L2**2*m1*m3 + L3**2*m0*m3 + L2**2*m2*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 4*R0**2*m0*m1 + 4*R0**2*m0*m2 + 4*R0**2*m0*m3 + 4*L1*L3*m0*m3*np.cos(q2 + q3) + 2*L1*L3*m1*m3*np.cos(q2 + q3) + 4*L2*R0*m0*m2*np.cos(q1 + q2) + 8*L2*R0*m0*m3*np.cos(q1 + q2) + 4*L1*L2*m0*m2*np.cos(q2) + 8*L1*L2*m0*m3*np.cos(q2) + 2*L1*L2*m1*m2*np.cos(q2) + 4*L1*L2*m1*m3*np.cos(q2) + 4*L2*L3*m0*m3*np.cos(q3) + 4*L2*L3*m1*m3*np.cos(q3) + 2*L2*L3*m2*m3*np.cos(q3) + 4*L1*R0*m0*m1*np.cos(q1) + 8*L1*R0*m0*m2*np.cos(q1) + 8*L1*R0*m0*m3*np.cos(q1) + 4*L3*R0*m0*m3*np.cos(q1 + q2 + q3)) - (L3*np.cos(q1 + q2 + q3)*(2*m0 + 2*m1 + 2*m2 + m3))/(2*(m0 + m1 + m2 + m3)))],
                    [np.cos(q0)*((L2*np.cos(q1 + q2)*(2*m0 + 2*m1 + m2))/(2*(m0 + m1 + m2 + m3)) - (((R0*m0)/(m0 + m1 + m2 + m3) + (L2*np.cos(q1 + q2)*(2*m0 + 2*m1 + m2))/(2*(m0 + m1 + m2 + m3)) + (L3*np.cos(q1 + q2 + q3)*(2*m0 + 2*m1 + 2*m2 + m3))/(2*(m0 + m1 + m2 + m3)) + (L1*np.cos(q1)*(2*m0 + m1))/(2*(m0 + m1 + m2 + m3)))*(4*Iz1*m0 + 4*Iz1*m1 + 4*Iz2*m0 + 4*Iz1*m2 + 4*Iz2*m1 + 4*Iz3*m0 + 4*Iz1*m3 + 4*Iz2*m2 + 4*Iz3*m1 + 4*Iz2*m3 + 4*Iz3*m2 + 4*Iz3*m3 + L1**2*m0*m1 + 4*L1**2*m0*m2 + 4*L1**2*m0*m3 + L1**2*m1*m2 + L2**2*m0*m2 + L1**2*m1*m3 + 4*L2**2*m0*m3 + L2**2*m1*m2 + 4*L2**2*m1*m3 + L3**2*m0*m3 + L2**2*m2*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 4*L1*L3*m0*m3*np.cos(q2 + q3) + 2*L1*L3*m1*m3*np.cos(q2 + q3) + 2*L2*R0*m0*m2*np.cos(q1 + q2) + 4*L2*R0*m0*m3*np.cos(q1 + q2) + 4*L1*L2*m0*m2*np.cos(q2) + 8*L1*L2*m0*m3*np.cos(q2) + 2*L1*L2*m1*m2*np.cos(q2) + 4*L1*L2*m1*m3*np.cos(q2) + 4*L2*L3*m0*m3*np.cos(q3) + 4*L2*L3*m1*m3*np.cos(q3) + 2*L2*L3*m2*m3*np.cos(q3) + 2*L1*R0*m0*m1*np.cos(q1) + 4*L1*R0*m0*m2*np.cos(q1) + 4*L1*R0*m0*m3*np.cos(q1) + 2*L3*R0*m0*m3*np.cos(q1 + q2 + q3)))/(4*Iz0*m0 + 4*Iz0*m1 + 4*Iz1*m0 + 4*Iz0*m2 + 4*Iz1*m1 + 4*Iz2*m0 + 4*Iz0*m3 + 4*Iz1*m2 + 4*Iz2*m1 + 4*Iz3*m0 + 4*Iz1*m3 + 4*Iz2*m2 + 4*Iz3*m1 + 4*Iz2*m3 + 4*Iz3*m2 + 4*Iz3*m3 + L1**2*m0*m1 + 4*L1**2*m0*m2 + 4*L1**2*m0*m3 + L1**2*m1*m2 + L2**2*m0*m2 + L1**2*m1*m3 + 4*L2**2*m0*m3 + L2**2*m1*m2 + 4*L2**2*m1*m3 + L3**2*m0*m3 + L2**2*m2*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 4*R0**2*m0*m1 + 4*R0**2*m0*m2 + 4*R0**2*m0*m3 + 4*L1*L3*m0*m3*np.cos(q2 + q3) + 2*L1*L3*m1*m3*np.cos(q2 + q3) + 4*L2*R0*m0*m2*np.cos(q1 + q2) + 8*L2*R0*m0*m3*np.cos(q1 + q2) + 4*L1*L2*m0*m2*np.cos(q2) + 8*L1*L2*m0*m3*np.cos(q2) + 2*L1*L2*m1*m2*np.cos(q2) + 4*L1*L2*m1*m3*np.cos(q2) + 4*L2*L3*m0*m3*np.cos(q3) + 4*L2*L3*m1*m3*np.cos(q3) + 2*L2*L3*m2*m3*np.cos(q3) + 4*L1*R0*m0*m1*np.cos(q1) + 8*L1*R0*m0*m2*np.cos(q1) + 8*L1*R0*m0*m3*np.cos(q1) + 4*L3*R0*m0*m3*np.cos(q1 + q2 + q3)) + (L3*np.cos(q1 + q2 + q3)*(2*m0 + 2*m1 + 2*m2 + m3))/(2*(m0 + m1 + m2 + m3)) + (L1*np.cos(q1)*(2*m0 + m1))/(2*(m0 + m1 + m2 + m3))) - (np.sin(q0)*(2*L3*m0*np.sin(q1 + q2 + q3) + 2*L3*m1*np.sin(q1 + q2 + q3) + 2*L3*m2*np.sin(q1 + q2 + q3) + L3*m3*np.sin(q1 + q2 + q3) + 2*L2*m0*np.sin(q1 + q2) + 2*L2*m1*np.sin(q1 + q2) + L2*m2*np.sin(q1 + q2) + 2*L1*m0*np.sin(q1) + L1*m1*np.sin(q1))*(4*Iz0*m0 + 4*Iz0*m1 + 4*Iz0*m2 + 4*Iz0*m3 + 4*R0**2*m0*m1 + 4*R0**2*m0*m2 + 4*R0**2*m0*m3 + 2*L2*R0*m0*m2*np.cos(q1 + q2) + 4*L2*R0*m0*m3*np.cos(q1 + q2) + 2*L1*R0*m0*m1*np.cos(q1) + 4*L1*R0*m0*m2*np.cos(q1) + 4*L1*R0*m0*m3*np.cos(q1) + 2*L3*R0*m0*m3*np.cos(q1 + q2 + q3)))/(2*(m0 + m1 + m2 + m3)*(4*Iz0*m0 + 4*Iz0*m1 + 4*Iz1*m0 + 4*Iz0*m2 + 4*Iz1*m1 + 4*Iz2*m0 + 4*Iz0*m3 + 4*Iz1*m2 + 4*Iz2*m1 + 4*Iz3*m0 + 4*Iz1*m3 + 4*Iz2*m2 + 4*Iz3*m1 + 4*Iz2*m3 + 4*Iz3*m2 + 4*Iz3*m3 + L1**2*m0*m1 + 4*L1**2*m0*m2 + 4*L1**2*m0*m3 + L1**2*m1*m2 + L2**2*m0*m2 + L1**2*m1*m3 + 4*L2**2*m0*m3 + L2**2*m1*m2 + 4*L2**2*m1*m3 + L3**2*m0*m3 + L2**2*m2*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 4*R0**2*m0*m1 + 4*R0**2*m0*m2 + 4*R0**2*m0*m3 + 4*L1*L3*m0*m3*np.cos(q2 + q3) + 2*L1*L3*m1*m3*np.cos(q2 + q3) + 4*L2*R0*m0*m2*np.cos(q1 + q2) + 8*L2*R0*m0*m3*np.cos(q1 + q2) + 4*L1*L2*m0*m2*np.cos(q2) + 8*L1*L2*m0*m3*np.cos(q2) + 2*L1*L2*m1*m2*np.cos(q2) + 4*L1*L2*m1*m3*np.cos(q2) + 4*L2*L3*m0*m3*np.cos(q3) + 4*L2*L3*m1*m3*np.cos(q3) + 2*L2*L3*m2*m3*np.cos(q3) + 4*L1*R0*m0*m1*np.cos(q1) + 8*L1*R0*m0*m2*np.cos(q1) + 8*L1*R0*m0*m3*np.cos(q1) + 4*L3*R0*m0*m3*np.cos(q1 + q2 + q3))),   np.cos(q0)*((L2*np.cos(q1 + q2)*(2*m0 + 2*m1 + m2))/(2*(m0 + m1 + m2 + m3)) - (((R0*m0)/(m0 + m1 + m2 + m3) + (L2*np.cos(q1 + q2)*(2*m0 + 2*m1 + m2))/(2*(m0 + m1 + m2 + m3)) + (L3*np.cos(q1 + q2 + q3)*(2*m0 + 2*m1 + 2*m2 + m3))/(2*(m0 + m1 + m2 + m3)) + (L1*np.cos(q1)*(2*m0 + m1))/(2*(m0 + m1 + m2 + m3)))*(4*Iz2*m0 + 4*Iz2*m1 + 4*Iz3*m0 + 4*Iz2*m2 + 4*Iz3*m1 + 4*Iz2*m3 + 4*Iz3*m2 + 4*Iz3*m3 + L2**2*m0*m2 + 4*L2**2*m0*m3 + L2**2*m1*m2 + 4*L2**2*m1*m3 + L3**2*m0*m3 + L2**2*m2*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 2*L1*L3*m0*m3*np.cos(q2 + q3) + L1*L3*m1*m3*np.cos(q2 + q3) + 2*L2*R0*m0*m2*np.cos(q1 + q2) + 4*L2*R0*m0*m3*np.cos(q1 + q2) + 2*L1*L2*m0*m2*np.cos(q2) + 4*L1*L2*m0*m3*np.cos(q2) + L1*L2*m1*m2*np.cos(q2) + 2*L1*L2*m1*m3*np.cos(q2) + 4*L2*L3*m0*m3*np.cos(q3) + 4*L2*L3*m1*m3*np.cos(q3) + 2*L2*L3*m2*m3*np.cos(q3) + 2*L3*R0*m0*m3*np.cos(q1 + q2 + q3)))/(4*Iz0*m0 + 4*Iz0*m1 + 4*Iz1*m0 + 4*Iz0*m2 + 4*Iz1*m1 + 4*Iz2*m0 + 4*Iz0*m3 + 4*Iz1*m2 + 4*Iz2*m1 + 4*Iz3*m0 + 4*Iz1*m3 + 4*Iz2*m2 + 4*Iz3*m1 + 4*Iz2*m3 + 4*Iz3*m2 + 4*Iz3*m3 + L1**2*m0*m1 + 4*L1**2*m0*m2 + 4*L1**2*m0*m3 + L1**2*m1*m2 + L2**2*m0*m2 + L1**2*m1*m3 + 4*L2**2*m0*m3 + L2**2*m1*m2 + 4*L2**2*m1*m3 + L3**2*m0*m3 + L2**2*m2*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 4*R0**2*m0*m1 + 4*R0**2*m0*m2 + 4*R0**2*m0*m3 + 4*L1*L3*m0*m3*np.cos(q2 + q3) + 2*L1*L3*m1*m3*np.cos(q2 + q3) + 4*L2*R0*m0*m2*np.cos(q1 + q2) + 8*L2*R0*m0*m3*np.cos(q1 + q2) + 4*L1*L2*m0*m2*np.cos(q2) + 8*L1*L2*m0*m3*np.cos(q2) + 2*L1*L2*m1*m2*np.cos(q2) + 4*L1*L2*m1*m3*np.cos(q2) + 4*L2*L3*m0*m3*np.cos(q3) + 4*L2*L3*m1*m3*np.cos(q3) + 2*L2*L3*m2*m3*np.cos(q3) + 4*L1*R0*m0*m1*np.cos(q1) + 8*L1*R0*m0*m2*np.cos(q1) + 8*L1*R0*m0*m3*np.cos(q1) + 4*L3*R0*m0*m3*np.cos(q1 + q2 + q3)) + (L3*np.cos(q1 + q2 + q3)*(2*m0 + 2*m1 + 2*m2 + m3))/(2*(m0 + m1 + m2 + m3))) - np.sin(q0)*((L2*np.sin(q1 + q2)*(2*m0 + 2*m1 + m2))/(2*(m0 + m1 + m2 + m3)) - (((L2*np.sin(q1 + q2)*(2*m0 + 2*m1 + m2))/(2*(m0 + m1 + m2 + m3)) + (L3*np.sin(q1 + q2 + q3)*(2*m0 + 2*m1 + 2*m2 + m3))/(2*(m0 + m1 + m2 + m3)) + (L1*np.sin(q1)*(2*m0 + m1))/(2*(m0 + m1 + m2 + m3)))*(4*Iz2*m0 + 4*Iz2*m1 + 4*Iz3*m0 + 4*Iz2*m2 + 4*Iz3*m1 + 4*Iz2*m3 + 4*Iz3*m2 + 4*Iz3*m3 + L2**2*m0*m2 + 4*L2**2*m0*m3 + L2**2*m1*m2 + 4*L2**2*m1*m3 + L3**2*m0*m3 + L2**2*m2*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 2*L1*L3*m0*m3*np.cos(q2 + q3) + L1*L3*m1*m3*np.cos(q2 + q3) + 2*L2*R0*m0*m2*np.cos(q1 + q2) + 4*L2*R0*m0*m3*np.cos(q1 + q2) + 2*L1*L2*m0*m2*np.cos(q2) + 4*L1*L2*m0*m3*np.cos(q2) + L1*L2*m1*m2*np.cos(q2) + 2*L1*L2*m1*m3*np.cos(q2) + 4*L2*L3*m0*m3*np.cos(q3) + 4*L2*L3*m1*m3*np.cos(q3) + 2*L2*L3*m2*m3*np.cos(q3) + 2*L3*R0*m0*m3*np.cos(q1 + q2 + q3)))/(4*Iz0*m0 + 4*Iz0*m1 + 4*Iz1*m0 + 4*Iz0*m2 + 4*Iz1*m1 + 4*Iz2*m0 + 4*Iz0*m3 + 4*Iz1*m2 + 4*Iz2*m1 + 4*Iz3*m0 + 4*Iz1*m3 + 4*Iz2*m2 + 4*Iz3*m1 + 4*Iz2*m3 + 4*Iz3*m2 + 4*Iz3*m3 + L1**2*m0*m1 + 4*L1**2*m0*m2 + 4*L1**2*m0*m3 + L1**2*m1*m2 + L2**2*m0*m2 + L1**2*m1*m3 + 4*L2**2*m0*m3 + L2**2*m1*m2 + 4*L2**2*m1*m3 + L3**2*m0*m3 + L2**2*m2*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 4*R0**2*m0*m1 + 4*R0**2*m0*m2 + 4*R0**2*m0*m3 + 4*L1*L3*m0*m3*np.cos(q2 + q3) + 2*L1*L3*m1*m3*np.cos(q2 + q3) + 4*L2*R0*m0*m2*np.cos(q1 + q2) + 8*L2*R0*m0*m3*np.cos(q1 + q2) + 4*L1*L2*m0*m2*np.cos(q2) + 8*L1*L2*m0*m3*np.cos(q2) + 2*L1*L2*m1*m2*np.cos(q2) + 4*L1*L2*m1*m3*np.cos(q2) + 4*L2*L3*m0*m3*np.cos(q3) + 4*L2*L3*m1*m3*np.cos(q3) + 2*L2*L3*m2*m3*np.cos(q3) + 4*L1*R0*m0*m1*np.cos(q1) + 8*L1*R0*m0*m2*np.cos(q1) + 8*L1*R0*m0*m3*np.cos(q1) + 4*L3*R0*m0*m3*np.cos(q1 + q2 + q3)) + (L3*np.sin(q1 + q2 + q3)*(2*m0 + 2*m1 + 2*m2 + m3))/(2*(m0 + m1 + m2 + m3))), np.sin(q0)*((((L2*np.sin(q1 + q2)*(2*m0 + 2*m1 + m2))/(2*(m0 + m1 + m2 + m3)) + (L3*np.sin(q1 + q2 + q3)*(2*m0 + 2*m1 + 2*m2 + m3))/(2*(m0 + m1 + m2 + m3)) + (L1*np.sin(q1)*(2*m0 + m1))/(2*(m0 + m1 + m2 + m3)))*(4*Iz3*m0 + 4*Iz3*m1 + 4*Iz3*m2 + 4*Iz3*m3 + L3**2*m0*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 2*L1*L3*m0*m3*np.cos(q2 + q3) + L1*L3*m1*m3*np.cos(q2 + q3) + 2*L2*L3*m0*m3*np.cos(q3) + 2*L2*L3*m1*m3*np.cos(q3) + L2*L3*m2*m3*np.cos(q3) + 2*L3*R0*m0*m3*np.cos(q1 + q2 + q3)))/(4*Iz0*m0 + 4*Iz0*m1 + 4*Iz1*m0 + 4*Iz0*m2 + 4*Iz1*m1 + 4*Iz2*m0 + 4*Iz0*m3 + 4*Iz1*m2 + 4*Iz2*m1 + 4*Iz3*m0 + 4*Iz1*m3 + 4*Iz2*m2 + 4*Iz3*m1 + 4*Iz2*m3 + 4*Iz3*m2 + 4*Iz3*m3 + L1**2*m0*m1 + 4*L1**2*m0*m2 + 4*L1**2*m0*m3 + L1**2*m1*m2 + L2**2*m0*m2 + L1**2*m1*m3 + 4*L2**2*m0*m3 + L2**2*m1*m2 + 4*L2**2*m1*m3 + L3**2*m0*m3 + L2**2*m2*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 4*R0**2*m0*m1 + 4*R0**2*m0*m2 + 4*R0**2*m0*m3 + 4*L1*L3*m0*m3*np.cos(q2 + q3) + 2*L1*L3*m1*m3*np.cos(q2 + q3) + 4*L2*R0*m0*m2*np.cos(q1 + q2) + 8*L2*R0*m0*m3*np.cos(q1 + q2) + 4*L1*L2*m0*m2*np.cos(q2) + 8*L1*L2*m0*m3*np.cos(q2) + 2*L1*L2*m1*m2*np.cos(q2) + 4*L1*L2*m1*m3*np.cos(q2) + 4*L2*L3*m0*m3*np.cos(q3) + 4*L2*L3*m1*m3*np.cos(q3) + 2*L2*L3*m2*m3*np.cos(q3) + 4*L1*R0*m0*m1*np.cos(q1) + 8*L1*R0*m0*m2*np.cos(q1) + 8*L1*R0*m0*m3*np.cos(q1) + 4*L3*R0*m0*m3*np.cos(q1 + q2 + q3)) - (L3*np.sin(q1 + q2 + q3)*(2*m0 + 2*m1 + 2*m2 + m3))/(2*(m0 + m1 + m2 + m3))) - np.cos(q0)*((((R0*m0)/(m0 + m1 + m2 + m3) + (L2*np.cos(q1 + q2)*(2*m0 + 2*m1 + m2))/(2*(m0 + m1 + m2 + m3)) + (L3*np.cos(q1 + q2 + q3)*(2*m0 + 2*m1 + 2*m2 + m3))/(2*(m0 + m1 + m2 + m3)) + (L1*np.cos(q1)*(2*m0 + m1))/(2*(m0 + m1 + m2 + m3)))*(4*Iz3*m0 + 4*Iz3*m1 + 4*Iz3*m2 + 4*Iz3*m3 + L3**2*m0*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 2*L1*L3*m0*m3*np.cos(q2 + q3) + L1*L3*m1*m3*np.cos(q2 + q3) + 2*L2*L3*m0*m3*np.cos(q3) + 2*L2*L3*m1*m3*np.cos(q3) + L2*L3*m2*m3*np.cos(q3) + 2*L3*R0*m0*m3*np.cos(q1 + q2 + q3)))/(4*Iz0*m0 + 4*Iz0*m1 + 4*Iz1*m0 + 4*Iz0*m2 + 4*Iz1*m1 + 4*Iz2*m0 + 4*Iz0*m3 + 4*Iz1*m2 + 4*Iz2*m1 + 4*Iz3*m0 + 4*Iz1*m3 + 4*Iz2*m2 + 4*Iz3*m1 + 4*Iz2*m3 + 4*Iz3*m2 + 4*Iz3*m3 + L1**2*m0*m1 + 4*L1**2*m0*m2 + 4*L1**2*m0*m3 + L1**2*m1*m2 + L2**2*m0*m2 + L1**2*m1*m3 + 4*L2**2*m0*m3 + L2**2*m1*m2 + 4*L2**2*m1*m3 + L3**2*m0*m3 + L2**2*m2*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 4*R0**2*m0*m1 + 4*R0**2*m0*m2 + 4*R0**2*m0*m3 + 4*L1*L3*m0*m3*np.cos(q2 + q3) + 2*L1*L3*m1*m3*np.cos(q2 + q3) + 4*L2*R0*m0*m2*np.cos(q1 + q2) + 8*L2*R0*m0*m3*np.cos(q1 + q2) + 4*L1*L2*m0*m2*np.cos(q2) + 8*L1*L2*m0*m3*np.cos(q2) + 2*L1*L2*m1*m2*np.cos(q2) + 4*L1*L2*m1*m3*np.cos(q2) + 4*L2*L3*m0*m3*np.cos(q3) + 4*L2*L3*m1*m3*np.cos(q3) + 2*L2*L3*m2*m3*np.cos(q3) + 4*L1*R0*m0*m1*np.cos(q1) + 8*L1*R0*m0*m2*np.cos(q1) + 8*L1*R0*m0*m3*np.cos(q1) + 4*L3*R0*m0*m3*np.cos(q1 + q2 + q3)) - (L3*np.cos(q1 + q2 + q3)*(2*m0 + 2*m1 + 2*m2 + m3))/(2*(m0 + m1 + m2 + m3)))],                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                      [(4*Iz0*m0 + 4*Iz0*m1 + 4*Iz0*m2 + 4*Iz0*m3 + 4*R0**2*m0*m1 + 4*R0**2*m0*m2 + 4*R0**2*m0*m3 + 2*L2*R0*m0*m2*np.cos(q1 + q2) + 4*L2*R0*m0*m3*np.cos(q1 + q2) + 2*L1*R0*m0*m1*np.cos(q1) + 4*L1*R0*m0*m2*np.cos(q1) + 4*L1*R0*m0*m3*np.cos(q1) + 2*L3*R0*m0*m3*np.cos(q1 + q2 + q3))/(4*Iz0*m0 + 4*Iz0*m1 + 4*Iz1*m0 + 4*Iz0*m2 + 4*Iz1*m1 + 4*Iz2*m0 + 4*Iz0*m3 + 4*Iz1*m2 + 4*Iz2*m1 + 4*Iz3*m0 + 4*Iz1*m3 + 4*Iz2*m2 + 4*Iz3*m1 + 4*Iz2*m3 + 4*Iz3*m2 + 4*Iz3*m3 + L1**2*m0*m1 + 4*L1**2*m0*m2 + 4*L1**2*m0*m3 + L1**2*m1*m2 + L2**2*m0*m2 + L1**2*m1*m3 + 4*L2**2*m0*m3 + L2**2*m1*m2 + 4*L2**2*m1*m3 + L3**2*m0*m3 + L2**2*m2*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 4*R0**2*m0*m1 + 4*R0**2*m0*m2 + 4*R0**2*m0*m3 + 4*L1*L3*m0*m3*np.cos(q2 + q3) + 2*L1*L3*m1*m3*np.cos(q2 + q3) + 4*L2*R0*m0*m2*np.cos(q1 + q2) + 8*L2*R0*m0*m3*np.cos(q1 + q2) + 4*L1*L2*m0*m2*np.cos(q2) + 8*L1*L2*m0*m3*np.cos(q2) + 2*L1*L2*m1*m2*np.cos(q2) + 4*L1*L2*m1*m3*np.cos(q2) + 4*L2*L3*m0*m3*np.cos(q3) + 4*L2*L3*m1*m3*np.cos(q3) + 2*L2*L3*m2*m3*np.cos(q3) + 4*L1*R0*m0*m1*np.cos(q1) + 8*L1*R0*m0*m2*np.cos(q1) + 8*L1*R0*m0*m3*np.cos(q1) + 4*L3*R0*m0*m3*np.cos(q1 + q2 + q3)),                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                     (4*Iz0*m0 + 4*Iz0*m1 + 4*Iz1*m0 + 4*Iz0*m2 + 4*Iz1*m1 + 4*Iz0*m3 + 4*Iz1*m2 + 4*Iz1*m3 + L1**2*m0*m1 + 4*L1**2*m0*m2 + 4*L1**2*m0*m3 + L1**2*m1*m2 + L1**2*m1*m3 + 4*R0**2*m0*m1 + 4*R0**2*m0*m2 + 4*R0**2*m0*m3 + 2*L1*L3*m0*m3*np.cos(q2 + q3) + L1*L3*m1*m3*np.cos(q2 + q3) + 2*L2*R0*m0*m2*np.cos(q1 + q2) + 4*L2*R0*m0*m3*np.cos(q1 + q2) + 2*L1*L2*m0*m2*np.cos(q2) + 4*L1*L2*m0*m3*np.cos(q2) + L1*L2*m1*m2*np.cos(q2) + 2*L1*L2*m1*m3*np.cos(q2) + 4*L1*R0*m0*m1*np.cos(q1) + 8*L1*R0*m0*m2*np.cos(q1) + 8*L1*R0*m0*m3*np.cos(q1) + 2*L3*R0*m0*m3*np.cos(q1 + q2 + q3))/(4*Iz0*m0 + 4*Iz0*m1 + 4*Iz1*m0 + 4*Iz0*m2 + 4*Iz1*m1 + 4*Iz2*m0 + 4*Iz0*m3 + 4*Iz1*m2 + 4*Iz2*m1 + 4*Iz3*m0 + 4*Iz1*m3 + 4*Iz2*m2 + 4*Iz3*m1 + 4*Iz2*m3 + 4*Iz3*m2 + 4*Iz3*m3 + L1**2*m0*m1 + 4*L1**2*m0*m2 + 4*L1**2*m0*m3 + L1**2*m1*m2 + L2**2*m0*m2 + L1**2*m1*m3 + 4*L2**2*m0*m3 + L2**2*m1*m2 + 4*L2**2*m1*m3 + L3**2*m0*m3 + L2**2*m2*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 4*R0**2*m0*m1 + 4*R0**2*m0*m2 + 4*R0**2*m0*m3 + 4*L1*L3*m0*m3*np.cos(q2 + q3) + 2*L1*L3*m1*m3*np.cos(q2 + q3) + 4*L2*R0*m0*m2*np.cos(q1 + q2) + 8*L2*R0*m0*m3*np.cos(q1 + q2) + 4*L1*L2*m0*m2*np.cos(q2) + 8*L1*L2*m0*m3*np.cos(q2) + 2*L1*L2*m1*m2*np.cos(q2) + 4*L1*L2*m1*m3*np.cos(q2) + 4*L2*L3*m0*m3*np.cos(q3) + 4*L2*L3*m1*m3*np.cos(q3) + 2*L2*L3*m2*m3*np.cos(q3) + 4*L1*R0*m0*m1*np.cos(q1) + 8*L1*R0*m0*m2*np.cos(q1) + 8*L1*R0*m0*m3*np.cos(q1) + 4*L3*R0*m0*m3*np.cos(q1 + q2 + q3)),                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                      (4*Iz0*m0 + 4*Iz0*m1 + 4*Iz1*m0 + 4*Iz0*m2 + 4*Iz1*m1 + 4*Iz2*m0 + 4*Iz0*m3 + 4*Iz1*m2 + 4*Iz2*m1 + 4*Iz1*m3 + 4*Iz2*m2 + 4*Iz2*m3 + L1**2*m0*m1 + 4*L1**2*m0*m2 + 4*L1**2*m0*m3 + L1**2*m1*m2 + L2**2*m0*m2 + L1**2*m1*m3 + 4*L2**2*m0*m3 + L2**2*m1*m2 + 4*L2**2*m1*m3 + L2**2*m2*m3 + 4*R0**2*m0*m1 + 4*R0**2*m0*m2 + 4*R0**2*m0*m3 + 2*L1*L3*m0*m3*np.cos(q2 + q3) + L1*L3*m1*m3*np.cos(q2 + q3) + 4*L2*R0*m0*m2*np.cos(q1 + q2) + 8*L2*R0*m0*m3*np.cos(q1 + q2) + 4*L1*L2*m0*m2*np.cos(q2) + 8*L1*L2*m0*m3*np.cos(q2) + 2*L1*L2*m1*m2*np.cos(q2) + 4*L1*L2*m1*m3*np.cos(q2) + 2*L2*L3*m0*m3*np.cos(q3) + 2*L2*L3*m1*m3*np.cos(q3) + L2*L3*m2*m3*np.cos(q3) + 4*L1*R0*m0*m1*np.cos(q1) + 8*L1*R0*m0*m2*np.cos(q1) + 8*L1*R0*m0*m3*np.cos(q1) + 2*L3*R0*m0*m3*np.cos(q1 + q2 + q3))/(4*Iz0*m0 + 4*Iz0*m1 + 4*Iz1*m0 + 4*Iz0*m2 + 4*Iz1*m1 + 4*Iz2*m0 + 4*Iz0*m3 + 4*Iz1*m2 + 4*Iz2*m1 + 4*Iz3*m0 + 4*Iz1*m3 + 4*Iz2*m2 + 4*Iz3*m1 + 4*Iz2*m3 + 4*Iz3*m2 + 4*Iz3*m3 + L1**2*m0*m1 + 4*L1**2*m0*m2 + 4*L1**2*m0*m3 + L1**2*m1*m2 + L2**2*m0*m2 + L1**2*m1*m3 + 4*L2**2*m0*m3 + L2**2*m1*m2 + 4*L2**2*m1*m3 + L3**2*m0*m3 + L2**2*m2*m3 + L3**2*m1*m3 + L3**2*m2*m3 + 4*R0**2*m0*m1 + 4*R0**2*m0*m2 + 4*R0**2*m0*m3 + 4*L1*L3*m0*m3*np.cos(q2 + q3) + 2*L1*L3*m1*m3*np.cos(q2 + q3) + 4*L2*R0*m0*m2*np.cos(q1 + q2) + 8*L2*R0*m0*m3*np.cos(q1 + q2) + 4*L1*L2*m0*m2*np.cos(q2) + 8*L1*L2*m0*m3*np.cos(q2) + 2*L1*L2*m1*m2*np.cos(q2) + 4*L1*L2*m1*m3*np.cos(q2) + 4*L2*L3*m0*m3*np.cos(q3) + 4*L2*L3*m1*m3*np.cos(q3) + 2*L2*L3*m2*m3*np.cos(q3) + 4*L1*R0*m0*m1*np.cos(q1) + 8*L1*R0*m0*m2*np.cos(q1) + 8*L1*R0*m0*m3*np.cos(q1) + 4*L3*R0*m0*m3*np.cos(q1 + q2 + q3))]
        ])

        invJG = np.linalg.inv(JG)
        qd[:,i] = invJG @ ee_cart_vel[:,i]

        if i < N-1:
            q[:,i+1] = q[:, i] + qd[:, i]*np.sum(td)/rate

    return t_grid, q, qd

class DriftCompensatedTrajectory:
    def __init__(self, q_in, xee_final, td, a_max_cart, x_vp=None):
        print("✅ DriftCompensatedTrajectory imported and instantiated successfully!")
        self.N = 1000
        self.td = np.sum(td)
        self.t_grid, self.q_mat, self.qd_mat = generate_GJM_trajectory(
            q_in, xee_final, td, a_max_cart, x_vp
        )

    def evaluate(self, t_now):
        idx = int(t_now/self.td * self.N)
        idx = min(idx, len(self.t_grid) - 1)
        q = self.q_mat[:, idx]
        qd = self.qd_mat[:, idx]
        return q, qd