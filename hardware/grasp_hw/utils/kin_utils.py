import numpy as np


def transl(x, y, z):
    """
    Computes the homogeneous transformation matrix (4x4) 
    for a pure translation by (x, y, z).
    """
    mat = np.array([
        [1, 0, 0, x],
        [0, 1, 0, y],
        [0, 0, 1, z],
        [0, 0, 0, 1]
    ], dtype=float)
    return mat

def fkin(q1, q2, q3, L1, L2, L3):
    phi = q1 + q2 + q3
    x = L3*np.cos(phi) + L2*np.cos(q1+q2) + L1*np.cos(q1)
    y = L3*np.sin(phi) + L2*np.sin(q1+q2) + L1*np.sin(q1)
    z = 0
    psi = 0
    theta = 0
    return x, y, z, phi, theta, psi

def tr2ZYX(A):
    """
    Computes Bryant's rotation angles (rotation Z-Y-X, a.k.a. 321 sequence)
    given the transformation matrix from the rotated frame to the fixed one.
    
    Parameters
    ----------
    A : numpy.ndarray
        4x4 or 3x3 transformation matrix
    
    Returns
    -------
        psi, theta, phi angles of rotations (in radians):
        rotation about x, rotation about y, rotation about z
    """   
    A = A[:3, :3]
    
    Y = -np.arcsin(A[2, 0]) 
    
    sinX = A[2, 1] / np.cos(Y)
    cosX = A[2, 2] / np.cos(Y)
    X = 2 * np.arctan(sinX / (1 + cosX))
    
    sinZ = A[1, 0] / np.cos(Y)
    cosZ = A[0, 0] / np.cos(Y)
    Z = 2 * np.arctan(sinZ / (1 + cosZ))

    return X, Y, Z

def ikin(T_G2S, T_S2B, T_T2W, L1, L2, logger=None):
    """ 
    IKIN Three-joint manipulator inverse kinematics.
    This function solves the inverse kinematics for a three-joint manipulator.
    Args:
    T_G2S = Transformation matrix from goal frame to REACSA frame (4x4)
    T_S2B = Transformation matrix from REACSA frame to base frame (4x4)
    T_T2W = Transformation matrix from tool frame to wrist frame (4x4)
    L1 = first link length
    L2 = second link length
    Third link length is not necessary since T_T2W is already requested and accounts L3
    Outputs:
    q1, q2, q3 = joint angles in the goal pose
    """
    T_W2B = T_S2B @ T_G2S @ np.linalg.inv(T_T2W)
    x_W = T_W2B[0, 3]   
    y_W = T_W2B[1, 3]
    _, _, psi_W = tr2ZYX(T_W2B)

    # Algebraic solution for the wrist
    c2 = ((x_W)**2 + (y_W)**2 - L1**2 - L2**2) / (2 * L1 * L2)

    if logger:
        logger.info("📐 Inverse Kinematics input:")
        logger.info(f"    x_W = {x_W:.3f}, y_W = {y_W:.3f}, psi_W = {psi_W:.3f}")
        logger.info(f"    cos(q2) = {c2:.3f}")
        logger.info(f"    T_W2B =\n{T_W2B}")

    if abs(c2) > 1.0:
        if logger:
            logger.error(f"🚫 No valid solution (|cos(q2)| = {c2:.3f} > 1)")
        return None, None, None

    s2 = np.array([-np.sqrt(1 - c2**2), np.sqrt(1 - c2**2)])
    q2 = np.arctan2(s2, c2)   # two possible solutions
    k1 = L1 + L2 * c2
    k2 = L2 * s2
    q1 = np.arctan2(y_W, x_W) - np.arctan2(k2, k1)
    q3 = np.arctan2(np.sin(psi_W), np.cos(psi_W)) - q2 - q1

    if logger:
        for i in range(len(q2)):
            logger.info(
                f"   ➡️ Solution {i+1}: "
                f"q1={np.rad2deg(q1[i]):.3f}, q2={np.rad2deg(q2[i]):.3f}, q3={np.rad2deg(q3[i]):.3f}°"
            )

    return q1, q2, q3

def joint_limits(q1, q2, q3, init_pos, joint_min, joint_max, logger=None):
    """
    Select a valid IK solution within joint limits.
    Args:
        q1, q2, q3: numpy arrays with solutions for each joint
        init_pos: initial configuration (to choose the closest solution)
        joint_min, joint_max: joint limit arrays
    Returns:
        pos_target: selected joint angles (numpy array) or None if no valid solution found
    """
    sols = np.vstack([q1, q2, q3]).T  # shape (N,3)

    # Filter solutions within limits
    valid_sols = [s for s in sols if np.all(s >= joint_min) and np.all(s <= joint_max)]

    if not valid_sols:
        if logger:
            logger.error("🚫 No valid IK solution within limits!")
        return None

    # Choose the closest solution to the initial position
    pos_target = min(valid_sols, key=lambda s: np.linalg.norm(s - init_pos))

    # Safety checks on target position
    if not np.all((pos_target >= joint_min) & (pos_target <= joint_max)):
        if logger:
            logger.error(f"🚫 Target out of bounds: {np.round(np.rad2deg(pos_target),3)}")
        return None

    if logger:
        logger.info(f"✅ Valid IK solution: {np.round(np.rad2deg(pos_target),3)}")
    return pos_target

def is_near_waypoint(current_joint_angles, waypoint_joint_angles, tolerance=0.07):
    """
    Verify if the current joint angles are close to a given waypoint in joint space.
    current_joint_angles: Current joint position (read from encoders)
    waypoint_joint_angles: Target position (waypoint)
    tolerance: Tolerance for comparison (default 0.07)
    """
    return np.allclose(current_joint_angles, waypoint_joint_angles, atol=tolerance)

def normalize_angle(angle):
    """Normalizes an angle in radians to the range [-pi, pi]."""
    return (angle + np.pi) % (2 * np.pi) - np.pi

def normalize_joints(q):
    return np.array([normalize_angle(a) for a in q])