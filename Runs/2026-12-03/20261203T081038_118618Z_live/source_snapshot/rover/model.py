"""Kinematics and independent small-signal design; no hardware imports."""
import numpy as np
from scipy.linalg import expm, solve_discrete_are
from scipy.signal import place_poles


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def relative_dynamics(x, vf, wf, vt, wt, offset=0.):
    """(rho, beta, eps) seen from the sensor (horn pivot), `offset` m ahead of the rear axle on the
    centreline. The pivot moves at [vf, offset*wf] in the body frame, which adds the offset terms."""
    rho, beta, eps = x
    return np.array([vt*np.cos(eps-beta)-vf*np.cos(beta)-offset*wf*np.sin(beta),
                     (vt*np.sin(eps-beta)+vf*np.sin(beta)-offset*wf*np.cos(beta))/rho-wf, wt-wf])


def linear_model(speed, distance, offset=0.):
    """Linearisation at straight pursuit; a sensor `offset` ahead of the rear axle raises the yaw-rate
    input gain on the bearing to 1 + offset/distance (no new dynamics)."""
    A = np.zeros((3, 3)); A[1, 2] = speed / distance
    B = np.array([[-1., 0.], [0., -(1.+offset/distance)], [0., -1.]])
    E = np.array([[1., 0.], [0., 0.], [0., 1.]])
    C = np.array([[1., 0., 0.], [0., 1., 0.]])
    return A, B, E, C


def zoh(A, B, dt):
    n, m = B.shape
    M = np.zeros((n+m, n+m)); M[:n, :n] = A; M[:n, n:] = B
    M = expm(M * dt)
    return M[:n, :n], M[:n, n:]


def controllability(A, B):
    return np.hstack([np.linalg.matrix_power(A, i) @ B for i in range(len(A))])


def observability(A, C):
    return np.vstack([C @ np.linalg.matrix_power(A, i) for i in range(len(A))])


def design(cfg, method=None):
    A, B, E, C = linear_model(cfg['nominal_speed'], cfg['desired_range'], cfg.get('horn_offset_m', 0.))
    Aa = np.zeros((4, 4)); Aa[:3, :3] = A; Aa[3, 0] = 1
    Ba = np.vstack((B, np.zeros((1, 2))))
    Ad, Bd = zoh(Aa, Ba, cfg['dt'])
    method = method or cfg['controller']
    if method == 'place':
        K = np.zeros((2, 4))
        for row, idx, poles in [(0, [0, 3], cfg['range_poles']),
                                (1, [1, 2], cfg['bearing_poles'])]:
            K[row, idx] = place_poles(Ad[np.ix_(idx, idx)], Bd[idx, row:row+1],
                                      np.exp(np.array(poles)*cfg['dt'])).gain_matrix[0]
    elif method == 'lqi':
        Q, R = np.diag(cfg['lqr_q']), np.diag(cfg['lqr_r'])
        P = solve_discrete_are(Ad, Bd, Q, R)
        K = np.linalg.solve(R+Bd.T@P@Bd, Bd.T@P@Ad)
    elif method == 'bearing_only':
        K = np.zeros((2, 4)); K[1, 1] = -cfg['baseline_bearing_gain']
    else:
        raise ValueError(f'unknown controller: {method}')
    return {'A': A, 'B': B, 'E': E, 'C': C, 'Aa': Aa, 'Ba': Ba,
            'Ad': Ad, 'Bd': Bd, 'K': K}


def approach_gains(cfg, rho, speed, method):
    """State feedback for the stationary-beacon approach (Tier 1) on its LTV model.

    For a stationary beacon and small beta the relative kinematics (relative_dynamics, v_t = 0) are
        e' = -v,    beta' = a(t)*beta - g(t)*omega,    a(t) = v/rho(t) >= 0,  g = 1 + l/rho,
    with l = horn_offset_m (sensor ahead of the rear axle), two decoupled scalar channels; the bearing
    channel is open-loop unstable and its pole a(t) grows as the rover closes in (open-loop transition
    Phi_bb(t, t0) = rho(t0)/rho(t)).
    Laws, scheduled on a_hat = v_hat/rho_hat and g_hat = 1 + l/rho_hat:
      'lqi'   LQR per channel with q/r = lambda^2 (scalar CARE, closed form):
              k_rho = lambda_r,  k_beta = (a + sqrt(a^2 + g^2 lambda_b^2))/g
              ->  beta' = -sqrt(a^2 + g^2 lambda_b^2) beta, exponentially stable at rate >= lambda_b for any
              a(t), g(t) >= 1 (exact for the scalar LTV channel).
      'place' pole placement at -lambda: k_rho = lambda_r, k_beta = (a + lambda_b)/g.
    lambda_r, lambda_b come from the margin design in rover.phase_e (approach_design in the config).
    Without approach_design: the legacy fixed gains approach_range_gain / approach_bearing_gain.
    """
    design_ = cfg.get('approach_design')
    if design_ is None:
        return cfg['approach_range_gain'], cfg['approach_bearing_gain']
    rho = max(float(rho), 1e-3)
    a = max(0., float(speed))/rho
    g = 1. + cfg.get('horn_offset_m', 0.)/rho
    lam_r, lam_b = float(design_['range_rate']), float(design_['bearing_rate'])
    if method == 'place':
        return lam_r, (a + lam_b)/g
    return lam_r, (a + np.sqrt(a*a + g*g*lam_b*lam_b))/g


def cartesian_transition(x, P, dt, speed, yaw, noise, offset=0.):
    """Exact constant-input CV transition in the rotating follower frame.

    The frame origin is the sensor (horn pivot), `offset` m ahead of the rear axle: when the rover
    yaws, the pivot also swings on that radius, so its displacement is the axle's plus (R - I)[offset, 0]."""
    angle = yaw * dt
    c, s = np.cos(angle), np.sin(angle)
    R = np.array([[c, s], [-s, c]])
    disp = np.array([speed*dt, 0.]) if abs(yaw) < 1e-8 else \
        speed/yaw*np.array([s, 1-c])
    if offset:
        disp = disp + offset*np.array([c-1., s])
    F = np.block([[R, dt*R], [np.zeros((2, 2)), R]])
    new_x = F @ x; new_x[:2] -= R @ disp
    I = np.eye(2)
    Q = noise * np.block([[dt**3/3*I, dt**2/2*I], [dt**2/2*I, dt*I]])
    new_P = F @ P @ F.T + Q
    return new_x, (new_P + new_P.T)/2


def polar_output(x, P):
    px, py = x[:2]; r2 = max(px*px + py*py, 1e-8); rho = np.sqrt(r2)
    H = np.array([[px/rho, py/rho, 0, 0], [-py/r2, px/r2, 0, 0]])
    return np.array([rho, np.arctan2(py, px)]), H @ P @ H.T, H
